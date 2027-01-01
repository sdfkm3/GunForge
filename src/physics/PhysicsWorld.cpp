#include "physics/PhysicsWorld.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX // keep windows.h from defining min/max macros (breaks Jolt)
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/Constraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

namespace gunforge
{

namespace
{

// Handles are (Jolt index + sequence number) + 1. The highest valid raw
// BodyID has the broadphase bit clear, so valid handles never exceed this.
constexpr unsigned int kMaxBodyHandle = 0x80000000u;

void TraceImpl(const char* format, ...)
{
    char buffer[2048]{};

    va_list arguments;
    va_start(arguments, format);
    std::vsnprintf(buffer, sizeof(buffer), format, arguments);
    va_end(arguments);

    std::cerr << "[Jolt] " << buffer << '\n';
#ifdef _WIN32
    // GUI app: stderr is invisible, mirror to the VS Output window
    std::string line = "[Jolt] ";
    line += buffer;
    line += '\n';
    OutputDebugStringA(line.c_str());
#endif
}

#ifdef JPH_ENABLE_ASSERTS
bool AssertFailedImpl(const char* expression, const char* message, const char* file, JPH::uint line)
{
    std::cerr << "[Jolt Assert] " << file << ':' << line
              << " (" << expression << ") "
              << (message != nullptr ? message : "") << '\n';
#ifdef _WIN32
    std::string line_text = "[Jolt Assert] ";
    line_text += file;
    line_text += ':';
    line_text += std::to_string(line);
    line_text += " (";
    line_text += expression;
    line_text += ") ";
    line_text += (message != nullptr ? message : "");
    line_text += '\n';
    OutputDebugStringA(line_text.c_str());
#endif
    return true;
}
#endif

// Jolt's type/factory registry is process-global. More than one PhysicsWorld
// now exists at the same time (application + isolated bakers + realtime
// experiment), so own that registry with a small usage count instead of
// unregistering it when the first world is torn down.
int gJoltRuntimeUsers = 0;

void AcquireJoltRuntime()
{
    if (gJoltRuntimeUsers == 0)
    {
        JPH::RegisterDefaultAllocator();
        JPH::Trace = TraceImpl;
#ifdef JPH_ENABLE_ASSERTS
        JPH::AssertFailed = AssertFailedImpl;
#endif
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    }
    ++gJoltRuntimeUsers;
}

void ReleaseJoltRuntime()
{
    if (gJoltRuntimeUsers <= 0)
    {
        return;
    }
    --gJoltRuntimeUsers;
    if (gJoltRuntimeUsers == 0)
    {
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
    }
}

namespace Layers
{
constexpr JPH::ObjectLayer NonMoving = 0;
constexpr JPH::ObjectLayer Moving = 1;
constexpr JPH::ObjectLayer ContactA = 2;
constexpr JPH::ObjectLayer ContactB = 3;
constexpr JPH::ObjectLayer ContactC = 4;
constexpr JPH::ObjectLayer Design = 5;
}

JPH::ObjectLayer ToObjectLayer(const PhysicsWorld::CollisionGroup group)
{
    switch (group)
    {
    case PhysicsWorld::CollisionGroup::ContactA: return Layers::ContactA;
    case PhysicsWorld::CollisionGroup::ContactB: return Layers::ContactB;
    case PhysicsWorld::CollisionGroup::ContactC: return Layers::ContactC;
    case PhysicsWorld::CollisionGroup::Design: return Layers::Design;
    case PhysicsWorld::CollisionGroup::Mechanism:
    default: return Layers::Moving;
    }
}

class BroadPhaseLayerInterface final : public JPH::BroadPhaseLayerInterface
{
public:
    BroadPhaseLayerInterface()
        : nonMoving_(JPH::BroadPhaseLayer::Type(0))
        , moving_(JPH::BroadPhaseLayer::Type(1))
    {
    }

    JPH::uint GetNumBroadPhaseLayers() const override
    {
        return 2;
    }

    JPH::BroadPhaseLayer GetBroadPhaseLayer(const JPH::ObjectLayer layer) const override
    {
        return layer == Layers::NonMoving ? nonMoving_ : moving_;
    }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(const JPH::BroadPhaseLayer layer) const override
    {
        return layer == nonMoving_ ? "NON_MOVING" : "MOVING";
    }
#endif

private:
    JPH::BroadPhaseLayer nonMoving_;
    JPH::BroadPhaseLayer moving_;
};

class ObjectVsBroadPhaseLayerFilter final : public JPH::ObjectVsBroadPhaseLayerFilter
{
public:
    bool ShouldCollide(const JPH::ObjectLayer, const JPH::BroadPhaseLayer) const override
    {
        return true;
    }
};

class ObjectLayerPairFilter final : public JPH::ObjectLayerPairFilter
{
public:
    bool ShouldCollide(const JPH::ObjectLayer object1, const JPH::ObjectLayer object2) const override
    {
        // Mechanism parts are kinematically linked to the frame and must not
        // fight each other through contact constraints. They (and contact-pair
        // bodies) collide with the non-moving world. The allowed moving-vs-
        // moving pairs are ContactA<->ContactB (hammer vs pin) and
        // ContactA<->ContactC (hammer vs sear) for the realtime mechanism.
        const bool nonMoving1 = object1 == Layers::NonMoving;
        const bool nonMoving2 = object2 == Layers::NonMoving;
        if (nonMoving1 != nonMoving2)
        {
            return true;
        }
        const bool hammerPin =
            (object1 == Layers::ContactA && object2 == Layers::ContactB)
            || (object1 == Layers::ContactB && object2 == Layers::ContactA);
        const bool hammerSear =
            (object1 == Layers::ContactA && object2 == Layers::ContactC)
            || (object1 == Layers::ContactC && object2 == Layers::ContactA);
        const bool paintedParts =
            object1 == Layers::Design && object2 == Layers::Design;
        return hammerPin || hammerSear || paintedParts;
    }
};

class ContactCollector final : public JPH::ContactListener
{
public:
    void OnContactAdded(
        const JPH::Body& inBody1,
        const JPH::Body& inBody2,
        const JPH::ContactManifold&,
        JPH::ContactSettings&) override
    {
        if (events != nullptr)
        {
            events->push_back(PhysicsWorld::BodyContact{
                inBody1.GetID().GetIndexAndSequenceNumber() + 1,
                inBody2.GetID().GetIndexAndSequenceNumber() + 1,
            });
        }
    }

    void OnContactRemoved(const JPH::SubShapeIDPair& inSubShapePair) override
    {
        if (removed != nullptr)
        {
            removed->push_back(PhysicsWorld::BodyContact{
                inSubShapePair.GetBody1ID().GetIndexAndSequenceNumber() + 1,
                inSubShapePair.GetBody2ID().GetIndexAndSequenceNumber() + 1,
            });
        }
    }

    std::vector<PhysicsWorld::BodyContact>* events = nullptr;
    std::vector<PhysicsWorld::BodyContact>* removed = nullptr;
};

} // namespace

struct PhysicsWorld::Impl
{
    Impl()
        : tempAllocator(10 * 1024 * 1024)
        , jobSystem(
              JPH::cMaxPhysicsJobs,
              JPH::cMaxPhysicsBarriers,
              std::max(1, static_cast<int>(std::thread::hardware_concurrency()) - 1))
    {
    }

    struct JointBinding
    {
        JPH::BodyID bodyId;
        JPH::Ref<JPH::Constraint> constraint;
        bool isSlider = false;
        // World-space X where the slider's zero position lives.
        float referenceX = 0.0f;
        // Absolute angle represented by the hinge's zero angle.
        float referenceAngle = 0.0f;
    };

    [[nodiscard]] JointBinding* FindJoint(const unsigned int handle)
    {
        if (handle == 0)
        {
            return nullptr;
        }

        const JPH::BodyID bodyId(handle - 1);
        for (JointBinding& binding : joints)
        {
            if (binding.bodyId == bodyId)
            {
                return &binding;
            }
        }
        return nullptr;
    }

    [[nodiscard]] const JointBinding* FindJoint(const unsigned int handle) const
    {
        if (handle == 0)
        {
            return nullptr;
        }

        const JPH::BodyID bodyId(handle - 1);
        for (const JointBinding& binding : joints)
        {
            if (binding.bodyId == bodyId)
            {
                return &binding;
            }
        }
        return nullptr;
    }

    JPH::TempAllocatorImpl tempAllocator;
    JPH::JobSystemThreadPool jobSystem;
    JPH::PhysicsSystem physicsSystem;
    ContactCollector contactCollector{};
    std::vector<BodyContact> contactEvents;
    std::vector<BodyContact> contactRemovedEvents;

    // Hidden static body that anchors both mechanism constraints. Its shape
    // sits far from the workbench and never participates in visible gameplay.
    JPH::BodyID anchorBodyId;

    // PhysicsSystem does not own constraints. These references are declared
    // after physicsSystem so they are released before it shuts down.
    std::vector<JointBinding> joints;
    std::vector<JPH::Ref<JPH::Constraint>> extraConstraints;

    BroadPhaseLayerInterface broadPhaseLayerInterface{};
    ObjectVsBroadPhaseLayerFilter objectVsBroadPhaseLayerFilter{};
    ObjectLayerPairFilter objectLayerPairFilter{};
};

PhysicsWorld::PhysicsWorld() = default;

PhysicsWorld::~PhysicsWorld()
{
    Shutdown();
}

bool PhysicsWorld::Initialize(const Settings& settings)
{
    if (initialized_ || settings.fixedStepsPerSecond <= 0 || settings.collisionSteps <= 0)
    {
        return false;
    }

    settings_ = settings;
    paused_ = settings.startPaused;
    simulatedTime_ = 0.0f;

    AcquireJoltRuntime();

    impl_ = std::make_unique<Impl>();
    impl_->physicsSystem.Init(
        1024,
        0,
        1024,
        1024,
        impl_->broadPhaseLayerInterface,
        impl_->objectVsBroadPhaseLayerFilter,
        impl_->objectLayerPairFilter);
    impl_->physicsSystem.OptimizeBroadPhase();
    impl_->contactCollector.events = &impl_->contactEvents;
    impl_->contactCollector.removed = &impl_->contactRemovedEvents;
    impl_->physicsSystem.SetContactListener(&impl_->contactCollector);

    initialized_ = true;

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    const JPH::BodyCreationSettings anchorSettings(
        new JPH::BoxShape(JPH::Vec3::sReplicate(0.01f)),
        JPH::RVec3(0.0f, -1000.0f, 0.0f),
        JPH::Quat::sIdentity(),
        JPH::EMotionType::Static,
        Layers::NonMoving);
    JPH::Body* anchorBody = bodyInterface.CreateBody(anchorSettings);
    if (anchorBody == nullptr)
    {
        impl_.reset();
        ReleaseJoltRuntime();
        return false;
    }
    impl_->anchorBodyId = anchorBody->GetID();
    bodyInterface.AddBody(impl_->anchorBodyId, JPH::EActivation::DontActivate);
    return true;
}

void PhysicsWorld::Step(const float fixedDeltaSeconds)
{
    if (!initialized_ || paused_ || fixedDeltaSeconds <= 0.0f)
    {
        return;
    }

    impl_->contactEvents.clear();
    impl_->contactRemovedEvents.clear();
    impl_->physicsSystem.Update(
        fixedDeltaSeconds,
        settings_.collisionSteps,
        &impl_->tempAllocator,
        &impl_->jobSystem);

    simulatedTime_ += fixedDeltaSeconds;
}

void PhysicsWorld::Shutdown()
{
    impl_.reset();

    if (initialized_)
    {
        ReleaseJoltRuntime();
    }

    initialized_ = false;
    paused_ = false;
    simulatedTime_ = 0.0f;
}

bool PhysicsWorld::IsInitialized() const
{
    return initialized_;
}

bool PhysicsWorld::IsPaused() const
{
    return paused_;
}

void PhysicsWorld::SetPaused(const bool paused)
{
    paused_ = paused;
}

bool PhysicsWorld::CreateBoltBody(
    const float startX,
    const float minX,
    const float maxX,
    const float halfY,
    const float halfZ,
    const float mass,
    unsigned int& outHandle)
{
    return CreateSliderBody(startX, minX, maxX, 0.225f, halfY, halfZ, mass, outHandle);
}

bool PhysicsWorld::CreateSliderBody(
    const float startX,
    const float minX,
    const float maxX,
    const float halfX,
    const float halfY,
    const float halfZ,
    const float mass,
    unsigned int& outHandle,
    const CollisionGroup collisionGroup,
    const float centerY,
    const float centerZ,
    const float rotationZ)
{
    outHandle = 0;
    if (!initialized_ || maxX <= minX || halfX <= 0.0f || halfY <= 0.0f
        || halfZ <= 0.0f || mass <= 0.0f)
    {
        return false;
    }

    const float clampedStartX = std::clamp(startX, minX, maxX);
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();

    JPH::BodyCreationSettings bodySettings(
        new JPH::BoxShape(JPH::Vec3(halfX, halfY, halfZ)),
        JPH::RVec3(clampedStartX, centerY, centerZ),
        JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), rotationZ),
        JPH::EMotionType::Dynamic,
        ToObjectLayer(collisionGroup));
    bodySettings.mGravityFactor = 0.0f; // the slider defines the motion axis
    bodySettings.mOverrideMassProperties =
        JPH::EOverrideMassProperties::CalculateInertia;
    bodySettings.mMassPropertiesOverride.mMass = mass;
    bodySettings.mAllowSleeping = false;

    JPH::Body* body = bodyInterface.CreateBody(bodySettings);
    if (body == nullptr)
    {
        return false;
    }
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, JPH::EActivation::Activate);

    // The slider fixes Y/Z translation and all rotation. Its zero is placed at
    // the bolt's start position, hence the limits are relative displacements.
    JPH::SliderConstraintSettings sliderSettings;
    sliderSettings.mAutoDetectPoint = true;
    sliderSettings.SetSliderAxis(JPH::Vec3::sAxisX());
    sliderSettings.mLimitsMin = minX - clampedStartX;
    sliderSettings.mLimitsMax = maxX - clampedStartX;

    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {impl_->anchorBodyId, bodyId};
        JPH::BodyLockMultiWrite bodyLocks(
            impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* anchorBody = bodyLocks.GetBody(0);
        JPH::Body* boltBody = bodyLocks.GetBody(1);
        if (anchorBody != nullptr && boltBody != nullptr)
        {
            rawConstraint = sliderSettings.Create(*anchorBody, *boltBody);
        }
    }
    if (rawConstraint == nullptr)
    {
        bodyInterface.RemoveBody(bodyId);
        bodyInterface.DestroyBody(bodyId);
        return false;
    }
    impl_->physicsSystem.AddConstraint(rawConstraint);

    Impl::JointBinding binding;
    binding.bodyId = bodyId;
    binding.constraint = rawConstraint;
    binding.isSlider = true;
    binding.referenceX = clampedStartX;
    impl_->joints.push_back(std::move(binding));

    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

bool PhysicsWorld::CreateHammerBody(
    const float pivotX,
    const float pivotY,
    const float length,
    const float halfHeight,
    const float halfDepth,
    const float mass,
    const float initialAngle,
    const float minAngle,
    const float maxAngle,
    unsigned int& outHandle,
    const CollisionGroup collisionGroup)
{
    outHandle = 0;
    if (!initialized_ || length <= 0.0f || halfHeight <= 0.0f || halfDepth <= 0.0f
        || mass <= 0.0f)
    {
        return false;
    }

    // Jolt hinge limits are relative to the bodies' initial relative
    // orientation and must fit inside [-pi, pi]. A hammer can travel more than
    // 180 degrees (e.g. vertical-down rest to well past vertical-up cocked),
    // so when the absolute range is wider than that, build the hinge with its
    // zero at the range midpoint and immediately place the body at the real
    // initial pose. referenceAngle below is that hinge zero, not necessarily
    // the displayed rest angle.
    const float absoluteSpan = maxAngle - minAngle;
    const float referenceAngle = (minAngle - initialAngle < -JPH::JPH_PI
                                  || maxAngle - initialAngle > JPH::JPH_PI)
        ? (minAngle + maxAngle) * 0.5f
        : initialAngle;
    const float relativeMin = minAngle - referenceAngle;
    const float relativeMax = maxAngle - referenceAngle;
    if (absoluteSpan <= 0.0f || absoluteSpan > 2.0f * JPH::JPH_PI
        || relativeMin > 0.0f || relativeMax < 0.0f
        || relativeMin < -JPH::JPH_PI || relativeMax > JPH::JPH_PI)
    {
        return false;
    }

    const JPH::Quat initialRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), referenceAngle);
    const JPH::Vec3 pivotOffset = initialRotation * JPH::Vec3(length * 0.5f, 0.0f, 0.0f);
    const JPH::RVec3 center(
        static_cast<float>(pivotX) + pivotOffset.GetX(),
        static_cast<float>(pivotY) + pivotOffset.GetY(),
        pivotOffset.GetZ());

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    JPH::BodyCreationSettings bodySettings(
        new JPH::BoxShape(JPH::Vec3(length * 0.5f, halfHeight, halfDepth)),
        center,
        initialRotation,
        JPH::EMotionType::Dynamic,
        ToObjectLayer(collisionGroup));
    bodySettings.mGravityFactor = 0.0f;
    bodySettings.mOverrideMassProperties =
        JPH::EOverrideMassProperties::CalculateInertia;
    bodySettings.mMassPropertiesOverride.mMass = mass;
    bodySettings.mAllowSleeping = false;

    JPH::Body* body = bodyInterface.CreateBody(bodySettings);
    if (body == nullptr)
    {
        return false;
    }
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, JPH::EActivation::Activate);

    JPH::HingeConstraintSettings hingeSettings;
    hingeSettings.mSpace = JPH::EConstraintSpace::WorldSpace;
    hingeSettings.mPoint1 = hingeSettings.mPoint2 = JPH::RVec3(pivotX, pivotY, 0.0f);
    hingeSettings.mHingeAxis1 = hingeSettings.mHingeAxis2 = JPH::Vec3::sAxisZ();
    hingeSettings.mNormalAxis1 = hingeSettings.mNormalAxis2 = JPH::Vec3::sAxisX();
    hingeSettings.mLimitsMin = relativeMin;
    hingeSettings.mLimitsMax = relativeMax;
    hingeSettings.mMaxFrictionTorque = 0.0f;
    hingeSettings.mMotorSettings.SetTorqueLimit(std::max(50.0f, mass * 400.0f));

    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {impl_->anchorBodyId, bodyId};
        JPH::BodyLockMultiWrite bodyLocks(
            impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* anchorBody = bodyLocks.GetBody(0);
        JPH::Body* hammerBody = bodyLocks.GetBody(1);
        if (anchorBody != nullptr && hammerBody != nullptr)
        {
            rawConstraint = hingeSettings.Create(*anchorBody, *hammerBody);
        }
    }
    if (rawConstraint == nullptr)
    {
        bodyInterface.RemoveBody(bodyId);
        bodyInterface.DestroyBody(bodyId);
        return false;
    }
    impl_->physicsSystem.AddConstraint(rawConstraint);

    if (std::abs(referenceAngle - initialAngle) > 1.0e-5f)
    {
        const JPH::Quat restRotation =
            JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), initialAngle);
        const JPH::Vec3 restOffset =
            restRotation * JPH::Vec3(length * 0.5f, 0.0f, 0.0f);
        bodyInterface.SetPositionAndRotation(
            bodyId,
            JPH::RVec3(pivotX + restOffset.GetX(), pivotY + restOffset.GetY(), restOffset.GetZ()),
            restRotation,
            JPH::EActivation::Activate);
        bodyInterface.SetLinearVelocity(bodyId, JPH::Vec3::sZero());
        bodyInterface.SetAngularVelocity(bodyId, JPH::Vec3::sZero());
    }

    Impl::JointBinding binding;
    binding.bodyId = bodyId;
    binding.constraint = rawConstraint;
    binding.isSlider = false;
    binding.referenceAngle = referenceAngle;
    impl_->joints.push_back(std::move(binding));

    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

bool PhysicsWorld::CreateTriggerWithSearBody(
    const float pivotX,
    const float pivotY,
    const float length,
    const float halfHeight,
    const float halfDepth,
    const float mass,
    const float initialAngle,
    const float minAngle,
    const float maxAngle,
    const float searLength,
    const float searHalfHeight,
    const float searHalfDepth,
    const float searLocalAngle,
    unsigned int& outHandle)
{
    outHandle = 0;
    if (!initialized_ || length <= 0.0f || halfHeight <= 0.0f || halfDepth <= 0.0f
        || mass <= 0.0f || searLength <= 0.0f || searHalfHeight <= 0.0f
        || searHalfDepth <= 0.0f || !std::isfinite(searLocalAngle))
    {
        return false;
    }
    const float relativeMin = minAngle - initialAngle;
    const float relativeMax = maxAngle - initialAngle;
    if (relativeMin > 0.0f || relativeMax < 0.0f
        || relativeMin < -JPH::JPH_PI || relativeMax > JPH::JPH_PI)
    {
        return false;
    }

    JPH::Ref<JPH::StaticCompoundShapeSettings> compound =
        new JPH::StaticCompoundShapeSettings();
    compound->AddShape(
        JPH::Vec3(length * 0.5f, 0.0f, 0.0f),
        JPH::Quat::sIdentity(),
        new JPH::BoxShape(JPH::Vec3(length * 0.5f, halfHeight, halfDepth)));
    compound->AddShape(
        JPH::Vec3(
            std::cos(searLocalAngle) * searLength * 0.5f,
            std::sin(searLocalAngle) * searLength * 0.5f,
            0.0f),
        JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), searLocalAngle),
        new JPH::BoxShape(JPH::Vec3(searLength * 0.5f, searHalfHeight, searHalfDepth)));
    const JPH::ShapeSettings::ShapeResult shapeResult = compound->Create();
    if (shapeResult.HasError())
    {
        return false;
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    JPH::BodyCreationSettings bodySettings(
        shapeResult.Get(),
        JPH::RVec3(pivotX, pivotY, 0.0f),
        JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), initialAngle),
        JPH::EMotionType::Dynamic,
        Layers::ContactC);
    bodySettings.mGravityFactor = 0.0f;
    bodySettings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    bodySettings.mMassPropertiesOverride.mMass = mass;
    bodySettings.mAllowSleeping = false;

    JPH::Body* body = bodyInterface.CreateBody(bodySettings);
    if (body == nullptr)
    {
        return false;
    }
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, JPH::EActivation::Activate);

    JPH::HingeConstraintSettings hingeSettings;
    hingeSettings.mSpace = JPH::EConstraintSpace::WorldSpace;
    hingeSettings.mPoint1 = hingeSettings.mPoint2 = JPH::RVec3(pivotX, pivotY, 0.0f);
    hingeSettings.mHingeAxis1 = hingeSettings.mHingeAxis2 = JPH::Vec3::sAxisZ();
    hingeSettings.mNormalAxis1 = hingeSettings.mNormalAxis2 = JPH::Vec3::sAxisX();
    hingeSettings.mLimitsMin = relativeMin;
    hingeSettings.mLimitsMax = relativeMax;
    hingeSettings.mMaxFrictionTorque = 0.0f;
    hingeSettings.mMotorSettings.SetTorqueLimit(std::max(50.0f, mass * 400.0f));

    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {impl_->anchorBodyId, bodyId};
        JPH::BodyLockMultiWrite bodyLocks(
            impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* anchorBody = bodyLocks.GetBody(0);
        JPH::Body* triggerBody = bodyLocks.GetBody(1);
        if (anchorBody != nullptr && triggerBody != nullptr)
        {
            rawConstraint = hingeSettings.Create(*anchorBody, *triggerBody);
        }
    }
    if (rawConstraint == nullptr)
    {
        bodyInterface.RemoveBody(bodyId);
        bodyInterface.DestroyBody(bodyId);
        return false;
    }
    impl_->physicsSystem.AddConstraint(rawConstraint);

    Impl::JointBinding binding;
    binding.bodyId = bodyId;
    binding.constraint = rawConstraint;
    binding.isSlider = false;
    binding.referenceAngle = initialAngle;
    impl_->joints.push_back(std::move(binding));

    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

bool PhysicsWorld::CreateStaticBox(
    const float centerX,
    const float centerY,
    const float centerZ,
    const float halfX,
    const float halfY,
    const float halfZ,
    unsigned int& outHandle)
{
    outHandle = 0;
    if (!initialized_ || halfX <= 0.0f || halfY <= 0.0f || halfZ <= 0.0f
        || !std::isfinite(centerX) || !std::isfinite(centerY)
        || !std::isfinite(centerZ) || !std::isfinite(halfX)
        || !std::isfinite(halfY) || !std::isfinite(halfZ))
    {
        return false;
    }

    JPH::BodyCreationSettings bodySettings(
        new JPH::BoxShape(JPH::Vec3(halfX, halfY, halfZ)),
        JPH::RVec3(centerX, centerY, centerZ),
        JPH::Quat::sIdentity(),
        JPH::EMotionType::Static,
        Layers::NonMoving);
    bodySettings.mAllowSleeping = false;
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    JPH::Body* body = bodyInterface.CreateBody(bodySettings);
    if (body == nullptr)
    {
        return false;
    }
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, JPH::EActivation::DontActivate);
    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

const std::vector<PhysicsWorld::BodyContact>& PhysicsWorld::GetContactEvents() const
{
    static const std::vector<BodyContact> empty;
    return initialized_ && impl_ ? impl_->contactEvents : empty;
}

const std::vector<PhysicsWorld::BodyContact>& PhysicsWorld::GetContactRemovedEvents() const
{
    static const std::vector<BodyContact> empty;
    return initialized_ && impl_ ? impl_->contactRemovedEvents : empty;
}

void PhysicsWorld::ReleaseBody(const unsigned int handle)
{
    if (!initialized_ || handle == 0 || handle > kMaxBodyHandle)
    {
        return;
    }

    const JPH::BodyID bodyId(handle - 1);
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();

    const auto binding = std::find_if(
        impl_->joints.begin(),
        impl_->joints.end(),
        [&](const Impl::JointBinding& candidate) { return candidate.bodyId == bodyId; });
    if (binding != impl_->joints.end())
    {
        impl_->physicsSystem.RemoveConstraint(binding->constraint);
        impl_->joints.erase(binding);
    }

    if (bodyInterface.IsAdded(bodyId))
    {
        bodyInterface.RemoveBody(bodyId);
        bodyInterface.DestroyBody(bodyId);
    }
}

bool PhysicsWorld::SetBodyCollisionGroup(
    const unsigned int handle, const CollisionGroup collisionGroup)
{
    if (!IsValidBody(handle))
    {
        return false;
    }
    impl_->physicsSystem.GetBodyInterface().SetObjectLayer(
        JPH::BodyID(handle - 1), ToObjectLayer(collisionGroup));
    return true;
}

bool PhysicsWorld::CreatePointMassBody(
    const float x,
    const float y,
    const float mass,
    const bool fixed,
    unsigned int& outHandle)
{
    outHandle = 0;
    if (!initialized_ || !std::isfinite(x) || !std::isfinite(y)
        || !std::isfinite(mass) || mass <= 0.0f)
    {
        return false;
    }

    JPH::BodyCreationSettings settings(
        new JPH::BoxShape(JPH::Vec3(0.012f, 0.012f, 0.018f)),
        JPH::RVec3(x, y, 0.0f),
        JPH::Quat::sIdentity(),
        fixed ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic,
        fixed ? Layers::NonMoving : Layers::Moving);
    // Gravity is applied explicitly by LinkageSystem so the editor can turn
    // gravity on/off and scale it without rebuilding bodies.
    settings.mGravityFactor = 0.0f;
    settings.mAllowSleeping = false;
    if (!fixed)
    {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = mass;
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    JPH::Body* body = bodyInterface.CreateBody(settings);
    if (body == nullptr)
    {
        return false;
    }
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, fixed ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

bool PhysicsWorld::CreateBoxBody3D(
    const float centerX, const float centerY, const float centerZ,
    const float halfX, const float halfY, const float halfZ,
    const float quatX, const float quatY, const float quatZ, const float quatW,
    const float mass, const bool fixed, unsigned int& outHandle)
{
    outHandle = 0;
    const float values[] = {centerX, centerY, centerZ, halfX, halfY, halfZ,
        quatX, quatY, quatZ, quatW, mass};
    for (const float v : values) if (!std::isfinite(v)) return false;
    if (!initialized_ || halfX <= 0.0f || halfY <= 0.0f || halfZ <= 0.0f || mass <= 0.0f) return false;
    const float qnorm = std::sqrt(quatX * quatX + quatY * quatY + quatZ * quatZ + quatW * quatW);
    if (qnorm < 1.0e-5f) return false;
    const JPH::Quat rotation(quatX / qnorm, quatY / qnorm, quatZ / qnorm, quatW / qnorm);
    JPH::BodyCreationSettings settings(
        new JPH::BoxShape(JPH::Vec3(halfX, halfY, halfZ)),
        JPH::RVec3(centerX, centerY, centerZ), rotation,
        fixed ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic,
        fixed ? Layers::NonMoving : Layers::Moving);
    settings.mGravityFactor = 0.0f;
    settings.mAllowSleeping = false;
    if (!fixed)
    {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = mass;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    JPH::Body* body = bodyInterface.CreateBody(settings);
    if (body == nullptr) return false;
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, fixed ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

bool PhysicsWorld::GetBodyRotationQuaternion(
    const unsigned int handle, float& outX, float& outY, float& outZ, float& outW) const
{
    outX = outY = outZ = 0.0f; outW = 1.0f;
    if (!IsValidBody(handle)) return false;
    const JPH::BodyLockRead lock(impl_->physicsSystem.GetBodyLockInterface(), JPH::BodyID(handle - 1));
    if (!lock.Succeeded()) return false;
    const JPH::Quat q = lock.GetBody().GetRotation();
    outX = q.GetX(); outY = q.GetY(); outZ = q.GetZ(); outW = q.GetW();
    return true;
}

bool PhysicsWorld::CreateCompoundBoxBody(
    const float originX,
    const float originY,
    const std::vector<LocalCollisionBox>& boxes,
    const float mass,
    const float halfDepth,
    const bool fixed,
    unsigned int& outHandle,
    const CollisionGroup collisionGroup)
{
    outHandle = 0;
    if (!initialized_ || boxes.empty() || !std::isfinite(originX) || !std::isfinite(originY)
        || !std::isfinite(mass) || mass <= 0.0f || !std::isfinite(halfDepth) || halfDepth <= 0.0f)
    {
        return false;
    }
    JPH::Ref<JPH::StaticCompoundShapeSettings> compound =
        new JPH::StaticCompoundShapeSettings();
    for (const LocalCollisionBox& box : boxes)
    {
        if (!std::isfinite(box.centerX) || !std::isfinite(box.centerY)
            || !std::isfinite(box.halfWidth) || !std::isfinite(box.halfHeight)
            || box.halfWidth <= 0.0f || box.halfHeight <= 0.0f)
        {
            return false;
        }
        compound->AddShape(
            JPH::Vec3(box.centerX, box.centerY, 0.0f),
            JPH::Quat::sIdentity(),
            new JPH::BoxShape(JPH::Vec3(box.halfWidth, box.halfHeight, halfDepth)));
    }
    const JPH::ShapeSettings::ShapeResult shapeResult = compound->Create();
    if (shapeResult.HasError())
    {
        return false;
    }
    const JPH::ObjectLayer layer = fixed ? Layers::NonMoving : ToObjectLayer(collisionGroup);
    JPH::BodyCreationSettings settings(
        shapeResult.Get(),
        JPH::RVec3(originX, originY, 0.0f),
        JPH::Quat::sIdentity(),
        fixed ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic,
        layer);
    settings.mGravityFactor = 0.0f;
    settings.mAllowSleeping = false;
    if (!fixed)
    {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = mass;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    JPH::Body* body = bodyInterface.CreateBody(settings);
    if (body == nullptr)
    {
        return false;
    }
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, fixed ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

bool PhysicsWorld::CreateCompoundBoxBody3D(
    const float originX,
    const float originY,
    const float originZ,
    const std::vector<LocalCollisionBox3D>& boxes,
    const float mass,
    const bool fixed,
    unsigned int& outHandle,
    const CollisionGroup collisionGroup)
{
    outHandle = 0;
    if (!initialized_ || boxes.empty() || !std::isfinite(originX) || !std::isfinite(originY)
        || !std::isfinite(originZ) || !std::isfinite(mass) || mass <= 0.0f)
    {
        return false;
    }
    JPH::Ref<JPH::StaticCompoundShapeSettings> compound =
        new JPH::StaticCompoundShapeSettings();
    for (const LocalCollisionBox3D& box : boxes)
    {
        const float values[] = {box.centerX, box.centerY, box.centerZ,
            box.halfX, box.halfY, box.halfZ,
            box.rotationX, box.rotationY, box.rotationZ};
        for (const float value : values)
        {
            if (!std::isfinite(value)) return false;
        }
        if (box.halfX <= 0.0f || box.halfY <= 0.0f || box.halfZ <= 0.0f) return false;
        compound->AddShape(
            JPH::Vec3(box.centerX, box.centerY, box.centerZ),
            JPH::Quat::sEulerAngles(JPH::Vec3(box.rotationX, box.rotationY, box.rotationZ)),
            new JPH::BoxShape(JPH::Vec3(box.halfX, box.halfY, box.halfZ)));
    }
    const JPH::ShapeSettings::ShapeResult shapeResult = compound->Create();
    if (shapeResult.HasError()) return false;
    const JPH::ObjectLayer layer = fixed ? Layers::NonMoving : ToObjectLayer(collisionGroup);
    JPH::BodyCreationSettings settings(
        shapeResult.Get(),
        JPH::RVec3(originX, originY, originZ),
        JPH::Quat::sIdentity(),
        fixed ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic,
        layer);
    settings.mGravityFactor = 0.0f;
    settings.mAllowSleeping = false;
    if (!fixed)
    {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = mass;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    JPH::Body* body = bodyInterface.CreateBody(settings);
    if (body == nullptr) return false;
    const JPH::BodyID bodyId = body->GetID();
    bodyInterface.AddBody(bodyId, fixed ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
}

bool PhysicsWorld::CreateRevoluteJoint(
    const unsigned int handleA,
    const float worldPointAX,
    const float worldPointAY,
    const unsigned int handleB,
    const float worldPointBX,
    const float worldPointBY)
{
    if (!IsValidBody(handleA) || (handleB != 0 && !IsValidBody(handleB))
        || handleA == handleB || !std::isfinite(worldPointAX) || !std::isfinite(worldPointAY)
        || !std::isfinite(worldPointBX) || !std::isfinite(worldPointBY))
    {
        return false;
    }
    JPH::HingeConstraintSettings settings;
    settings.mSpace = JPH::EConstraintSpace::WorldSpace;
    settings.mPoint1 = JPH::RVec3(worldPointAX, worldPointAY, 0.0f);
    settings.mPoint2 = JPH::RVec3(worldPointBX, worldPointBY, 0.0f);
    settings.mHingeAxis1 = settings.mHingeAxis2 = JPH::Vec3::sAxisZ();
    settings.mNormalAxis1 = settings.mNormalAxis2 = JPH::Vec3::sAxisX();
    settings.mLimitsMin = -JPH::JPH_PI;
    settings.mLimitsMax = JPH::JPH_PI;
    settings.mMaxFrictionTorque = 0.0f;

    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {
            handleB == 0 ? impl_->anchorBodyId : JPH::BodyID(handleA - 1),
            handleB == 0 ? JPH::BodyID(handleA - 1) : JPH::BodyID(handleB - 1),
        };
        JPH::BodyLockMultiWrite bodyLocks(
            impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* bodyA = bodyLocks.GetBody(0);
        JPH::Body* bodyB = bodyLocks.GetBody(1);
        if (bodyA != nullptr && bodyB != nullptr)
        {
            rawConstraint = settings.Create(*bodyA, *bodyB);
        }
    }
    if (rawConstraint == nullptr)
    {
        return false;
    }
    impl_->physicsSystem.AddConstraint(rawConstraint);
    impl_->extraConstraints.emplace_back(rawConstraint);
    return true;
}

bool PhysicsWorld::CreateHingeJoint3D(const unsigned int handleA,
    const float worldPointAX, const float worldPointAY, const float worldPointAZ,
    const unsigned int handleB,
    const float worldPointBX, const float worldPointBY, const float worldPointBZ,
    const float axisX, const float axisY, const float axisZ)
{
    if (!IsValidBody(handleA) || (handleB != 0 && !IsValidBody(handleB)) || handleA == handleB
        || !std::isfinite(worldPointAX) || !std::isfinite(worldPointAY) || !std::isfinite(worldPointAZ)
        || !std::isfinite(worldPointBX) || !std::isfinite(worldPointBY) || !std::isfinite(worldPointBZ)
        || !std::isfinite(axisX) || !std::isfinite(axisY) || !std::isfinite(axisZ)) return false;
    JPH::Vec3 axis(axisX, axisY, axisZ);
    if (axis.LengthSq() < 1.0e-8f) return false;
    axis = axis.Normalized();
    JPH::Vec3 normal = axis.Cross(JPH::Vec3::sAxisX());
    if (normal.LengthSq() < 0.01f) normal = axis.Cross(JPH::Vec3::sAxisY());
    normal = normal.Normalized();
    JPH::HingeConstraintSettings settings;
    settings.mSpace = JPH::EConstraintSpace::WorldSpace;
    settings.mPoint1 = handleB == 0
        ? JPH::RVec3(worldPointBX, worldPointBY, worldPointBZ)
        : JPH::RVec3(worldPointAX, worldPointAY, worldPointAZ);
    settings.mPoint2 = handleB == 0
        ? JPH::RVec3(worldPointAX, worldPointAY, worldPointAZ)
        : JPH::RVec3(worldPointBX, worldPointBY, worldPointBZ);
    settings.mHingeAxis1 = settings.mHingeAxis2 = axis;
    settings.mNormalAxis1 = settings.mNormalAxis2 = normal;
    settings.mLimitsMin = -JPH::JPH_PI;
    settings.mLimitsMax = JPH::JPH_PI;
    settings.mMaxFrictionTorque = 0.0f;
    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {
            handleB == 0 ? impl_->anchorBodyId : JPH::BodyID(handleA - 1),
            handleB == 0 ? JPH::BodyID(handleA - 1) : JPH::BodyID(handleB - 1)};
        JPH::BodyLockMultiWrite bodyLocks(impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* bodyA = bodyLocks.GetBody(0);
        JPH::Body* bodyB = bodyLocks.GetBody(1);
        if (bodyA != nullptr && bodyB != nullptr) rawConstraint = settings.Create(*bodyA, *bodyB);
    }
    if (rawConstraint == nullptr) return false;
    impl_->physicsSystem.AddConstraint(rawConstraint);
    impl_->extraConstraints.emplace_back(rawConstraint);
    return true;
}

bool PhysicsWorld::CreateDistanceLink3D(const unsigned int handleA,
    const float worldPointAX, const float worldPointAY, const float worldPointAZ,
    const unsigned int handleB,
    const float worldPointBX, const float worldPointBY, const float worldPointBZ,
    const float distance)
{
    if (!IsValidBody(handleA) || (handleB != 0 && !IsValidBody(handleB)) || handleA == handleB
        || !(distance > 0.0f) || !std::isfinite(distance)
        || !std::isfinite(worldPointAX) || !std::isfinite(worldPointAY) || !std::isfinite(worldPointAZ)
        || !std::isfinite(worldPointBX) || !std::isfinite(worldPointBY) || !std::isfinite(worldPointBZ))
        return false;
    JPH::DistanceConstraintSettings settings;
    settings.mSpace = JPH::EConstraintSpace::WorldSpace;
    settings.mPoint1 = JPH::RVec3(worldPointAX, worldPointAY, worldPointAZ);
    settings.mPoint2 = JPH::RVec3(worldPointBX, worldPointBY, worldPointBZ);
    settings.mMinDistance = distance;
    settings.mMaxDistance = distance;
    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {
            handleB == 0 ? impl_->anchorBodyId : JPH::BodyID(handleA - 1),
            handleB == 0 ? JPH::BodyID(handleA - 1) : JPH::BodyID(handleB - 1)};
        JPH::BodyLockMultiWrite bodyLocks(impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* bodyA = bodyLocks.GetBody(0);
        JPH::Body* bodyB = bodyLocks.GetBody(1);
        if (bodyA != nullptr && bodyB != nullptr) rawConstraint = settings.Create(*bodyA, *bodyB);
    }
    if (rawConstraint == nullptr) return false;
    impl_->physicsSystem.AddConstraint(rawConstraint);
    impl_->extraConstraints.emplace_back(rawConstraint);
    return true;
}

bool PhysicsWorld::CreateDistanceLink(
    const unsigned int handleA,
    const float worldPointAX,
    const float worldPointAY,
    const unsigned int handleB,
    const float worldPointBX,
    const float worldPointBY,
    const float distance)
{
    if (!IsValidBody(handleA) || !IsValidBody(handleB) || handleA == handleB
        || !(distance > 0.0f) || !std::isfinite(distance))
    {
        return false;
    }

    JPH::DistanceConstraintSettings settings;
    settings.mSpace = JPH::EConstraintSpace::WorldSpace;
    settings.mPoint1 = JPH::RVec3(worldPointAX, worldPointAY, 0.0f);
    settings.mPoint2 = JPH::RVec3(worldPointBX, worldPointBY, 0.0f);
    settings.mMinDistance = distance;
    settings.mMaxDistance = distance;

    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {JPH::BodyID(handleA - 1), JPH::BodyID(handleB - 1)};
        JPH::BodyLockMultiWrite bodyLocks(
            impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* bodyA = bodyLocks.GetBody(0);
        JPH::Body* bodyB = bodyLocks.GetBody(1);
        if (bodyA != nullptr && bodyB != nullptr)
        {
            rawConstraint = settings.Create(*bodyA, *bodyB);
        }
    }
    if (rawConstraint == nullptr)
    {
        return false;
    }
    impl_->physicsSystem.AddConstraint(rawConstraint);
    impl_->extraConstraints.emplace_back(rawConstraint);
    return true;
}

bool PhysicsWorld::IsValidBody(const unsigned int handle) const
{
    if (!initialized_ || handle == 0 || handle > kMaxBodyHandle)
    {
        return false;
    }

    return impl_->physicsSystem.GetBodyInterface().IsAdded(JPH::BodyID(handle - 1));
}

float PhysicsWorld::GetBodyPositionX(const unsigned int handle) const
{
    if (!IsValidBody(handle))
    {
        return 0.0f;
    }

    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(),
        JPH::BodyID(handle - 1));
    if (!lock.Succeeded())
    {
        return 0.0f;
    }

    return lock.GetBody().GetPosition().GetX();
}

int PhysicsWorld::GetBodyMotionType(const unsigned int handle) const
{
    if (!IsValidBody(handle))
    {
        return -1;
    }

    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(),
        JPH::BodyID(handle - 1));
    if (!lock.Succeeded())
    {
        return -1;
    }

    return static_cast<int>(lock.GetBody().GetMotionType());
}

float PhysicsWorld::GetBodyVelocityX(const unsigned int handle) const
{
    if (!IsValidBody(handle))
    {
        return 0.0f;
    }

    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(),
        JPH::BodyID(handle - 1));
    if (!lock.Succeeded())
    {
        return 0.0f;
    }

    return lock.GetBody().GetLinearVelocity().GetX();
}

bool PhysicsWorld::GetBodyLinearVelocity(
    const unsigned int handle,
    float& outX,
    float& outY,
    float& outZ) const
{
    outX = 0.0f;
    outY = 0.0f;
    outZ = 0.0f;
    if (!IsValidBody(handle))
    {
        return false;
    }
    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(),
        JPH::BodyID(handle - 1));
    if (!lock.Succeeded())
    {
        return false;
    }
    const JPH::Vec3 velocity = lock.GetBody().GetLinearVelocity();
    outX = velocity.GetX();
    outY = velocity.GetY();
    outZ = velocity.GetZ();
    return true;
}

bool PhysicsWorld::GetBodyAngularVelocity(
    const unsigned int handle, float& outX, float& outY, float& outZ) const
{
    outX = outY = outZ = 0.0f;
    if (!IsValidBody(handle)) return false;
    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(), JPH::BodyID(handle - 1));
    if (!lock.Succeeded()) return false;
    const JPH::Vec3 velocity = lock.GetBody().GetAngularVelocity();
    outX = velocity.GetX();
    outY = velocity.GetY();
    outZ = velocity.GetZ();
    return true;
}

bool PhysicsWorld::GetBodyPosition(
    const unsigned int handle,
    float& outX,
    float& outY,
    float& outZ) const
{
    outX = 0.0f;
    outY = 0.0f;
    outZ = 0.0f;
    if (!IsValidBody(handle))
    {
        return false;
    }

    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(),
        JPH::BodyID(handle - 1));
    if (!lock.Succeeded())
    {
        return false;
    }

    const JPH::RVec3 position = lock.GetBody().GetPosition();
    outX = position.GetX();
    outY = position.GetY();
    outZ = position.GetZ();
    return true;
}

float PhysicsWorld::GetBodyAngleZ(const unsigned int handle) const
{
    if (!IsValidBody(handle))
    {
        return 0.0f;
    }

    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(),
        JPH::BodyID(handle - 1));
    if (!lock.Succeeded())
    {
        return 0.0f;
    }

    return lock.GetBody().GetRotation().GetRotationAngle(JPH::Vec3::sAxisZ());
}

float PhysicsWorld::GetBodyAngularVelocityZ(const unsigned int handle) const
{
    if (!IsValidBody(handle))
    {
        return 0.0f;
    }

    const JPH::BodyLockRead lock(
        impl_->physicsSystem.GetBodyLockInterface(),
        JPH::BodyID(handle - 1));
    if (!lock.Succeeded())
    {
        return 0.0f;
    }

    return lock.GetBody().GetAngularVelocity().GetZ();
}

float PhysicsWorld::GetSimulatedTime() const
{
    return simulatedTime_;
}

bool PhysicsWorld::SetBoltLimits(
    const unsigned int handle,
    const float minX,
    const float maxX)
{
    if (!IsValidBody(handle) || maxX <= minX)
    {
        return false;
    }

    Impl::JointBinding* binding = impl_->FindJoint(handle);
    if (binding == nullptr || !binding->isSlider)
    {
        return false;
    }

    auto* slider = static_cast<JPH::SliderConstraint*>(binding->constraint.GetPtr());
    const float anchor = binding->referenceX;
    if (minX <= anchor && anchor <= maxX)
    {
        slider->SetLimits(minX - anchor, maxX - anchor);
        return true;
    }

    // The new travel range no longer covers the constraint's zero position.
    // Rebuild the slider at the (clamped) current bolt position. This is the
    // same strategy the editor uses when a tuned dimension crosses its anchor.
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    if (!GetBodyPosition(handle, x, y, z))
    {
        return false;
    }
    const float newAnchor = std::clamp(x, minX, maxX);
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    const JPH::BodyID bodyId = binding->bodyId;

    impl_->physicsSystem.RemoveConstraint(slider);
    bodyInterface.SetLinearVelocity(bodyId, JPH::Vec3::sZero());
    bodyInterface.SetAngularVelocity(bodyId, JPH::Vec3::sZero());
    bodyInterface.SetPositionAndRotation(
        bodyId,
        JPH::RVec3(newAnchor, y, z),
        JPH::Quat::sIdentity(),
        JPH::EActivation::Activate);

    JPH::SliderConstraintSettings settings;
    settings.mAutoDetectPoint = true;
    settings.SetSliderAxis(JPH::Vec3::sAxisX());
    settings.mLimitsMin = minX - newAnchor;
    settings.mLimitsMax = maxX - newAnchor;

    JPH::TwoBodyConstraint* rawConstraint = nullptr;
    {
        const JPH::BodyID bodyIds[2] = {impl_->anchorBodyId, bodyId};
        JPH::BodyLockMultiWrite bodyLocks(
            impl_->physicsSystem.GetBodyLockInterface(), bodyIds, 2);
        JPH::Body* anchorBody = bodyLocks.GetBody(0);
        JPH::Body* boltBody = bodyLocks.GetBody(1);
        if (anchorBody != nullptr && boltBody != nullptr)
        {
            rawConstraint = settings.Create(*anchorBody, *boltBody);
        }
    }
    if (rawConstraint == nullptr)
    {
        return false;
    }
    impl_->physicsSystem.AddConstraint(rawConstraint);
    binding->constraint = rawConstraint;
    binding->referenceX = newAnchor;
    return true;
}

bool PhysicsWorld::SetHammerLimits(
    const unsigned int handle,
    const float minAngle,
    const float maxAngle)
{
    if (!IsValidBody(handle) || maxAngle <= minAngle)
    {
        return false;
    }

    Impl::JointBinding* binding = impl_->FindJoint(handle);
    if (binding == nullptr || binding->isSlider)
    {
        return false;
    }

    auto* hinge = static_cast<JPH::HingeConstraint*>(binding->constraint.GetPtr());
    // The reference (zero) angle must remain inside the limits. Widen toward
    // zero rather than rejecting an editor range that shifted to one side.
    const float relativeMin = std::min(0.0f, minAngle - binding->referenceAngle);
    const float relativeMax = std::max(0.0f, maxAngle - binding->referenceAngle);
    hinge->SetLimits(
        std::clamp(relativeMin, -JPH::JPH_PI, 0.0f),
        std::clamp(relativeMax, 0.0f, JPH::JPH_PI));
    return true;
}

bool PhysicsWorld::SetBodyPositionX(const unsigned int handle, const float x)
{
    if (!IsValidBody(handle))
    {
        return false;
    }

    const Impl::JointBinding* binding = impl_->FindJoint(handle);
    if (binding == nullptr || !binding->isSlider)
    {
        return false;
    }

    const auto* slider =
        static_cast<const JPH::SliderConstraint*>(binding->constraint.GetPtr());
    const float clampedX = std::clamp(
        x,
        binding->referenceX + slider->GetLimitsMin(),
        binding->referenceX + slider->GetLimitsMax());

    float currentX = 0.0f;
    float y = 1.0f;
    float z = 0.0f;
    (void)GetBodyPosition(handle, currentX, y, z);
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.SetLinearVelocity(binding->bodyId, JPH::Vec3::sZero());
    bodyInterface.SetAngularVelocity(binding->bodyId, JPH::Vec3::sZero());
    bodyInterface.SetPosition(
        binding->bodyId,
        JPH::RVec3(clampedX, y, z),
        JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld::SetBodyServoTarget(
    const unsigned int handle,
    const float targetX,
    const float maxSpeed)
{
    if (!IsValidBody(handle))
    {
        return false;
    }

    const Impl::JointBinding* binding = impl_->FindJoint(handle);
    if (binding == nullptr || !binding->isSlider)
    {
        return false;
    }

    const auto* slider =
        static_cast<const JPH::SliderConstraint*>(binding->constraint.GetPtr());
    const float clampedTarget = std::clamp(
        targetX,
        binding->referenceX + slider->GetLimitsMin(),
        binding->referenceX + slider->GetLimitsMax());
    const float currentX = GetBodyPositionX(handle);
    const float safeMaxSpeed = std::max(0.0f, maxSpeed);
    const float desired = std::clamp(
        (clampedTarget - currentX) * 10.0f, -safeMaxSpeed, safeMaxSpeed);

    const JPH::BodyID bodyId = binding->bodyId;
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();

    if (!bodyInterface.IsActive(bodyId))
    {
        bodyInterface.ActivateBody(bodyId);
    }
    bodyInterface.SetLinearVelocity(
        bodyId,
        JPH::Vec3(desired, 0.0f, 0.0f));

    // Verify: this Jolt version's SetLinearVelocity returns void, so read
    // the velocity back to confirm the write stuck
    return std::abs(bodyInterface.GetLinearVelocity(bodyId).GetX() - desired) < 0.01f;
}

bool PhysicsWorld::SetHammerServoTarget(
    const unsigned int handle,
    const float targetAngle,
    const float maxAngularSpeed)
{
    if (!IsValidBody(handle))
    {
        return false;
    }

    Impl::JointBinding* binding = impl_->FindJoint(handle);
    if (binding == nullptr || binding->isSlider)
    {
        return false;
    }

    auto* hinge = static_cast<JPH::HingeConstraint*>(binding->constraint.GetPtr());
    const float relativeTarget = std::clamp(
        targetAngle - binding->referenceAngle,
        hinge->GetLimitsMin(),
        hinge->GetLimitsMax());
    const float currentAngle = GetBodyAngleZ(handle) - binding->referenceAngle;
    const float safeMaxSpeed = std::max(0.0f, maxAngularSpeed);
    const float desiredAngularSpeed = std::clamp(
        (relativeTarget - currentAngle) * 14.0f,
        -safeMaxSpeed,
        safeMaxSpeed);

    hinge->SetMotorState(JPH::EMotorState::Velocity);
    hinge->SetTargetAngularVelocity(desiredAngularSpeed);

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    if (!bodyInterface.IsActive(binding->bodyId))
    {
        bodyInterface.ActivateBody(binding->bodyId);
    }
    return true;
}

bool PhysicsWorld::StopBody(const unsigned int handle)
{
    if (!IsValidBody(handle))
    {
        return false;
    }

    Impl::JointBinding* binding = impl_->FindJoint(handle);
    if (binding == nullptr)
    {
        return false;
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.SetLinearVelocity(binding->bodyId, JPH::Vec3::sZero());
    bodyInterface.SetAngularVelocity(binding->bodyId, JPH::Vec3::sZero());
    if (!binding->isSlider)
    {
        static_cast<JPH::HingeConstraint*>(binding->constraint.GetPtr())
            ->SetMotorState(JPH::EMotorState::Off);
    }
    return true;
}

bool PhysicsWorld::AddBodyTorqueZ(const unsigned int handle, const float torque)
{
    if (!IsValidBody(handle))
    {
        return false;
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.AddTorque(
        JPH::BodyID(handle - 1),
        JPH::Vec3(0.0f, 0.0f, torque),
        JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld::AddBodyForceX(const unsigned int handle, const float force)
{
    if (!IsValidBody(handle))
    {
        return false;
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.AddForce(
        JPH::BodyID(handle - 1),
        JPH::Vec3(force, 0.0f, 0.0f),
        JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld::AddBodyImpulseX(const unsigned int handle, const float impulse)
{
    if (!IsValidBody(handle))
    {
        return false;
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.AddImpulse(
        JPH::BodyID(handle - 1),
        JPH::Vec3(impulse, 0.0f, 0.0f));
    return true;
}

bool PhysicsWorld::AddBodyForce(const unsigned int handle, const float forceX, const float forceY)
{
    if (!IsValidBody(handle) || !std::isfinite(forceX) || !std::isfinite(forceY))
    {
        return false;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.AddForce(
        JPH::BodyID(handle - 1),
        JPH::Vec3(forceX, forceY, 0.0f),
        JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld::AddBodyForceAtPoint(
    const unsigned int handle,
    const float forceX,
    const float forceY,
    const float worldX,
    const float worldY)
{
    if (!IsValidBody(handle) || !std::isfinite(forceX) || !std::isfinite(forceY)
        || !std::isfinite(worldX) || !std::isfinite(worldY))
    {
        return false;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.AddForce(
        JPH::BodyID(handle - 1),
        JPH::Vec3(forceX, forceY, 0.0f),
        JPH::RVec3(worldX, worldY, 0.0f),
        JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld::AddBodyForce3D(
    const unsigned int handle, const float forceX, const float forceY, const float forceZ)
{
    if (!IsValidBody(handle) || !std::isfinite(forceX) || !std::isfinite(forceY)
        || !std::isfinite(forceZ))
    {
        return false;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.AddForce(
        JPH::BodyID(handle - 1),
        JPH::Vec3(forceX, forceY, forceZ),
        JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld::AddBodyForceAtPoint3D(
    const unsigned int handle,
    const float forceX, const float forceY, const float forceZ,
    const float worldX, const float worldY, const float worldZ)
{
    if (!IsValidBody(handle) || !std::isfinite(forceX) || !std::isfinite(forceY)
        || !std::isfinite(forceZ) || !std::isfinite(worldX) || !std::isfinite(worldY)
        || !std::isfinite(worldZ))
    {
        return false;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    bodyInterface.AddForce(
        JPH::BodyID(handle - 1),
        JPH::Vec3(forceX, forceY, forceZ),
        JPH::RVec3(worldX, worldY, worldZ),
        JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld::SetPointBodyPosition(const unsigned int handle, const float x, const float y)
{
    if (!IsValidBody(handle) || !std::isfinite(x) || !std::isfinite(y))
    {
        return false;
    }
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    const JPH::BodyID bodyId(handle - 1);
    bodyInterface.SetLinearVelocity(bodyId, JPH::Vec3::sZero());
    bodyInterface.SetAngularVelocity(bodyId, JPH::Vec3::sZero());
    bodyInterface.SetPositionAndRotation(
        bodyId, JPH::RVec3(x, y, 0.0f), JPH::Quat::sIdentity(), JPH::EActivation::Activate);
    return true;
}

} // namespace gunforge
