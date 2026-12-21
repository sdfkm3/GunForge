#include "physics/PhysicsWorld.hpp"

#include <algorithm>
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
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Constraints/Constraint.h>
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

namespace Layers
{
constexpr JPH::ObjectLayer NonMoving = 0;
constexpr JPH::ObjectLayer Moving = 1;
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
        // fight each other through contact constraints. Moving bodies only
        // collide with the non-moving world; moving-vs-moving is reserved for
        // future loose parts, which are not simulated yet.
        return (object1 == Layers::Moving) != (object2 == Layers::Moving);
    }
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

    // Hidden static body that anchors both mechanism constraints. Its shape
    // sits far from the workbench and never participates in visible gameplay.
    JPH::BodyID anchorBodyId;

    // PhysicsSystem does not own constraints. These references are declared
    // after physicsSystem so they are released before it shuts down.
    std::vector<JointBinding> joints;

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

    JPH::RegisterDefaultAllocator();
    JPH::Trace = TraceImpl;
#ifdef JPH_ENABLE_ASSERTS
    JPH::AssertFailed = AssertFailedImpl;
#endif
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();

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
        Shutdown();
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
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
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
    unsigned int& outHandle)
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
        JPH::RVec3(clampedStartX, 1.0f, 0.0f),
        JPH::Quat::sIdentity(),
        JPH::EMotionType::Dynamic,
        Layers::Moving);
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
    unsigned int& outHandle)
{
    outHandle = 0;
    if (!initialized_ || length <= 0.0f || halfHeight <= 0.0f || halfDepth <= 0.0f
        || mass <= 0.0f)
    {
        return false;
    }

    // Jolt hinge limits must straddle zero. Here zero is the hinge's initial
    // relative orientation, so check the range against the initial angle and
    // keep the relative limits inside [-pi, pi].
    const float relativeMin = minAngle - initialAngle;
    const float relativeMax = maxAngle - initialAngle;
    if (relativeMin > 0.0f || relativeMax < 0.0f
        || relativeMin < -JPH::JPH_PI || relativeMax > JPH::JPH_PI)
    {
        return false;
    }

    const JPH::Quat initialRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), initialAngle);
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
        Layers::Moving);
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

    Impl::JointBinding binding;
    binding.bodyId = bodyId;
    binding.constraint = rawConstraint;
    binding.isSlider = false;
    binding.referenceAngle = initialAngle;
    impl_->joints.push_back(std::move(binding));

    outHandle = bodyId.GetIndexAndSequenceNumber() + 1;
    return true;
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

} // namespace gunforge
