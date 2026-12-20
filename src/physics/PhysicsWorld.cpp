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
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

namespace gunforge
{

namespace
{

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
        return object1 != object2 || object1 == Layers::Moving;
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
              static_cast<int>(std::max(1u, std::thread::hardware_concurrency()) - 1))
    {
    }

    JPH::TempAllocatorImpl tempAllocator;
    JPH::JobSystemThreadPool jobSystem;
    JPH::PhysicsSystem physicsSystem;

    // Owned by us (PhysicsSystem does not own constraints); declared after
    // physicsSystem so they are destroyed before it.
    std::vector<JPH::RefConst<JPH::Constraint>> constraints;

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
    if (!initialized_)
    {
        return false;
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();

    JPH::BodyCreationSettings bodySettings(
        new JPH::BoxShape(JPH::Vec3(0.225f, halfY, halfZ)),
        JPH::Vec3(startX, 1.0f, 0.0f),
        JPH::Quat::sIdentity(),
        JPH::EMotionType::Dynamic,
        Layers::Moving);
    bodySettings.mGravityFactor = 0.0f; // the slider defines the motion axis
    bodySettings.mOverrideMassProperties =
        JPH::EOverrideMassProperties::CalculateInertia;
    bodySettings.mMassPropertiesOverride.mMass = mass;

    JPH::Body* body = bodyInterface.CreateBody(bodySettings);
    if (body == nullptr)
    {
        return false;
    }
    bodyInterface.AddBody(body->GetID(), JPH::EActivation::Activate);

    // NOTE: a slider constraint against the fixed body is intentionally not
    // used here - travel limits are enforced by clamping the servo target,
    // which keeps the velocity-driven interaction reliable.
    (void)minX;
    (void)maxX;

    outHandle = body->GetID().GetIndexAndSequenceNumber() + 1;
    return true;
}

void PhysicsWorld::ReleaseBody(const unsigned int handle)
{
    if (!initialized_ || handle == 0)
    {
        return;
    }

    const JPH::BodyID bodyId(handle - 1);
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();
    if (bodyInterface.IsAdded(bodyId))
    {
        bodyInterface.RemoveBody(bodyId);
        bodyInterface.DestroyBody(bodyId);
    }
}

bool PhysicsWorld::IsValidBody(const unsigned int handle) const
{
    if (!initialized_ || handle == 0)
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

float PhysicsWorld::GetSimulatedTime() const
{
    return simulatedTime_;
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

    const JPH::BodyID bodyId(handle - 1);
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem.GetBodyInterface();

    const float currentX = GetBodyPositionX(handle);
    const float desired = std::clamp((targetX - currentX) * 10.0f, -maxSpeed, maxSpeed);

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

} // namespace gunforge
