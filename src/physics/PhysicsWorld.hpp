#pragma once

#include <memory>
#include <vector>

namespace gunforge
{

class PhysicsWorld
{
public:
    // Mechanism bodies live in "Mechanism" and only collide with the static
    // world (as before). ContactA/ContactB (hammer/pin) and ContactA/ContactC
    // (hammer/sear) form explicit moving-vs-moving pairs for live experiments.
    enum class CollisionGroup
    {
        Mechanism,
        ContactA,
        ContactB,
        ContactC,
    };

    struct Settings
    {
        int fixedStepsPerSecond = 240;
        int collisionSteps = 1;
        bool startPaused = false;
    };

    struct BodyContact
    {
        unsigned int bodyA = 0;
        unsigned int bodyB = 0;
    };

    PhysicsWorld();
    ~PhysicsWorld();

    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    bool Initialize(const Settings& settings);
    void Step(float fixedDeltaSeconds);
    void Shutdown();

    [[nodiscard]] bool IsInitialized() const;
    [[nodiscard]] bool IsPaused() const;
    void SetPaused(bool paused);

    // Bodies are referenced by opaque handles (0 = invalid). Both mechanism
    // parts are dynamic Jolt bodies attached to a hidden static frame:
    // the bolt with a prismatic slider along +X, the hammer with a revolute
    // hinge around +Z.
    bool CreateBoltBody(
        float startX,
        float minX,
        float maxX,
        float halfY,
        float halfZ,
        float mass,
        unsigned int& outHandle);
    // Generic dynamic box on a world-X slider (used by the bolt group baker
    // for both the bolt body and its isolated firing-pin strike track).
    bool CreateSliderBody(
        float startX,
        float minX,
        float maxX,
        float halfX,
        float halfY,
        float halfZ,
        float mass,
        unsigned int& outHandle,
        CollisionGroup collisionGroup = CollisionGroup::Mechanism,
        float centerY = 1.0f,
        float centerZ = 0.0f,
        float rotationZ = 0.0f);
    bool CreateHammerBody(
        float pivotX,
        float pivotY,
        float length,
        float halfHeight,
        float halfDepth,
        float mass,
        float initialAngle,
        float minAngle,
        float maxAngle,
        unsigned int& outHandle,
        CollisionGroup collisionGroup = CollisionGroup::Mechanism);
    // Static obstacle that collides with all non-static contact groups.
    // Used for the realtime primer boundary.
    bool CreateStaticBox(
        float centerX,
        float centerY,
        float centerZ,
        float halfX,
        float halfY,
        float halfZ,
        unsigned int& outHandle);
    // Optional compound trigger lever + attached sear arm (body-local X lever,
    // sear arm starting at the hinge at searLocalAngle); ContactC layer.
    bool CreateTriggerWithSearBody(
        float pivotX,
        float pivotY,
        float length,
        float halfHeight,
        float halfDepth,
        float mass,
        float initialAngle,
        float minAngle,
        float maxAngle,
        float searLength,
        float searHalfHeight,
        float searHalfDepth,
        float searLocalAngle,
        unsigned int& outHandle);
    void ReleaseBody(unsigned int handle);
    // Changes which collision filter group a body belongs to. Used by the
    // realtime sear to stay disengaged while the hammer cocks/falls.
    bool SetBodyCollisionGroup(unsigned int handle, CollisionGroup collisionGroup);
    // Rigid distance link (constant rod length) between world-space anchor
    // points on two existing dynamic bodies. Used for the trigger->sear link.
    bool CreateDistanceLink(
        unsigned int handleA,
        float worldPointAX,
        float worldPointAY,
        unsigned int handleB,
        float worldPointBX,
        float worldPointBY,
        float distance);

    [[nodiscard]] bool IsValidBody(unsigned int handle) const;
    // -1 = invalid handle, else JPH::EMotionType (0 static, 1 kinematic, 2 dynamic)
    [[nodiscard]] int GetBodyMotionType(unsigned int handle) const;
    [[nodiscard]] bool GetBodyPosition(
        unsigned int handle,
        float& outX,
        float& outY,
        float& outZ) const;
    [[nodiscard]] float GetBodyPositionX(unsigned int handle) const;
    [[nodiscard]] float GetBodyVelocityX(unsigned int handle) const;
    // Rotation around the hinge axis (+Z), in radians.
    [[nodiscard]] float GetBodyAngleZ(unsigned int handle) const;
    [[nodiscard]] float GetBodyAngularVelocityZ(unsigned int handle) const;
    [[nodiscard]] float GetSimulatedTime() const;
    // Pairs that gained a real Jolt contact during the most recent Step.
    // Filled by OnContactAdded; cleared at the start of every Step.
    [[nodiscard]] const std::vector<BodyContact>& GetContactEvents() const;
    // Pairs whose last contact manifold disappeared during the most recent
    // Step (OnContactRemoved). Also cleared at the start of every Step.
    [[nodiscard]] const std::vector<BodyContact>& GetContactRemovedEvents() const;

    // Slider limits are world-space X positions. If the new range no longer
    // contains the constraint origin the slider is rebuilt at the clamped
    // bolt position, so the body is always safely inside its limits.
    bool SetBoltLimits(unsigned int handle, float minX, float maxX);
    // Teleports a slider body along its axis and clears its velocity. Used
    // when switching the main app between live and baked bolt playback.
    bool SetBodyPositionX(unsigned int handle, float x);
    // Hinge limits are absolute hammer angles in radians. The passed range is
    // widened if needed so that the constraint's zero/reference angle remains
    // reachable, as required by Jolt.
    bool SetHammerLimits(unsigned int handle, float minAngle, float maxAngle);

    // Velocity servo for the bolt: drives toward targetX with a proportional
    // gain, capped at maxSpeed. Targets outside the slider limits are clamped.
    bool SetBodyServoTarget(unsigned int handle, float targetX, float maxSpeed);
    // Angular velocity servo for the hammer, in radians and radians/second.
    bool SetHammerServoTarget(unsigned int handle, float targetAngle, float maxAngularSpeed);
    // Apply a Z-axis torque for the next Step (Jolt clears accumulated forces
    // after each update, so call this again every fixed step for a spring).
    bool AddBodyTorqueZ(unsigned int handle, float torque);
    // X-axis force/impulse for the isolated firing-pin spring and hammer blow.
    bool AddBodyForceX(unsigned int handle, float force);
    bool AddBodyImpulseX(unsigned int handle, float impulse);
    // Brings a mechanism body to rest and disables any hinge motor.
    bool StopBody(unsigned int handle);

private:
    struct Impl;

    Settings settings_{};
    std::unique_ptr<Impl> impl_;
    bool initialized_ = false;
    bool paused_ = false;
    float simulatedTime_ = 0.0f;
};

} // namespace gunforge
