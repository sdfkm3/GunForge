#pragma once

#include <memory>

namespace gunforge
{

class PhysicsWorld
{
public:
    struct Settings
    {
        int fixedStepsPerSecond = 240;
        int collisionSteps = 1;
        bool startPaused = false;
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
        unsigned int& outHandle);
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
        unsigned int& outHandle);
    void ReleaseBody(unsigned int handle);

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
