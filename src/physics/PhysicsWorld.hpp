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

    // Bodies are referenced by opaque handles (0 = invalid).
    // The bolt body is a dynamic box constrained to a world-space slider
    // along +X with the given absolute travel limits.
    bool CreateBoltBody(
        float startX,
        float minX,
        float maxX,
        float halfY,
        float halfZ,
        float mass,
        unsigned int& outHandle);
    void ReleaseBody(unsigned int handle);

    [[nodiscard]] bool IsValidBody(unsigned int handle) const;
    // -1 = invalid handle, else JPH::EMotionType (0 static, 1 kinematic, 2 dynamic)
    [[nodiscard]] int GetBodyMotionType(unsigned int handle) const;
    [[nodiscard]] float GetBodyPositionX(unsigned int handle) const;
    [[nodiscard]] float GetBodyVelocityX(unsigned int handle) const;
    [[nodiscard]] float GetSimulatedTime() const;

    // Velocity servo: drives the body toward targetX with a proportional
    // gain, capped at maxSpeed. Call every frame while control is wanted.
    // Returns false if the velocity could not be applied.
    bool SetBodyServoTarget(unsigned int handle, float targetX, float maxSpeed);

private:
    struct Impl;

    Settings settings_{};
    std::unique_ptr<Impl> impl_;
    bool initialized_ = false;
    bool paused_ = false;
    float simulatedTime_ = 0.0f;
};

} // namespace gunforge
