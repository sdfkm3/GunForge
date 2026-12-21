#include <cmath>
#include <iostream>

#include "physics/PhysicsWorld.hpp"

namespace
{

constexpr float kFixedDelta = 1.0f / 240.0f;

int Expect(const bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << "[FAIL] " << message << '\n';
        return 1;
    }

    std::cout << "[PASS] " << message << '\n';
    return 0;
}

bool Near(const float a, const float b, const float epsilon = 0.01f)
{
    return std::abs(a - b) <= epsilon;
}

void StepSeconds(
    gunforge::PhysicsWorld& world,
    const float seconds,
    const unsigned int boltHandle,
    const float boltTarget,
    const unsigned int hammerHandle,
    const float hammerTarget)
{
    const int steps = static_cast<int>(seconds / kFixedDelta);
    for (int i = 0; i < steps; ++i)
    {
        if (boltHandle != 0)
        {
            world.SetBodyServoTarget(boltHandle, boltTarget, 4.0f);
        }
        if (hammerHandle != 0)
        {
            world.SetHammerServoTarget(hammerHandle, hammerTarget, 10.0f);
        }
        world.Step(kFixedDelta);
    }
}

void StepIdle(gunforge::PhysicsWorld& world, const float seconds)
{
    const int steps = static_cast<int>(seconds / kFixedDelta);
    for (int i = 0; i < steps; ++i)
    {
        world.Step(kFixedDelta);
    }
}

} // namespace

int main()
{
    using gunforge::PhysicsWorld;

    int failures = 0;
    PhysicsWorld world{};
    PhysicsWorld::Settings settings{};
    settings.fixedStepsPerSecond = 240;
    failures += Expect(world.Initialize(settings), "physics world initializes");
    failures += Expect(world.IsInitialized(), "physics world reports initialized");

    // Invalid setup is rejected without producing a handle.
    unsigned int invalidHandle = 123;
    failures += Expect(
        !world.CreateBoltBody(0.0f, 1.0f, -1.0f, 0.25f, 0.25f, 1.0f, invalidHandle),
        "slider with an inverted range is rejected");
    failures += Expect(invalidHandle == 0, "rejected slider clears its output handle");
    failures += Expect(
        !world.CreateHammerBody(-1.0f, 1.0f, 0.5f, 0.05f, 0.05f, 0.5f,
                                0.5f, 0.6f, 1.0f, invalidHandle),
        "hinge whose limits do not contain zero is rejected");

    // Bolt: dynamic Jolt body on a real prismatic constraint.
    unsigned int bolt = 0;
    failures += Expect(
        world.CreateBoltBody(0.0f, -0.4f, 0.6f, 0.25f, 0.25f, 0.8f, bolt),
        "bolt body and slider constraint are created");
    failures += Expect(bolt != 0 && world.IsValidBody(bolt), "bolt handle is valid");
    failures += Expect(world.GetBodyMotionType(bolt) == 2, "bolt is a dynamic body");

    StepIdle(world, 0.25f);
    float bx = 0.0f;
    float by = 0.0f;
    float bz = 0.0f;
    failures += Expect(world.GetBodyPosition(bolt, bx, by, bz), "bolt pose can be read");
    failures += Expect(Near(bx, 0.0f, 0.002f), "slider holds the bolt at rest on X");
    failures += Expect(Near(by, 1.0f, 0.002f) && Near(bz, 0.0f, 0.002f),
        "slider removes Y/Z translation");
    failures += Expect(Near(world.GetBodyAngleZ(bolt), 0.0f, 0.002f),
        "slider removes bolt rotation");

    StepSeconds(world, 1.5f, bolt, 0.5f, 0, 0.0f);
    failures += Expect(Near(world.GetBodyPositionX(bolt), 0.5f, 0.01f),
        "bolt servo reaches its target along the slider");
    (void)world.GetBodyPosition(bolt, bx, by, bz);
    failures += Expect(Near(by, 1.0f, 0.002f) && Near(bz, 0.0f, 0.002f),
        "bolt stays on the slider while driven");
    failures += Expect(Near(world.GetBodyAngleZ(bolt), 0.0f, 0.002f),
        "bolt cannot rotate while driven");

    StepSeconds(world, 1.5f, bolt, 99.0f, 0, 0.0f);
    failures += Expect(world.GetBodyPositionX(bolt) <= 0.6005f
                           && world.GetBodyPositionX(bolt) >= 0.59f,
        "slider upper limit stops the bolt even with an out-of-range target");
    StepSeconds(world, 1.5f, bolt, -99.0f, 0, 0.0f);
    failures += Expect(world.GetBodyPositionX(bolt) >= -0.4005f
                           && world.GetBodyPositionX(bolt) <= -0.39f,
        "slider lower limit stops the bolt even with an out-of-range target");

    // Shrinking the limits while the bolt sits beyond the new maximum: the
    // constraint itself has to bring it back.
    failures += Expect(world.SetBoltLimits(bolt, -0.3f, 0.15f),
        "slider limits can be narrowed while keeping their zero inside");
    world.StopBody(bolt);
    StepIdle(world, 1.0f);
    failures += Expect(world.GetBodyPositionX(bolt) >= -0.305f
                           && world.GetBodyPositionX(bolt) <= -0.295f,
        "narrowed slider limit pushes the bolt back into its travel");

    // Range no longer contains the old zero: slider is rebuilt at a clamped
    // position, after which the normal servo continues to work.
    failures += Expect(world.SetBoltLimits(bolt, 0.25f, 0.45f),
        "slider can be rebuilt around a new anchor");
    (void)world.GetBodyPosition(bolt, bx, by, bz);
    failures += Expect(Near(bx, 0.25f, 0.003f), "rebuilt slider clamps the bolt to the new range");
    StepSeconds(world, 0.75f, bolt, 0.4f, 0, 0.0f);
    failures += Expect(Near(world.GetBodyPositionX(bolt), 0.4f, 0.01f),
        "bolt servo works after the slider anchor moves");
    world.StopBody(bolt);
    world.Step(kFixedDelta);
    failures += Expect(Near(world.GetBodyVelocityX(bolt), 0.0f, 0.005f),
        "stopping the bolt zeroes its speed");

    // Hammer: dynamic lever body on a real revolute constraint around Z.
    constexpr float kPivotX = -1.35f;
    constexpr float kPivotY = 1.0f;
    constexpr float kLength = 0.5f;
    constexpr float kInitialAngle = -0.35f;
    unsigned int hammer = 0;
    failures += Expect(
        world.CreateHammerBody(kPivotX, kPivotY, kLength, 0.05f, 0.08f, 0.5f,
                               kInitialAngle, -0.55f, 2.3f, hammer),
        "hammer body and hinge constraint are created");
    failures += Expect(hammer != 0 && world.IsValidBody(hammer), "hammer handle is valid");
    failures += Expect(Near(world.GetBodyAngleZ(hammer), kInitialAngle, 0.003f),
        "hammer starts at its reference angle");
    float hx = 0.0f;
    float hy = 0.0f;
    float hz = 0.0f;
    (void)world.GetBodyPosition(hammer, hx, hy, hz);
    failures += Expect(
        Near(hx, kPivotX + 0.25f * std::cos(kInitialAngle), 0.004f)
            && Near(hy, kPivotY + 0.25f * std::sin(kInitialAngle), 0.004f)
            && Near(hz, 0.0f, 0.004f),
        "hammer center starts at the lever midpoint");

    StepIdle(world, 0.25f);
    failures += Expect(Near(world.GetBodyAngleZ(hammer), kInitialAngle, 0.004f),
        "unpowered hammer stays on the hinge without gravity");

    StepSeconds(world, 0.9f, 0, 0.0f, hammer, 2.0f);
    const float raised = world.GetBodyAngleZ(hammer);
    failures += Expect(raised > 1.9f && raised <= 2.005f,
        "hinge servo raises the hammer to its target angle");
    (void)world.GetBodyPosition(hammer, hx, hy, hz);
    failures += Expect(
        Near(hx, kPivotX + 0.25f * std::cos(raised), 0.008f)
            && Near(hy, kPivotY + 0.25f * std::sin(raised), 0.008f)
            && Near(hz, 0.0f, 0.004f),
        "hinge keeps the hammer attached to its pivot while rotating");

    StepSeconds(world, 0.9f, 0, 0.0f, hammer, 99.0f);
    failures += Expect(world.GetBodyAngleZ(hammer) <= 2.305f
                           && world.GetBodyAngleZ(hammer) >= 2.25f,
        "hinge upper limit stops the hammer");
    StepSeconds(world, 1.1f, 0, 0.0f, hammer, -99.0f);
    failures += Expect(world.GetBodyAngleZ(hammer) >= -0.555f
                           && world.GetBodyAngleZ(hammer) <= -0.5f,
        "hinge lower limit stops the hammer");

    failures += Expect(world.SetHammerLimits(hammer, -1.0f, 2.45f),
        "hinge limits update at runtime");
    StepSeconds(world, 0.9f, 0, 0.0f, hammer, 2.35f);
    failures += Expect(Near(world.GetBodyAngleZ(hammer), 2.35f, 0.015f),
        "hinge servo reaches a target inside its updated limits");
    world.StopBody(hammer);
    world.Step(kFixedDelta);
    const float heldAfterStop = world.GetBodyAngleZ(hammer);
    StepIdle(world, 0.25f);
    failures += Expect(Near(world.GetBodyAngleZ(hammer), heldAfterStop, 0.01f),
        "stopping the hinge holds the hammer at its current angle");

    // Invalid operations are rejected cleanly.
    failures += Expect(!world.SetBodyServoTarget(hammer, 0.0f, 4.0f),
        "slider servo rejects a hinge body");
    failures += Expect(!world.SetHammerServoTarget(bolt, 0.0f, 4.0f),
        "hinge servo rejects a slider body");
    failures += Expect(!world.SetBodyServoTarget(0xFFFFFFFFu, 0.0f, 4.0f),
        "slider servo rejects an invalid handle");

    // Releasing bodies also releases their constraints.
    world.ReleaseBody(hammer);
    world.ReleaseBody(bolt);
    failures += Expect(!world.IsValidBody(hammer) && !world.IsValidBody(bolt),
        "released mechanism bodies are invalid");
    failures += Expect(!world.GetBodyPosition(hammer, hx, hy, hz),
        "pose query rejects a released body");
    StepIdle(world, 0.1f);

    world.Shutdown();
    failures += Expect(!world.IsInitialized(), "physics world shuts down");

    // Torque is the low-level input used by the offline hammer baker. Verify
    // that a Z torque accelerates the hinge body and that stopping clears it.
    PhysicsWorld torqueWorld{};
    failures += Expect(torqueWorld.Initialize(settings), "torque test world initializes");
    unsigned int torqueHammer = 0;
    failures += Expect(
        torqueWorld.CreateHammerBody(0.0f, 1.0f, 0.5f, 0.05f, 0.08f, 0.5f,
                                     0.5f, -0.5f, 1.5f, torqueHammer),
        "torque test hammer is created");
    StepIdle(torqueWorld, 0.05f);
    const float startAngle = torqueWorld.GetBodyAngleZ(torqueHammer);
    const int torqueSteps = static_cast<int>(0.1f / kFixedDelta);
    for (int i = 0; i < torqueSteps; ++i)
    {
        torqueWorld.AddBodyTorqueZ(torqueHammer, 0.6f);
        torqueWorld.Step(kFixedDelta);
    }
    failures += Expect(torqueWorld.GetBodyAngularVelocityZ(torqueHammer) > 0.1f,
        "positive Z torque produces positive angular velocity");
    failures += Expect(torqueWorld.GetBodyAngleZ(torqueHammer) > startAngle + 0.02f,
        "Z torque advances the hinge angle");
    failures += Expect(!torqueWorld.AddBodyTorqueZ(0xFFFFFFFFu, 1.0f),
        "torque rejects an invalid handle");
    torqueWorld.StopBody(torqueHammer);
    torqueWorld.Step(kFixedDelta);
    failures += Expect(Near(torqueWorld.GetBodyAngularVelocityZ(torqueHammer), 0.0f, 0.01f),
        "stopping clears angular velocity after torque driven motion");
    torqueWorld.Shutdown();

    // Generic slider helper used by the bolt-group baker: add an impulse, a
    // force, and verify the mode-handoff teleport clamp.
    PhysicsWorld sliderWorld{};
    failures += Expect(sliderWorld.Initialize(settings), "generic slider test world initializes");
    unsigned int sliderBody = 0;
    failures += Expect(
        sliderWorld.CreateSliderBody(0.0f, -0.5f, 0.5f, 0.1f, 0.1f, 0.1f, 0.2f, sliderBody),
        "generic slider body is created");
    failures += Expect(sliderWorld.AddBodyImpulseX(sliderBody, 0.1f),
        "X impulse is accepted by the slider body");
    sliderWorld.Step(kFixedDelta);
    failures += Expect(sliderWorld.GetBodyVelocityX(sliderBody) > 0.2f,
        "positive X impulse accelerates the slider body");
    failures += Expect(sliderWorld.AddBodyForceX(sliderBody, -2.0f),
        "X force is accepted by the slider body");
    for (int i = 0; i < 48; ++i)
    {
        sliderWorld.AddBodyForceX(sliderBody, -2.0f);
        sliderWorld.Step(kFixedDelta);
    }
    failures += Expect(sliderWorld.GetBodyVelocityX(sliderBody) < 0.1f,
        "negative X force decelerates the slider body");
    failures += Expect(sliderWorld.SetBodyPositionX(sliderBody, 9.0f)
                           && Near(sliderWorld.GetBodyPositionX(sliderBody), 0.5f, 0.001f),
        "slider teleport clamps to the upper travel limit");
    failures += Expect(sliderWorld.SetBodyPositionX(sliderBody, 0.2f)
                           && Near(sliderWorld.GetBodyPositionX(sliderBody), 0.2f, 0.001f)
                           && Near(sliderWorld.GetBodyVelocityX(sliderBody), 0.0f, 0.001f),
        "slider teleport moves the body and clears its velocity");
    sliderWorld.Shutdown();

    return failures == 0 ? 0 : 1;
}
