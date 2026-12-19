#include <iostream>

#include "mechanism/FiringCycle.hpp"

namespace
{

using gunforge::FiringCycle;
using gunforge::FiringCycleState;
using gunforge::MechanismStepInput;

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

void StepForSeconds(FiringCycle& cycle, const MechanismStepInput& input, const float seconds)
{
    constexpr float kFixedDelta = 1.0f / 240.0f;
    const int stepCount = static_cast<int>(seconds / kFixedDelta);

    for (int step = 0; step < stepCount; ++step)
    {
        cycle.Update(input, kFixedDelta);
    }
}

} // namespace

int main()
{
    int failures = 0;

    FiringCycle cycle{};
    cycle.Reset();

    MechanismStepInput input{};

    failures += Expect(cycle.GetState() == FiringCycleState::Empty, "cycle starts empty");

    input.roundAligned = true;
    cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(cycle.GetState() == FiringCycleState::Feeding, "aligned round enters feeding state");

    input.roundAligned = false;
    input.roundChambered = true;
    cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(cycle.GetState() == FiringCycleState::Chambering, "round enters chambering state");

    input.boltForward = true;
    input.boltLocked = true;
    cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(cycle.GetState() == FiringCycleState::Locked, "closed bolt locks the action");

    input.hammerCocked = true;
    cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(cycle.GetState() == FiringCycleState::Cocked, "cocked hammer reaches ready state");

    input.triggerPressed = true;
    const auto fireResult = cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(fireResult.firedThisStep, "trigger press emits a firing event");
    failures += Expect(cycle.GetState() == FiringCycleState::Firing, "firing event enters firing state");

    StepForSeconds(cycle, input, 0.06f);
    failures += Expect(cycle.GetState() == FiringCycleState::Unlocking, "firing state advances to unlocking");

    input.boltUnlocked = true;
    cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(cycle.GetState() == FiringCycleState::Extracting, "unlocked bolt starts extraction");

    input.caseExtracted = true;
    cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(cycle.GetState() == FiringCycleState::Ejecting, "extracted case advances to ejection");

    input.caseEjected = true;
    const auto completeResult = cycle.Update(input, 1.0f / 240.0f);
    failures += Expect(cycle.GetState() == FiringCycleState::Empty, "ejected case returns the cycle to empty");
    failures += Expect(completeResult.cycleCompletedThisStep, "cycle completion is emitted once");
    failures += Expect(cycle.GetCompletedCycleCount() == 1, "completed cycle count increments to one");

    return failures == 0 ? 0 : 1;
}
