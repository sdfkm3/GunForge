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

    // Dry fire: closed empty action, cocked hammer, trigger falls on nothing
    FiringCycle dry{};
    dry.Reset();
    MechanismStepInput dryInput{};
    dryInput.boltForward = true;
    dryInput.boltLocked = true;
    dry.Update(dryInput, 1.0f / 240.0f);
    failures += Expect(dry.GetState() == FiringCycleState::Locked,
        "closed empty action locks for dry fire");

    dryInput.hammerCocked = true;
    dry.Update(dryInput, 1.0f / 240.0f);
    dryInput.triggerPressed = true;
    const auto dryFire = dry.Update(dryInput, 1.0f / 240.0f);
    failures += Expect(dryFire.firedThisStep, "dry trigger press still drops the hammer");

    StepForSeconds(dry, dryInput, 0.06f);
    failures += Expect(dry.GetState() == FiringCycleState::Locked,
        "dry fire returns to locked with a spent hammer");
    failures += Expect(dry.GetCompletedCycleCount() == 0,
        "dry fire does not complete a firing cycle");

    // Unfired extraction: locking then opening the bolt skips firing
    FiringCycle unfired{};
    unfired.Reset();
    MechanismStepInput unfiredInput{};
    unfiredInput.roundChambered = true;
    unfired.Update(unfiredInput, 1.0f / 240.0f);
    unfiredInput.boltForward = true;
    unfiredInput.boltLocked = true;
    unfired.Update(unfiredInput, 1.0f / 240.0f);
    unfiredInput.boltForward = false;
    unfiredInput.boltLocked = false;
    unfiredInput.boltUnlocked = true;
    unfired.Update(unfiredInput, 1.0f / 240.0f);
    failures += Expect(unfired.GetState() == FiringCycleState::Unlocking,
        "opening a locked action skips straight to unlocking");

    unfiredInput.caseExtracted = true;
    unfired.Update(unfiredInput, 1.0f / 240.0f);
    unfiredInput.caseExtracted = false;
    unfiredInput.caseEjected = true;
    const auto unfiredEject = unfired.Update(unfiredInput, 1.0f / 240.0f);
    failures += Expect(unfired.GetState() == FiringCycleState::Empty,
        "unfired round ejects back to empty");
    failures += Expect(!unfiredEject.cycleCompletedThisStep,
        "unfired round does not complete a firing cycle");
    failures += Expect(unfired.GetCompletedCycleCount() == 0,
        "unfired round does not increment the cycle count");

    return failures == 0 ? 0 : 1;
}
