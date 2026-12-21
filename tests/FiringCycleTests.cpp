#include <iostream>

#include "mechanism/FiringCycle.hpp"

namespace
{

using gunforge::FiringCycle;
using gunforge::FiringCycleState;
using gunforge::MechanismStepInput;
using gunforge::MechanismStepResult;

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

void StepForSeconds(FiringCycle& cycle, const MechanismStepInput& input, const float seconds)
{
    const int stepCount = static_cast<int>(seconds / kFixedDelta);
    for (int step = 0; step < stepCount; ++step)
    {
        cycle.Update(input, kFixedDelta);
    }
}

MechanismStepResult Step(FiringCycle& cycle, const MechanismStepInput& input)
{
    return cycle.Update(input, kFixedDelta);
}

void LoadAndLock(FiringCycle& cycle, MechanismStepInput& input)
{
    input.roundChambered = true;
    Step(cycle, input);
    input.boltForward = true;
    input.boltLocked = true;
    Step(cycle, input);
}

} // namespace

int main()
{
    int failures = 0;

    // A complete live cycle: feed, chamber, lock, cock, fire, unlock,
    // extract, eject. Completion is reported once.
    {
        FiringCycle cycle{};
        cycle.Reset();
        MechanismStepInput input{};
        failures += Expect(cycle.GetState() == FiringCycleState::Empty,
            "cycle starts empty");

        input.roundAligned = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Feeding,
            "aligned round enters feeding state");

        input.roundAligned = false;
        input.roundChambered = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Chambering,
            "round enters chambering state");

        input.boltForward = true;
        input.boltLocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Locked,
            "closed bolt locks the action");

        input.hammerCocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Cocked,
            "cocked hammer reaches ready state");

        input.triggerPressed = true;
        const auto fireResult = Step(cycle, input);
        failures += Expect(fireResult.firedThisStep,
            "trigger press emits a hammer-fall event");
        failures += Expect(fireResult.liveRoundFiredThisStep,
            "live chamber marks the hammer fall as a live shot");
        failures += Expect(cycle.GetState() == FiringCycleState::Firing,
            "firing event enters firing state");

        StepForSeconds(cycle, input, 0.04f);
        failures += Expect(cycle.GetState() == FiringCycleState::Firing,
            "firing event remains active before its duration elapses");
        StepForSeconds(cycle, input, 0.02f);
        failures += Expect(cycle.GetState() == FiringCycleState::Unlocking,
            "held trigger does not fire a second shot while firing");
        failures += Expect(cycle.GetCompletedCycleCount() == 0,
            "cycle is not counted before the case leaves the action");

        input.hammerCocked = false;
        input.triggerPressed = false;
        input.roundChambered = false; // the bullet left; the spent case remains
        input.boltForward = false;
        input.boltLocked = false;
        input.boltUnlocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Extracting,
            "unlocked bolt starts extraction for a fired case");

        input.caseExtracted = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Ejecting,
            "extracted case advances to ejection");

        input.caseExtracted = false;
        input.caseEjected = true;
        const auto completeResult = Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Empty,
            "ejected case returns the cycle to empty");
        failures += Expect(completeResult.caseEjectedThisStep,
            "ejection emits a case-left event");
        failures += Expect(completeResult.cycleCompletedThisStep,
            "cycle completion is emitted");
        failures += Expect(cycle.GetCompletedCycleCount() == 1,
            "completed cycle count increments to one");

        input.caseEjected = false;
        const auto idleResult = Step(cycle, input);
        failures += Expect(!idleResult.cycleCompletedThisStep,
            "cycle completion is not emitted twice");
        failures += Expect(cycle.GetCompletedCycleCount() == 1,
            "completed cycle count stays at one");
    }

    // Dry fire: the hammer falls, nothing is extracted, no cycle is counted.
    // Held trigger / stale hammer inputs must not cause follow-up shots.
    {
        FiringCycle cycle{};
        MechanismStepInput input{};
        input.boltForward = true;
        input.boltLocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Locked,
            "closed empty action locks for dry fire");

        input.hammerCocked = true;
        Step(cycle, input);
        input.triggerPressed = true;
        const auto dryFire = Step(cycle, input);
        failures += Expect(dryFire.firedThisStep,
            "dry trigger press still drops the hammer");
        failures += Expect(!dryFire.liveRoundFiredThisStep,
            "dry trigger press is not reported as a live shot");

        // Deliberately keep the trigger and hammer flags held: the result
        // must remain stable because the action carries a trigger latch and
        // requires the hammer to reset before it can be judged cocked again.
        StepForSeconds(cycle, input, 0.08f);
        failures += Expect(cycle.GetState() == FiringCycleState::Locked,
            "dry fire returns to locked and stale inputs cannot re-cock");
        failures += Expect(cycle.GetCompletedCycleCount() == 0,
            "dry fire does not complete a firing cycle");

        input.hammerCocked = false;
        Step(cycle, input);
        input.hammerCocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Locked,
            "a held trigger still blocks re-cocking after hammer reset");

        input.triggerPressed = false;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Cocked,
            "releasing the trigger permits the next cocked state");
        input.triggerPressed = true;
        const auto secondDryFire = Step(cycle, input);
        failures += Expect(secondDryFire.firedThisStep,
            "released trigger can drop the hammer again");
        StepForSeconds(cycle, input, 0.08f);

        // Open the empty action again. With no case present it must skip
        // extraction and ejection entirely.
        input.hammerCocked = false;
        input.triggerPressed = false;
        input.boltForward = false;
        input.boltLocked = false;
        input.boltUnlocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Unlocking,
            "opening a dry-fired action starts unlocking");
        const auto emptyOpen = Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Empty,
            "an empty action opens directly without a fake case");
        failures += Expect(!emptyOpen.caseEjectedThisStep,
            "empty opening does not emit a case-left event");
        failures += Expect(cycle.GetCompletedCycleCount() == 0,
            "empty opening does not count a cycle");
    }

    // Unfired extraction: opening the bolt ejects the live round but never
    // increments the fired-cycle count.
    {
        FiringCycle cycle{};
        cycle.Reset();
        MechanismStepInput input{};
        LoadAndLock(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Locked,
            "live round can be locked without cocking");

        input.boltForward = false;
        input.boltLocked = false;
        input.boltUnlocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Unlocking,
            "opening a locked action skips straight to unlocking");
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Extracting,
            "a chambered live round enters extraction when the bolt opens");

        input.caseExtracted = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Ejecting,
            "unfired round advances to ejection");

        input.caseExtracted = false;
        input.caseEjected = true;
        const auto unfiredEject = Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Empty,
            "unfired round ejects back to empty");
        failures += Expect(unfiredEject.caseEjectedThisStep,
            "unfired ejection reports the case-left event");
        failures += Expect(!unfiredEject.cycleCompletedThisStep,
            "unfired round does not complete a firing cycle");
        failures += Expect(!unfiredEject.liveRoundFiredThisStep,
            "unfired ejection is not a live shot");
        failures += Expect(cycle.GetCompletedCycleCount() == 0,
            "unfired round does not increment the cycle count");
    }

    // A round loaded into an already locked and cocked empty action fires
    // normally, which is also what the R debug key relies on.
    {
        FiringCycle cycle{};
        MechanismStepInput input{};
        input.boltForward = true;
        input.boltLocked = true;
        input.hammerCocked = true;
        Step(cycle, input);
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Cocked,
            "locked empty action can be cocked");

        input.roundChambered = true;
        Step(cycle, input);
        input.triggerPressed = true;
        const auto lateLoaded = Step(cycle, input);
        failures += Expect(lateLoaded.liveRoundFiredThisStep,
            "round loaded into a cocked action fires as a live shot");
    }

    // A cocked hammer must not block opening the bolt. With a live round
    // this is the "cocked, then safely unload" path.
    {
        FiringCycle cycle{};
        MechanismStepInput input{};
        LoadAndLock(cycle, input);
        input.hammerCocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Cocked,
            "loaded action reaches cocked state");

        input.boltForward = false;
        input.boltLocked = false;
        input.boltUnlocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Unlocking,
            "opening the bolt from cocked starts unlocking");
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Extracting,
            "cocked action with a live round extracts it");
        input.caseExtracted = true;
        Step(cycle, input);
        input.caseExtracted = false;
        input.caseEjected = true;
        const auto eject = Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Empty
                               && eject.caseEjectedThisStep
                               && !eject.cycleCompletedThisStep,
            "unloading a cocked live action keeps the cycle count unchanged");

        input.caseEjected = false;
        input.roundChambered = false; // Application clears ammo on caseEjected
        input.hammerCocked = true;
        input.boltForward = true;
        input.boltLocked = true;
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Locked,
            "closing an emptied action locks it");
        Step(cycle, input);
        failures += Expect(cycle.GetState() == FiringCycleState::Cocked,
            "still-cocked hammer returns the closed action to ready");
    }

    return failures == 0 ? 0 : 1;
}
