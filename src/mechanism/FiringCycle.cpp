#include "mechanism/FiringCycle.hpp"

namespace gunforge
{

namespace
{
constexpr float kFiringEventDuration = 0.05f;
}

const char* ToString(const FiringCycleState state)
{
    switch (state)
    {
    case FiringCycleState::Empty:
        return "空仓";
    case FiringCycleState::Feeding:
        return "进弹";
    case FiringCycleState::Chambering:
        return "推弹入膛";
    case FiringCycleState::Locked:
        return "已闭锁";
    case FiringCycleState::Cocked:
        return "已待击";
    case FiringCycleState::Firing:
        return "击发中";
    case FiringCycleState::Unlocking:
        return "开锁";
    case FiringCycleState::Extracting:
        return "抽壳";
    case FiringCycleState::Ejecting:
        return "抛壳";
    }

    return "未知";
}

void FiringCycle::Reset()
{
    state_ = FiringCycleState::Empty;
    timeInState_ = 0.0f;
    completedCycles_ = 0;
    roundFired_ = false;
    triggerLatched_ = false;
    hammerNeedsReset_ = false;
}

MechanismStepResult FiringCycle::Update(const MechanismStepInput& input, const float deltaSeconds)
{
    timeInState_ += deltaSeconds > 0.0f ? deltaSeconds : 0.0f;

    MechanismStepResult result{};
    result.state = state_;
    result.timeInState = timeInState_;

    // These two latches describe physical state that has returned to rest,
    // not just an event: release the trigger and re-arm the hammer reset.
    if (!input.triggerPressed)
    {
        triggerLatched_ = false;
    }
    if (!input.hammerCocked)
    {
        hammerNeedsReset_ = false;
    }

    switch (state_)
    {
    case FiringCycleState::Empty:
        if (input.roundAligned)
        {
            EnterState(FiringCycleState::Feeding);
        }
        else if (input.roundChambered)
        {
            EnterState(FiringCycleState::Chambering);
        }
        else if (input.boltForward && input.boltLocked)
        {
            // Closed and locked on an empty chamber: ready to dry-fire
            EnterState(FiringCycleState::Locked);
        }
        break;

    case FiringCycleState::Feeding:
        if (input.roundChambered)
        {
            EnterState(FiringCycleState::Chambering);
        }
        break;

    case FiringCycleState::Chambering:
        if (!input.roundChambered)
        {
            EnterState(FiringCycleState::Empty);
        }
        else if (input.boltForward && input.boltLocked)
        {
            EnterState(FiringCycleState::Locked);
        }
        break;

    case FiringCycleState::Locked:
        if (!input.boltLocked)
        {
            EnterState(FiringCycleState::Unlocking);
        }
        else if (input.hammerCocked && !triggerLatched_ && !hammerNeedsReset_)
        {
            // A hammer that is still being held at the cocked notch after a
            // fall is ignored until it has been seen down (reset).
            EnterState(FiringCycleState::Cocked);
        }
        break;

    case FiringCycleState::Cocked:
        if (!input.boltLocked)
        {
            // A cocked hammer does not prevent the bolt from being opened.
            EnterState(FiringCycleState::Unlocking);
        }
        else if (!input.hammerCocked)
        {
            EnterState(FiringCycleState::Locked);
        }
        else if (input.triggerPressed && !triggerLatched_)
        {
            // The hammer always falls; only a chambered round goes off
            result.firedThisStep = true;
            result.liveRoundFiredThisStep = input.roundChambered;
            roundFired_ = result.liveRoundFiredThisStep;
            triggerLatched_ = true;
            hammerNeedsReset_ = true;
            EnterState(FiringCycleState::Firing);
        }
        break;

    case FiringCycleState::Firing:
        if (timeInState_ >= kFiringEventDuration)
        {
            if (roundFired_)
            {
                EnterState(FiringCycleState::Unlocking);
            }
            else
            {
                // Dry fire: nothing to extract, just back to a spent hammer
                EnterState(FiringCycleState::Locked);
            }
        }
        break;

    case FiringCycleState::Unlocking:
        if (input.boltUnlocked)
        {
            if (roundFired_ || input.roundChambered)
            {
                EnterState(FiringCycleState::Extracting);
            }
            else
            {
                // An empty action opens without going through extract/eject.
                EnterState(FiringCycleState::Empty);
            }
        }
        break;

    case FiringCycleState::Extracting:
        if (input.caseExtracted)
        {
            EnterState(FiringCycleState::Ejecting);
        }
        break;

    case FiringCycleState::Ejecting:
        if (input.caseEjected)
        {
            EnterState(FiringCycleState::Empty);
            result.caseEjectedThisStep = true;
            // Only a round that actually went off completes a firing cycle;
            // an unfired round pulled out by opening the bolt does not count
            if (roundFired_)
            {
                ++completedCycles_;
                result.cycleCompletedThisStep = true;
            }
            roundFired_ = false;
        }
        break;
    }

    result.state = state_;
    result.timeInState = timeInState_;
    return result;
}

FiringCycleState FiringCycle::GetState() const
{
    return state_;
}

float FiringCycle::GetTimeInState() const
{
    return timeInState_;
}

unsigned int FiringCycle::GetCompletedCycleCount() const
{
    return completedCycles_;
}

void FiringCycle::EnterState(const FiringCycleState state)
{
    state_ = state;
    timeInState_ = 0.0f;
}

} // namespace gunforge
