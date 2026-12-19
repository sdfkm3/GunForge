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
}

MechanismStepResult FiringCycle::Update(const MechanismStepInput& input, const float deltaSeconds)
{
    timeInState_ += deltaSeconds;

    MechanismStepResult result{};
    result.state = state_;
    result.timeInState = timeInState_;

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
        else if (input.hammerCocked)
        {
            EnterState(FiringCycleState::Cocked);
        }
        break;

    case FiringCycleState::Cocked:
        if (!input.hammerCocked)
        {
            EnterState(FiringCycleState::Locked);
        }
        else if (input.triggerPressed)
        {
            // The hammer always falls; only a chambered round goes off
            result.firedThisStep = true;
            roundFired_ = input.roundChambered;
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
            EnterState(FiringCycleState::Extracting);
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
