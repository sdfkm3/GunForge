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
        return "Empty";
    case FiringCycleState::Feeding:
        return "Feeding";
    case FiringCycleState::Chambering:
        return "Chambering";
    case FiringCycleState::Locked:
        return "Locked";
    case FiringCycleState::Cocked:
        return "Cocked";
    case FiringCycleState::Firing:
        return "Firing";
    case FiringCycleState::Unlocking:
        return "Unlocking";
    case FiringCycleState::Extracting:
        return "Extracting";
    case FiringCycleState::Ejecting:
        return "Ejecting";
    }

    return "Unknown";
}

void FiringCycle::Reset()
{
    state_ = FiringCycleState::Empty;
    timeInState_ = 0.0f;
    completedCycles_ = 0;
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
            result.firedThisStep = true;
            EnterState(FiringCycleState::Firing);
        }
        break;

    case FiringCycleState::Firing:
        if (timeInState_ >= kFiringEventDuration)
        {
            EnterState(FiringCycleState::Unlocking);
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
            ++completedCycles_;
            result.cycleCompletedThisStep = true;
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
