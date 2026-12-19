#pragma once

namespace gunforge
{

enum class FiringCycleState
{
    Empty,
    Feeding,
    Chambering,
    Locked,
    Cocked,
    Firing,
    Unlocking,
    Extracting,
    Ejecting
};

const char* ToString(FiringCycleState state);

struct MechanismStepInput
{
    bool roundAligned = false;
    bool roundChambered = false;
    bool boltForward = false;
    bool boltLocked = false;
    bool hammerCocked = false;
    bool triggerPressed = false;
    bool boltUnlocked = false;
    bool caseExtracted = false;
    bool caseEjected = false;
};

struct MechanismStepResult
{
    FiringCycleState state = FiringCycleState::Empty;
    bool firedThisStep = false;
    bool cycleCompletedThisStep = false;
    float timeInState = 0.0f;
};

class FiringCycle
{
public:
    void Reset();

    MechanismStepResult Update(const MechanismStepInput& input, float deltaSeconds);

    [[nodiscard]] FiringCycleState GetState() const;
    [[nodiscard]] float GetTimeInState() const;
    [[nodiscard]] unsigned int GetCompletedCycleCount() const;

private:
    void EnterState(FiringCycleState state);

    FiringCycleState state_ = FiringCycleState::Empty;
    float timeInState_ = 0.0f;
    unsigned int completedCycles_ = 0;
    bool roundFired_ = false; // the chambered round actually went off
};

} // namespace gunforge
