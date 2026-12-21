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
    // True whenever the hammer drops, including a dry fire.
    bool firedThisStep = false;
    // True only when the hammer dropped on a chambered live round.
    bool liveRoundFiredThisStep = false;
    // True once a case (spent or unfired) has left the action.
    bool caseEjectedThisStep = false;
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
    // A held trigger must be released before it can drop the hammer again.
    bool triggerLatched_ = false;
    // After a hammer fall the hammer has to be observed down/recocked before
    // another Cocked transition is allowed. This models a disconnector and
    // keeps stale inputs from producing a second shot on the same release.
    bool hammerNeedsReset_ = false;
};

} // namespace gunforge
