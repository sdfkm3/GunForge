#pragma once

#include <string>
#include <vector>

#include "modules/HammerModule.hpp"
#include "modules/TriggerModule.hpp"
#include "physics/PhysicsWorld.hpp"

namespace gunforge
{

// First "live physics" experiment for replacing baked playback.
//
// Unlike the behavior-package runtimes, this object owns a real PhysicsWorld,
// dynamic Jolt bodies for the trigger, hammer and firing pin, and integrates
// spring/damper torques and forces every fixed step. There are no baked frame
// tracks in this class. Threshold mode (useContactConstraints=false) couples
// the hammer to the pin through a proxy contact angle and a prescribed
// impulse. Contact mode (useContactConstraints=true, MakeContactFireMechanismDesign())
// uses a real Jolt ContactA/ContactB collision between the hammer lever and a
// dynamic pin body. In contact mode HammerStruck and PrimerStruck both come
// from Jolt OnContactAdded events (hammer/pin and pin/static primer stop).
// The contact preset also adds an independent sear pawl on ContactC; default
// stable mode drives it from the trigger stroke by a servo, while the optional
// useSearLinkConstraint mode solves a real trigger->sear DistanceConstraint
// four-bar. In both modes TriggerBreak comes from the real hammer/sear
// OnContactRemoved event.
struct RealtimeMechanismDesign
{
    TriggerDesign trigger{};
    HammerDesign hammer{};

    float triggerFingerTorque = 3.0f;   // N*m, constant finger drive while pulling
    float triggerReturnStiffness = 2.0f; // N*m/rad return spring
    float triggerReturnDamping = 0.08f;  // N*m*s/rad

    // Threshold-mode only: N*s given to the pin when the hammer reaches the
    // proxy contact angle. Ignored in real-contact mode.
    float hammerImpulse = 0.25f;
    float pinMass = 0.05f;
    float pinHalfX = 0.14f;
    float pinHalfY = 0.035f;
    float pinHalfZ = 0.035f;
    float pinTravel = 0.08f;
    float pinSpringStiffness = 30.0f;
    float pinSpringDamping = 1.6f;

    // Contact-mode pin seat. The pin centre is placed at the hammer tip at
    // pinContactHammerAngle plus this offset, with the pin box rotated by
    // pinContactRotation. Defaults reproduce the old near-horizontal seat;
    // the vertical-strike preset changes the angle/offset/rotation together.
    float pinContactHammerAngle = -0.35f;
    float pinContactOffsetX = 0.1343f;
    float pinContactOffsetY = -0.0490f;
    float pinContactRotation = -0.35f;

    // false: contact-angle threshold + prescribed impulse (0.1.0 experiment)
    // true : real Jolt ContactA/ContactB collision between hammer and pin;
    //        the pin is positioned/oriented from the hammer interface probe.
    bool useContactConstraints = false;
    // Requires useContactConstraints. Replaces the TriggerBreak angle check
    // with a real ContactC sear arm on the trigger that physically holds the
    // ContactA hammer at Cocked. OnContactRemoved(hammer, trigger) is the
    // release event.
    bool useSearContactConstraints = false;

    // Independent sear pawl hinged below the hammer; its angle is slaved to
    // the trigger stroke via the motor below. The hammer is held/released by
    // the real ContactC sear <-> ContactA hammer contact.
    float searPivotX = -1.85f;
    float searPivotY = 0.70f;
    float searMass = 1.00f;
    float searLength = 0.70f;
    float searHalfHeight = 0.035f;
    float searHalfDepth = 0.06f;
    float searRestAngle = 0.868f;
    float searPulledAngle = -0.20f;
    float searServoSpeed = 80.0f;
    // Link mode: a rigid DistanceConstraint joins a signed-radius anchor pin
    // on the trigger lever to one on the sear body (positive = along the body,
    // negative = opposite crank tail). During Pulling/Held both servo motors
    // are off: fingertip torque drives the trigger and the link drives the
    // sear. The sear servo only holds idle/recovers early aborts.
    bool useSearLinkConstraint = false;
    float triggerSearLinkRadius = 0.30f;
    float searLinkRadius = -0.194f;

    int sampleRate = 480;
};

// Preset for the real-contact experiment. With restitution-free box contact
// between the full lever collider and the light firing pin, the default
// 4 N*m/rad mainspring leaves the pin short of its 0.08-unit stop. The contact
// preset retunes the short-stroke hammer mainspring, fingertip torque and
// trigger/sear four-bar anchors; threshold mode keeps the original design.
[[nodiscard]] RealtimeMechanismDesign MakeContactFireMechanismDesign();

enum class RealtimeHammerState
{
    Rest,
    Cocking,
    Cocked,
    Falling,
    Struck,
};

const char* ToString(RealtimeHammerState state);

enum class RealtimeTriggerState
{
    Idle,
    Pulling,
    Held,
    Returning,
};

const char* ToString(RealtimeTriggerState state);

enum class RealtimePinState
{
    Rest,
    Driving,
    Returning,
};

const char* ToString(RealtimePinState state);

enum class RealtimeMechanismEventType
{
    TriggerBreak,
    TriggerPulled,
    TriggerReset,
    HammerCocked,
    HammerStruck,
    PrimerStruck,
    PinReturned,
};

const char* ToString(RealtimeMechanismEventType type);

struct RealtimeMechanismEvent
{
    double timeSeconds = 0.0;
    RealtimeMechanismEventType type = RealtimeMechanismEventType::HammerCocked;
    // Angular velocity for trigger/hammer events, linear velocity for pin events.
    float value = 0.0f;
};

class RealtimeFireMechanism
{
public:
    explicit RealtimeFireMechanism(const RealtimeMechanismDesign& design);

    RealtimeFireMechanism(const RealtimeFireMechanism&) = delete;
    RealtimeFireMechanism& operator=(const RealtimeFireMechanism&) = delete;

    bool Initialize(std::string* errorMessage = nullptr);
    [[nodiscard]] bool IsInitialized() const;
    [[nodiscard]] const std::string& GetInitializeError() const;

    // Frame-delta entry point: accumulates into the design's fixed physics
    // step. Tests and the CLI can call Advance(1/sampleRate) for exact steps.
    void Advance(double frameDeltaSeconds);
    void Reset();

    // Commands, mirroring the baked runtimes so an eventual replacement can
    // keep the same high-level orchestration.
    bool CockHammer();
    bool PullTrigger();
    bool ReleaseTrigger();
    bool ReleaseHammer();

    [[nodiscard]] RealtimeHammerState GetHammerState() const;
    [[nodiscard]] RealtimeTriggerState GetTriggerState() const;
    [[nodiscard]] RealtimePinState GetPinState() const;
    [[nodiscard]] double GetTimeSeconds() const;
    [[nodiscard]] float GetHammerAngle() const;
    [[nodiscard]] float GetHammerAngularVelocity() const;
    [[nodiscard]] float GetTriggerAngle() const;
    [[nodiscard]] float GetTriggerAngularVelocity() const;
    [[nodiscard]] float GetPinOffset() const;
    [[nodiscard]] float GetPinVelocity() const;
    [[nodiscard]] float GetSearAngle() const;
    [[nodiscard]] float GetHammerContactAngle() const;
    [[nodiscard]] float GetHammerStrikeAngle() const;
    [[nodiscard]] const RealtimeMechanismDesign& GetDesign() const { return design_; }
    [[nodiscard]] unsigned int GetSearContactAddedCount() const;
    [[nodiscard]] unsigned int GetSearContactRemovedCount() const;
    [[nodiscard]] const std::vector<RealtimeMechanismEvent>& GetEvents() const;
    [[nodiscard]] bool HasEvent(RealtimeMechanismEventType type) const;

private:
    void StepFixed();
    void Emit(RealtimeMechanismEventType type, float value);
    void BeginHammerFall();

    RealtimeMechanismDesign design_{};
    PhysicsWorld world_{};
    unsigned int triggerHandle_ = 0;
    unsigned int hammerHandle_ = 0;
    unsigned int pinHandle_ = 0;
    unsigned int primerBlockHandle_ = 0;
    unsigned int searHandle_ = 0;

    bool initialized_ = false;
    std::string initializeError_;
    double accumulatorSeconds_ = 0.0;
    double fixedStepSeconds_ = 0.0;
    double simulatedTimeSeconds_ = 0.0;

    RealtimeHammerState hammerState_ = RealtimeHammerState::Rest;
    RealtimeTriggerState triggerState_ = RealtimeTriggerState::Idle;
    RealtimePinState pinState_ = RealtimePinState::Rest;
    bool breakIssued_ = false;
    float hammerContactAngle_ = 0.0f;
    float hammerStrikeAngle_ = 0.0f;
    float pinStartX_ = 0.0f;
    bool useContactConstraints_ = false;
    bool useSearContactConstraints_ = false;
    bool useSearLinkConstraint_ = false;
    bool searEngaged_ = false;
    bool searEngageRequested_ = false;
    bool hammerSettling_ = false;
    int hammerSettleSteps_ = 0;
    bool linkAbortRecovery_ = false;
    float linkAbortHoldAngle_ = 0.0f;
    float linkCockedSettledAngle_ = 0.0f;
    unsigned int searContactAddedCount_ = 0;
    unsigned int searContactRemovedCount_ = 0;
    std::vector<RealtimeMechanismEvent> events_;
};

} // namespace gunforge
