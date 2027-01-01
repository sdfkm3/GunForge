#include "modules/RealtimeFireMechanism.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "modules/HammerPlayback.hpp"

namespace gunforge
{

namespace
{

constexpr int kMaxStepsPerAdvance = 512;
constexpr float kHammerContactStep = 0.0005f;
constexpr float kTriggerHeldTolerance = 0.012f;
constexpr float kTriggerRestTolerance = 0.015f;
constexpr float kPinRestTolerance = 0.004f;
constexpr float kPinImpactTolerance = 0.004f;

[[nodiscard]] bool ValidateRealtimeDesign(
    const RealtimeMechanismDesign& design,
    std::string* errorMessage)
{
    const auto fail = [&](const char* message)
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = message;
        }
        return false;
    };
    if (design.sampleRate < 60 || design.sampleRate > 2000)
    {
        return fail("realtime sampleRate must be between 60 and 2000 Hz");
    }
    const float values[] = {
        design.triggerFingerTorque, design.triggerReturnStiffness,
        design.triggerReturnDamping, design.hammerImpulse, design.pinMass,
        design.pinHalfX, design.pinHalfY, design.pinHalfZ, design.pinTravel,
        design.pinSpringStiffness, design.pinSpringDamping,
        design.trigger.restAngle, design.trigger.pulledAngle,
        design.trigger.length, design.hammer.restAngle, design.hammer.cockedAngle,
        design.hammer.length, design.hammer.springStiffness, design.hammer.springDamping,
        design.searLength, design.searHalfHeight, design.searHalfDepth,
        design.searPivotX, design.searPivotY, design.searMass,
        design.searRestAngle, design.searPulledAngle, design.searServoSpeed,
        design.triggerSearLinkRadius, design.searLinkRadius,
        design.pinContactHammerAngle, design.pinContactOffsetX,
        design.pinContactOffsetY, design.pinContactRotation,
    };
    for (const float value : values)
    {
        if (!std::isfinite(value))
        {
            return fail("realtime mechanism design contains a non-finite value");
        }
    }
    if (design.triggerFingerTorque <= 0.0f || design.triggerReturnStiffness <= 0.0f
        || design.triggerReturnDamping < 0.0f)
    {
        return fail("trigger torques must be positive and damping non-negative");
    }
    if (design.trigger.restAngle - design.trigger.pulledAngle <= 0.02f)
    {
        return fail("trigger pulledAngle must be below restAngle");
    }
    if (design.trigger.breakProgress <= 0.05f || design.trigger.breakProgress >= 0.95f)
    {
        return fail("trigger breakProgress must be between 0.05 and 0.95");
    }
    if (design.hammer.cockedAngle - design.hammer.restAngle <= 0.1f)
    {
        return fail("hammer cockedAngle must exceed restAngle");
    }
    if (design.hammer.springStiffness <= 0.0f || design.hammer.springDamping < 0.0f
        || design.hammer.mass <= 0.0f || design.hammer.length <= 0.05f)
    {
        return fail("hammer geometry or spring is invalid");
    }
    if (design.hammerImpulse <= 0.0f || design.pinMass <= 0.0f || design.pinTravel <= 0.005f
        || design.pinSpringStiffness <= 0.0f || design.pinSpringDamping < 0.0f
        || design.pinHalfX <= 0.0f || design.pinHalfY <= 0.0f || design.pinHalfZ <= 0.0f)
    {
        return fail("firing-pin design must have positive mass, travel, spring and dimensions");
    }
    if (design.useSearContactConstraints
        && (!design.useContactConstraints || design.searLength <= 0.05f
            || design.searHalfHeight <= 0.0f || design.searHalfDepth <= 0.0f
            || design.searMass <= 0.0f || design.searServoSpeed <= 0.0f
            || std::abs(design.searRestAngle - design.searPulledAngle) <= 0.05f))
    {
        return fail("sear contact mode requires contact constraints and positive sear geometry");
    }
    if (design.useSearLinkConstraint
        && (!design.useSearContactConstraints
            || std::abs(design.triggerSearLinkRadius) <= 0.01f
            || std::abs(design.triggerSearLinkRadius) >= design.trigger.length
            || design.searLinkRadius == 0.0f))
    {
        return fail("sear link mode requires contact mode and non-zero link anchor radii");
    }
    return true;
}

} // namespace

const char* ToString(const RealtimeHammerState state)
{
    switch (state)
    {
    case RealtimeHammerState::Rest: return "Rest";
    case RealtimeHammerState::Cocking: return "Cocking";
    case RealtimeHammerState::Cocked: return "Cocked";
    case RealtimeHammerState::Falling: return "Falling";
    case RealtimeHammerState::Struck: return "Struck";
    }
    return "Unknown";
}

const char* ToString(const RealtimeTriggerState state)
{
    switch (state)
    {
    case RealtimeTriggerState::Idle: return "Idle";
    case RealtimeTriggerState::Pulling: return "Pulling";
    case RealtimeTriggerState::Held: return "Held";
    case RealtimeTriggerState::Returning: return "Returning";
    }
    return "Unknown";
}

const char* ToString(const RealtimePinState state)
{
    switch (state)
    {
    case RealtimePinState::Rest: return "Rest";
    case RealtimePinState::Driving: return "Driving";
    case RealtimePinState::Returning: return "Returning";
    }
    return "Unknown";
}

const char* ToString(const RealtimeMechanismEventType type)
{
    switch (type)
    {
    case RealtimeMechanismEventType::TriggerBreak: return "TriggerBreak";
    case RealtimeMechanismEventType::TriggerPulled: return "TriggerPulled";
    case RealtimeMechanismEventType::TriggerReset: return "TriggerReset";
    case RealtimeMechanismEventType::HammerCocked: return "HammerCocked";
    case RealtimeMechanismEventType::HammerStruck: return "HammerStruck";
    case RealtimeMechanismEventType::PrimerStruck: return "PrimerStruck";
    case RealtimeMechanismEventType::PinReturned: return "PinReturned";
    }
    return "Unknown";
}

RealtimeFireMechanism::RealtimeFireMechanism(const RealtimeMechanismDesign& design)
    : design_(design)
{
}

RealtimeMechanismDesign MakeContactFireMechanismDesign()
{
    RealtimeMechanismDesign design{};
    design.useContactConstraints = true;
    design.useSearContactConstraints = true;
    // A 29-degree stroke stores much less energy than the old long swing; the
    // mainspring is correspondingly stiffer so the vertical hammer still
    // drives the short, light pin all the way to the primer stop.
    design.hammer.springStiffness = 40.0f;
    // The linked four-bar needs enough fingertip torque to carry the sear
    // through its loaded release travel; 3 N*m stalled near -0.906 rad on some
    // solver/idle branches, 8 N*m releases reliably on all tested durations.
    design.triggerFingerTorque = 8.0f;
    design.searMass = 2.0f;
    // Hammer sits below the bore axis. Its pivot is lowered to y=0.50 while
    // the lever keeps length 0.50, so vertical-up (restAngle=+pi/2) puts the
    // tip exactly on the bore/firing-pin axis y=1.00. Cocked stays at the old
    // 2.08 rad (back-tilted "\"); the firing stroke is now only ~0.51 rad
    // (~29 degrees) from "\" to "|".
    design.hammer.pivotY = 0.50f;
    design.hammer.restAngle = 1.57079632679f;
    // Firing pin is a horizontal slider ON the bore axis, with its tail just
    // to the right of the vertical hammer face: centre = pivotX + halfHeight +
    // pinHalfX + 0.001. The vertical hammer pushes its tail along +X.
    design.pinContactHammerAngle = 1.57079632679f;
    design.pinContactOffsetX =
        design.hammer.halfHeight + design.pinHalfX + 0.001f;
    design.pinContactOffsetY = 0.0f;
    design.pinContactRotation = 0.0f;
    // Sear pawl reseated for the lower hammer pivot / shorter stroke. Pivot sits
    // above/right of the back-tilted hammer; the pawl points straight down at
    // rest and latches the hammer near the cocked-angle engagement. Pulling the
    // trigger rotates it counter-clockwise (towards -0.9 rad) out of the way.
    design.searPivotX = -1.30f;
    design.searPivotY = 0.86f;
    design.searLength = 0.30f;
    design.searRestAngle = -1.57079632679f;
    design.searPulledAngle = -0.90f;
    // Trigger/sear four-bar for the reseated pivots T(-0.85,0.66),
    // S(-1.30,0.86). The trigger anchor sits on the opposite crank tail
    // (rT=-0.20) and the sear anchor sits along the pawl arm (rS=+0.14).
    // Endpoint solve matches the short link L=0.363 at rest (-1.02,-pi/2)
    // and pulled (-1.48,-0.90). Transmission angle is ~69-72 degrees (never
    // near a toggle), unlike the rejected rT=+0.28/rS=-0.20 branch whose
    // 175-degree pulled pose changed assembly branch after ~0.8 s of idle.
    design.triggerSearLinkRadius = -0.20f;
    design.searLinkRadius = 0.14f;
    return design;
}

bool RealtimeFireMechanism::Initialize(std::string* errorMessage)
{
    if (errorMessage != nullptr)
    {
        errorMessage->clear();
    }
    initializeError_.clear();
    if (initialized_)
    {
        return true;
    }
    if (!ValidateRealtimeDesign(design_, &initializeError_))
    {
        if (errorMessage != nullptr) { *errorMessage = initializeError_; }
        return false;
    }
    useContactConstraints_ = design_.useContactConstraints;
    useSearContactConstraints_ = design_.useSearContactConstraints;
    useSearLinkConstraint_ = design_.useSearLinkConstraint;

    PhysicsWorld::Settings settings{};
    settings.fixedStepsPerSecond = design_.sampleRate;
    settings.collisionSteps = 1;
    if (!world_.Initialize(settings))
    {
        initializeError_ = "failed to initialize the shared realtime Jolt world";
        if (errorMessage != nullptr) { *errorMessage = initializeError_; }
        return false;
    }
    primerBlockHandle_ = 0;
    searHandle_ = 0;

    if (!world_.CreateHammerBody(
            design_.trigger.pivotX,
            design_.trigger.pivotY,
            design_.trigger.length,
            design_.trigger.halfHeight,
            design_.trigger.halfDepth,
            design_.trigger.mass,
            design_.trigger.restAngle,
            design_.trigger.pulledAngle - 0.06f,
            design_.trigger.restAngle + 0.06f,
            triggerHandle_))
    {
        initializeError_ = "failed to create the realtime trigger hinge body";
        if (errorMessage != nullptr) { *errorMessage = initializeError_; }
        world_.Shutdown();
        return false;
    }

    if (useSearContactConstraints_
        && !world_.CreateHammerBody(
            design_.searPivotX,
            design_.searPivotY,
            design_.searLength,
            design_.searHalfHeight,
            design_.searHalfDepth,
            design_.searMass,
            design_.searRestAngle,
            std::min(design_.searRestAngle, design_.searPulledAngle) - 0.06f,
            std::max(design_.searRestAngle, design_.searPulledAngle) + 0.06f,
            searHandle_,
            PhysicsWorld::CollisionGroup::ContactC))
    {
        initializeError_ = "failed to create the realtime sear pawl body";
        if (errorMessage != nullptr) { *errorMessage = initializeError_; }
        world_.Shutdown();
        return false;
    }

    if (!world_.CreateHammerBody(
            design_.hammer.pivotX,
            design_.hammer.pivotY,
            design_.hammer.length,
            design_.hammer.halfHeight,
            design_.hammer.halfDepth,
            design_.hammer.mass,
            design_.hammer.restAngle,
            design_.hammer.restAngle - 0.06f,
            design_.hammer.cockedAngle + 0.06f,
            hammerHandle_,
            useContactConstraints_
                ? PhysicsWorld::CollisionGroup::ContactA
                : PhysicsWorld::CollisionGroup::Mechanism))
    {
        initializeError_ = "failed to create the realtime hammer hinge body";
        if (errorMessage != nullptr) { *errorMessage = initializeError_; }
        world_.Shutdown();
        return false;
    }
    if (useSearContactConstraints_ && searHandle_ != 0)
    {
        // Engagement starts only when the hammer reaches Cocked. Until then
        // the sear is in the non-contact Mechanism layer.
        world_.SetBodyCollisionGroup(
            searHandle_, PhysicsWorld::CollisionGroup::Mechanism);
    }
    if (useSearContactConstraints_ && useSearLinkConstraint_ && searHandle_ != 0)
    {
        const float triggerCos = std::cos(design_.trigger.restAngle);
        const float triggerSin = std::sin(design_.trigger.restAngle);
        const float searCos = std::cos(design_.searRestAngle);
        const float searSin = std::sin(design_.searRestAngle);
        const float triggerPinX = design_.trigger.pivotX
            + triggerCos * design_.triggerSearLinkRadius;
        const float triggerPinY = design_.trigger.pivotY
            + triggerSin * design_.triggerSearLinkRadius;
        const float searPinX = design_.searPivotX
            + searCos * design_.searLinkRadius;
        const float searPinY = design_.searPivotY
            + searSin * design_.searLinkRadius;
        const float linkLength = std::hypot(triggerPinX - searPinX, triggerPinY - searPinY);
        if (!world_.CreateDistanceLink(
                triggerHandle_, triggerPinX, triggerPinY,
                searHandle_, searPinX, searPinY, linkLength))
        {
            initializeError_ = "failed to create the trigger-to-sear link constraint";
            if (errorMessage != nullptr) { *errorMessage = initializeError_; }
            world_.Shutdown();
            return false;
        }
    }

    const CollisionBox pinProbe = MakeHammerFiringPinProbe(design_.hammer);
    bool pinCreated = false;
    float contactPinCenterY = 0.0f;
    if (useContactConstraints_)
    {
        // The pin seat is specified relative to the hammer tip at
        // pinContactHammerAngle. This lets the same collision solver test a
        // near-vertical hammer strike without changing the hammer hinge.
        const float contactCos = std::cos(design_.pinContactHammerAngle);
        const float contactSin = std::sin(design_.pinContactHammerAngle);
        const float contactTipX = design_.hammer.pivotX
            + design_.hammer.length * contactCos;
        const float contactTipY = design_.hammer.pivotY
            + design_.hammer.length * contactSin;
        pinStartX_ = contactTipX + design_.pinContactOffsetX;
        const float pinCenterY = contactTipY + design_.pinContactOffsetY;
        pinCreated = world_.CreateSliderBody(
            pinStartX_,
            pinStartX_,
            pinStartX_ + design_.pinTravel + 0.03f,
            design_.pinHalfX,
            design_.pinHalfY,
            design_.pinHalfZ,
            design_.pinMass,
            pinHandle_,
            PhysicsWorld::CollisionGroup::ContactB,
            pinCenterY,
            0.0f,
            design_.pinContactRotation);
        contactPinCenterY = pinCenterY;
    }
    else
    {
        pinStartX_ = 0.0f;
        pinCreated = world_.CreateSliderBody(
            0.0f, 0.0f, design_.pinTravel, design_.pinHalfX, design_.pinHalfY,
            design_.pinHalfZ, design_.pinMass, pinHandle_);
    }
    if (!pinCreated)
    {
        initializeError_ = "failed to create the realtime firing-pin slider body";
        if (errorMessage != nullptr) { *errorMessage = initializeError_; }
        world_.Shutdown();
        return false;
    }

    // The hammer->pin contact is still detected as the first overlap between
    // the hammer head proxy and the firing-pin probe. Using the actual proxy
    // geometry (instead of a hand-picked angle) keeps this first live solver
    // aligned with the baked assembly's contact definition.
    bool contactFound = false;
    for (float angle = design_.hammer.cockedAngle; angle >= design_.hammer.restAngle;
         angle -= kHammerContactStep)
    {
        const auto boxes = ComputeHammerCollisionBoxes(design_.hammer, angle);
        if (CollisionBoxesOverlap(
                boxes[static_cast<std::size_t>(HammerProxyIndex::Head)], pinProbe))
        {
            hammerContactAngle_ = angle;
            contactFound = true;
            break;
        }
    }
    if (!contactFound)
    {
        initializeError_ = "hammer head proxy never overlaps the firing-pin probe";
        if (errorMessage != nullptr) { *errorMessage = initializeError_; }
        world_.Shutdown();
        return false;
    }

    if (useContactConstraints_)
    {
        // Real primer boundary. The pin's forward face reaches this static box
        // slightly before its slider's soft limit (the slider max was widened
        // by 3 cm above), so the stop is a real Jolt contact. The pin centre
        // is rotated with the pin box, hence the +X extent uses both half sizes.
        const float pinWorldHalfX =
            std::abs(std::cos(design_.pinContactRotation)) * design_.pinHalfX
            + std::abs(std::sin(design_.pinContactRotation)) * design_.pinHalfY;
        const float blockerHalfX = 0.02f;
        const float stopBackFaceX = pinStartX_ + design_.pinTravel
            + pinWorldHalfX - 0.0005f;
        const float blockerHalfY = std::max(0.12f, design_.pinHalfY * 2.0f);
        const float blockerHalfZ = std::max(0.10f, design_.pinHalfZ * 2.0f);
        if (!world_.CreateStaticBox(
                stopBackFaceX + blockerHalfX,
                contactPinCenterY,
                0.0f,
                blockerHalfX,
                blockerHalfY,
                blockerHalfZ,
                primerBlockHandle_))
        {
            initializeError_ = "failed to create the realtime primer stop body";
            if (errorMessage != nullptr) { *errorMessage = initializeError_; }
            world_.Shutdown();
            return false;
        }
    }

    fixedStepSeconds_ = 1.0 / static_cast<double>(design_.sampleRate);
    accumulatorSeconds_ = 0.0;
    simulatedTimeSeconds_ = 0.0;
    hammerState_ = RealtimeHammerState::Rest;
    triggerState_ = RealtimeTriggerState::Idle;
    pinState_ = RealtimePinState::Rest;
    breakIssued_ = false;
    hammerStrikeAngle_ = 0.0f;
    searContactAddedCount_ = 0;
    searContactRemovedCount_ = 0;
    searEngaged_ = false;
    searEngageRequested_ = false;
    hammerSettling_ = false;
    hammerSettleSteps_ = 0;
    linkAbortRecovery_ = false;
    linkCockedSettledAngle_ = 0.0f;
    events_.clear();
    initialized_ = true;
    return true;
}

bool RealtimeFireMechanism::IsInitialized() const
{
    return initialized_;
}

const std::string& RealtimeFireMechanism::GetInitializeError() const
{
    return initializeError_;
}

void RealtimeFireMechanism::Reset()
{
    if (!initialized_)
    {
        return;
    }
    world_.Shutdown();
    initialized_ = false;
    triggerHandle_ = 0;
    hammerHandle_ = 0;
    pinHandle_ = 0;
    primerBlockHandle_ = 0;
    searHandle_ = 0;
    events_.clear();
    std::string error;
    Initialize(&error);
}

void RealtimeFireMechanism::Emit(const RealtimeMechanismEventType type, const float value)
{
    events_.push_back(RealtimeMechanismEvent{simulatedTimeSeconds_, type, value});
}

void RealtimeFireMechanism::BeginHammerFall()
{
    hammerState_ = RealtimeHammerState::Falling;
    searEngaged_ = false;
    searEngageRequested_ = false;
    hammerSettling_ = false;
    hammerSettleSteps_ = 0;
    linkAbortRecovery_ = false;
    linkCockedSettledAngle_ = 0.0f;
    if (useSearContactConstraints_ && searHandle_ != 0)
    {
        world_.SetBodyCollisionGroup(
            searHandle_, PhysicsWorld::CollisionGroup::Mechanism);
    }
    if (!useSearContactConstraints_)
    {
        world_.StopBody(hammerHandle_);
    }
}

bool RealtimeFireMechanism::CockHammer()
{
    if (!initialized_)
    {
        return false;
    }
    if (hammerState_ == RealtimeHammerState::Cocking
        || hammerState_ == RealtimeHammerState::Cocked
        || hammerState_ == RealtimeHammerState::Falling)
    {
        return false;
    }
    hammerState_ = RealtimeHammerState::Cocking;
    searEngaged_ = false;
    searEngageRequested_ = false;
    hammerSettling_ = false;
    hammerSettleSteps_ = 0;
    linkAbortRecovery_ = false;
    linkCockedSettledAngle_ = 0.0f;
    if (useSearContactConstraints_ && searHandle_ != 0)
    {
        world_.SetBodyCollisionGroup(
            searHandle_, PhysicsWorld::CollisionGroup::Mechanism);
    }
    return true;
}

bool RealtimeFireMechanism::PullTrigger()
{
    if (!initialized_ || triggerState_ != RealtimeTriggerState::Idle)
    {
        return false;
    }
    triggerState_ = RealtimeTriggerState::Pulling;
    breakIssued_ = false;
    if (useSearLinkConstraint_ && linkAbortRecovery_ && hammerHandle_ != 0)
    {
        // The recovery servo held the hammer while the cranks reseated.
        // Release that hold now so the mainspring loads the real sear contact
        // for this fresh pull.
        world_.StopBody(hammerHandle_);
        linkAbortRecovery_ = false;
    }
    if (useSearLinkConstraint_ && searHandle_ != 0)
    {
        // Leave the idle holding servo before a finger pull: during Pulling/
        // Held the sear is driven only by the trigger through the rigid link.
        world_.StopBody(searHandle_);
    }
    return true;
}

bool RealtimeFireMechanism::ReleaseTrigger()
{
    if (!initialized_)
    {
        return false;
    }
    if (triggerState_ == RealtimeTriggerState::Pulling
        || triggerState_ == RealtimeTriggerState::Held)
    {
        if (useSearLinkConstraint_ && hammerState_ == RealtimeHammerState::Cocked
            && !breakIssued_)
        {
            // Early abort while the linked sear still carries the mainspring:
            // keep the hammer unloaded by the servo until trigger + sear have
            // returned to their rest branch, otherwise the load backdrives the
            // linkage to the wrong equilibrium and the hammer drops part-way.
            linkAbortRecovery_ = true;
            linkAbortHoldAngle_ = linkCockedSettledAngle_ > 0.0f
                ? linkCockedSettledAngle_
                : world_.GetBodyAngleZ(hammerHandle_);
        }
        triggerState_ = RealtimeTriggerState::Returning;
        return true;
    }
    return false;
}

bool RealtimeFireMechanism::ReleaseHammer()
{
    if (!initialized_ || hammerState_ != RealtimeHammerState::Cocked)
    {
        return false;
    }
    BeginHammerFall();
    return true;
}

void RealtimeFireMechanism::Advance(const double frameDeltaSeconds)
{
    if (!initialized_ || !(frameDeltaSeconds > 0.0)
        || !std::isfinite(frameDeltaSeconds))
    {
        return;
    }
    accumulatorSeconds_ += std::min(frameDeltaSeconds, 0.25);
    int steps = 0;
    while (accumulatorSeconds_ + 1.0e-12 >= fixedStepSeconds_ && steps < kMaxStepsPerAdvance)
    {
        StepFixed();
        accumulatorSeconds_ -= fixedStepSeconds_;
        ++steps;
    }
    if (steps == kMaxStepsPerAdvance)
    {
        accumulatorSeconds_ = 0.0;
    }
}

void RealtimeFireMechanism::StepFixed()
{
    const float delta = static_cast<float>(fixedStepSeconds_);

    const float triggerAngleBefore = world_.GetBodyAngleZ(triggerHandle_);
    const float triggerOmegaBefore = world_.GetBodyAngularVelocityZ(triggerHandle_);
    const float hammerAngleBefore = world_.GetBodyAngleZ(hammerHandle_);
    const float hammerOmegaBefore = world_.GetBodyAngularVelocityZ(hammerHandle_);
    const float pinBefore = world_.GetBodyPositionX(pinHandle_);
    const float pinOffsetBefore = pinBefore - pinStartX_;
    const float pinVelocityBefore = world_.GetBodyVelocityX(pinHandle_);

    // Trigger: a real return spring/damper plus a constant fingertip torque
    // while Pulling/Held. No servo or baked timeline acts on the trigger.
    float triggerTorque =
        -design_.triggerReturnStiffness * (triggerAngleBefore - design_.trigger.restAngle)
        - design_.triggerReturnDamping * triggerOmegaBefore;
    if (triggerState_ == RealtimeTriggerState::Pulling
        || triggerState_ == RealtimeTriggerState::Held)
    {
        triggerTorque -= design_.triggerFingerTorque;
    }
    world_.AddBodyTorqueZ(triggerHandle_, triggerTorque);
    if (useSearLinkConstraint_ && hammerState_ == RealtimeHammerState::Cocking
        && !searEngageRequested_)
    {
        // Cocking actuator: pull the trigger/sear train clear through the
        // same rigid link (no independent sear servo). Once the hammer is at
        // its cocked angle the motor is turned off and the trigger return
        // spring drives trigger + sear back so the sear catches the hammer.
        world_.SetHammerServoTarget(
            triggerHandle_, design_.trigger.pulledAngle, design_.trigger.pullSpeed * 4.0f);
    }

    if (useSearContactConstraints_ && searHandle_ != 0 && !useSearLinkConstraint_)
    {
        const float pullSpan =
            design_.trigger.restAngle - design_.trigger.pulledAngle;
        const float triggerProgress = std::clamp(
            (design_.trigger.restAngle - triggerAngleBefore) / pullSpan,
            0.0f,
            1.0f);
        // During cocking the sear stays pre-seated at rest (its collision with
        // the hammer is enabled only near the cocked angle). Once the hammer
        // is held, the trigger stroke moves the sear to pulledAngle.
        const float searTarget = hammerState_ == RealtimeHammerState::Cocking
            ? design_.searRestAngle
            : design_.searRestAngle
                + (design_.searPulledAngle - design_.searRestAngle) * triggerProgress;
        world_.SetHammerServoTarget(
            searHandle_, searTarget, design_.searServoSpeed);
    }
    else if (useSearContactConstraints_ && useSearLinkConstraint_ && searHandle_ != 0
             && ((hammerState_ == RealtimeHammerState::Cocked
                     && triggerState_ == RealtimeTriggerState::Idle)
                 || (searEngageRequested_ && triggerState_ == RealtimeTriggerState::Idle)
                 || triggerState_ == RealtimeTriggerState::Returning))
    {
        // Link mode uses the sear servo only as an idle hold/return assist.
        // During Pulling/Held the servo is off and the rigid link alone drives
        // the sear from the trigger. This lets a spring-free sear carry the
        // mainspring statically and still release through a real mechanical
        // trigger->sear link.
        world_.SetHammerServoTarget(
            searHandle_, design_.searRestAngle, design_.searServoSpeed);
    }

    // Hammer: servo only acts while Cocking/Cocked (the latch abstraction).
    // After Release, only the mainspring torque accelerates the dynamic body.
    if (hammerState_ == RealtimeHammerState::Cocking)
    {
        if (useSearContactConstraints_ && hammerSettling_)
        {
            // The sear has caught the hammer; let the mainspring settle it on
            // the real sear contact before announcing HammerCocked.
            const float torque =
                -design_.hammer.springStiffness
                    * (hammerAngleBefore - design_.hammer.restAngle)
                - design_.hammer.springDamping * hammerOmegaBefore;
            world_.AddBodyTorqueZ(hammerHandle_, torque);
        }
        else
        {
            world_.SetHammerServoTarget(
                hammerHandle_, design_.hammer.cockedAngle, design_.hammer.cockingSpeed);
        }
    }
    else if (hammerState_ == RealtimeHammerState::Cocked)
    {
        if (useSearLinkConstraint_
            && (triggerState_ == RealtimeTriggerState::Returning || linkAbortRecovery_))
        {
            if (linkAbortRecovery_)
            {
                world_.SetHammerServoTarget(
                    hammerHandle_, linkAbortHoldAngle_, design_.hammer.cockingSpeed);
            }
            else
            {
            // Early-abort return assist: unload the sear with the cocking
            // servo while the trigger/sear train travels back to its rest
            // branch. Once the trigger is Idle, mainspring load returns to
            // the sear contact.
            world_.SetHammerServoTarget(
                hammerHandle_, design_.hammer.cockedAngle, design_.hammer.cockingSpeed);
            }
        }
        else if (useSearContactConstraints_ && searEngaged_)
        {
            // The trigger's sear arm holds the hammer; no servo latch. The
            // mainspring continuously loads the sear contact until it opens.
            const float torque =
                -design_.hammer.springStiffness
                    * (hammerAngleBefore - design_.hammer.restAngle)
                - design_.hammer.springDamping * hammerOmegaBefore;
            world_.AddBodyTorqueZ(hammerHandle_, torque);
        }
        else
        {
            world_.SetHammerServoTarget(hammerHandle_, design_.hammer.cockedAngle, 0.0f);
        }
    }
    else if (hammerState_ == RealtimeHammerState::Falling)
    {
        const float torque =
            -design_.hammer.springStiffness
                * (hammerAngleBefore - design_.hammer.restAngle)
            - design_.hammer.springDamping * hammerOmegaBefore;
        world_.AddBodyTorqueZ(hammerHandle_, torque);
    }

    if (pinState_ != RealtimePinState::Rest)
    {
        world_.AddBodyForceX(
            pinHandle_,
            -design_.pinSpringStiffness * pinOffsetBefore
                - design_.pinSpringDamping * pinVelocityBefore);
    }

    world_.Step(delta);
    simulatedTimeSeconds_ += fixedStepSeconds_;
    const auto& contacts = world_.GetContactEvents();
    const auto hasContact = [&contacts](const unsigned int first, const unsigned int second)
    {
        for (const PhysicsWorld::BodyContact& contact : contacts)
        {
            if ((contact.bodyA == first && contact.bodyB == second)
                || (contact.bodyA == second && contact.bodyB == first))
            {
                return true;
            }
        }
        return false;
    };
    const auto& removedContacts = world_.GetContactRemovedEvents();
    const auto hasRemovedContact =
        [&removedContacts](const unsigned int first, const unsigned int second)
    {
        for (const PhysicsWorld::BodyContact& contact : removedContacts)
        {
            if ((contact.bodyA == first && contact.bodyB == second)
                || (contact.bodyA == second && contact.bodyB == first))
            {
                return true;
            }
        }
        return false;
    };
    const float triggerAngleAfter = world_.GetBodyAngleZ(triggerHandle_);
    const float triggerOmegaAfter = world_.GetBodyAngularVelocityZ(triggerHandle_);
    const float hammerAngleAfter = world_.GetBodyAngleZ(hammerHandle_);
    const float hammerOmegaAfter = world_.GetBodyAngularVelocityZ(hammerHandle_);
    const float pinAfter = world_.GetBodyPositionX(pinHandle_);
    const float pinOffsetAfter = pinAfter - pinStartX_;
    const float pinVelocityAfter = world_.GetBodyVelocityX(pinHandle_);

    if (useSearContactConstraints_)
    {
        if (searHandle_ != 0 && hasContact(hammerHandle_, searHandle_))
        {
            ++searContactAddedCount_;
            searEngaged_ = true;
        }
        if (searHandle_ != 0 && hasRemovedContact(hammerHandle_, searHandle_))
        {
            ++searContactRemovedCount_;
        }
    }

    if (useSearContactConstraints_ && !breakIssued_
        && hammerState_ == RealtimeHammerState::Cocked
        && (triggerState_ == RealtimeTriggerState::Pulling
            || triggerState_ == RealtimeTriggerState::Held)
        && searHandle_ != 0 && hasRemovedContact(hammerHandle_, searHandle_))
    {
        // The sear arm physically held the hammer while Cocked. Jolt reports
        // that the hammer/sear contact manifold disappeared this step; that
        // real loss of contact is the Break event (not a trigger angle test).
        breakIssued_ = true;
        Emit(RealtimeMechanismEventType::TriggerBreak, triggerOmegaAfter);
        BeginHammerFall();
    }

    if (triggerState_ == RealtimeTriggerState::Pulling)
    {
        const float breakAngle = design_.trigger.restAngle
            + (design_.trigger.pulledAngle - design_.trigger.restAngle)
                * design_.trigger.breakProgress;
        const bool angleBreak = !useSearContactConstraints_
            && triggerAngleAfter <= breakAngle;
        if (!breakIssued_ && angleBreak)
        {
            breakIssued_ = true;
            Emit(RealtimeMechanismEventType::TriggerBreak, triggerOmegaAfter);
            if (hammerState_ == RealtimeHammerState::Cocked)
            {
                BeginHammerFall();
            }
        }
        if (triggerAngleAfter <= design_.trigger.pulledAngle + kTriggerHeldTolerance
            || (useSearLinkConstraint_ && breakIssued_))
        {
            // In link mode the rigid linkage can stop the trigger just short
            // of its modelled overtravel limit. Once Break has occurred while
            // the finger is still pulling, the trigger is at the held stop.
            triggerState_ = RealtimeTriggerState::Held;
            Emit(RealtimeMechanismEventType::TriggerPulled, triggerOmegaAfter);
        }
    }
    else if (triggerState_ == RealtimeTriggerState::Returning)
    {
        if (triggerAngleAfter >= design_.trigger.restAngle - kTriggerRestTolerance
            && std::abs(triggerOmegaAfter) <= 0.25f)
        {
            triggerState_ = RealtimeTriggerState::Idle;
            world_.StopBody(triggerHandle_);
            Emit(RealtimeMechanismEventType::TriggerReset, triggerOmegaAfter);
        }
    }

    if (hammerState_ == RealtimeHammerState::Cocking)
    {
        if (useSearContactConstraints_)
        {
            if (useSearLinkConstraint_)
            {
                // Link mode: the trigger servo has pulled the trigger/sear
                // train clear through the rigid link. At the cocked angle,
                // stop that actuator and let the trigger return spring drive
                // trigger + sear back. Re-enable hammer/sear contact and wait
                // for the real contact before declaring HammerCocked.
                if (!searEngageRequested_
                    && hammerAngleAfter >= design_.hammer.cockedAngle - 0.02f
                    && std::abs(hammerOmegaAfter) <= 0.8f)
                {
                    searEngageRequested_ = true;
                    world_.StopBody(triggerHandle_);
                }
                const float searAngleAfter = searHandle_ != 0
                    ? world_.GetBodyAngleZ(searHandle_)
                    : design_.searRestAngle;
                if (searEngageRequested_ && !searEngaged_
                    && searAngleAfter <= design_.searRestAngle + 0.10f
                    && searHandle_ != 0)
                {
                    // The trigger return spring has brought the linked sear
                    // back down to its rest seat (new geometry retracts toward
                    // less-negative angles). Only now restore hammer/sear
                    // contact so the hammer is caught at a well-supported seat.
                    world_.SetBodyCollisionGroup(
                        searHandle_, PhysicsWorld::CollisionGroup::ContactC);
                }
            }
            else
            {
            // The hammer reaches its Cocked angle first, then the sear is
            // returned from its retracted (lifting) angle. HammerCocked is
            // emitted only once the real hammer/sear contact exists: from
            // then on the mainspring is carried by the contact, not a servo.
            if (!searEngageRequested_
                && hammerAngleAfter >= design_.hammer.cockedAngle - 0.02f
                && std::abs(hammerOmegaAfter) <= 0.8f)
            {
                searEngageRequested_ = true;
                world_.StopBody(hammerHandle_);
                if (searHandle_ != 0)
                {
                    world_.SetBodyCollisionGroup(
                        searHandle_, PhysicsWorld::CollisionGroup::ContactC);
                }
            }
            }
            if (searEngageRequested_ && searEngaged_)
            {
                // HammerCocked is only announced after the mainspring has
                // settled the hammer onto the real sear contact. This keeps
                // the ready pose identical for 30/240/480 Hz callers and
                // avoids declaring Cocked while the hammer is still bouncing.
                if (!hammerSettling_)
                {
                    hammerSettling_ = true;
                    hammerSettleSteps_ = 0;
                    world_.StopBody(hammerHandle_);
                }
                ++hammerSettleSteps_;
                const int requiredSettleSteps = useSearLinkConstraint_ ? 96 : 24;
                if (hammerSettleSteps_ >= requiredSettleSteps
                    && std::abs(hammerOmegaAfter) <= 0.5f
                    && hammerAngleAfter >= design_.hammer.cockedAngle - 0.30f)
                {
                    hammerState_ = RealtimeHammerState::Cocked;
                    world_.StopBody(hammerHandle_);
                    if (useSearLinkConstraint_)
                    {
                        linkCockedSettledAngle_ = hammerAngleAfter;
                    }
                    Emit(RealtimeMechanismEventType::HammerCocked, hammerOmegaAfter);
                }
            }
        }
        else if (hammerAngleAfter >= design_.hammer.cockedAngle - 0.02f
                 && std::abs(hammerOmegaAfter) <= 0.8f)
        {
            hammerState_ = RealtimeHammerState::Cocked;
            world_.StopBody(hammerHandle_);
            if (useSearContactConstraints_ && searHandle_ != 0)
            {
                world_.SetBodyCollisionGroup(
                    searHandle_, PhysicsWorld::CollisionGroup::ContactC);
            }
            Emit(RealtimeMechanismEventType::HammerCocked, hammerOmegaAfter);
        }
    }
    else if (hammerState_ == RealtimeHammerState::Falling)
    {
        if (useContactConstraints_)
        {
            // Real ContactA/ContactB collision. Jolt's OnContactAdded callback
            // reports the actual hammer/pin pair; no proxy angle, displacement
            // heuristic, or prescribed impulse decides HammerStruck. Do NOT
            // stop the hammer body here: the solver must resolve momentum.
            if (pinState_ == RealtimePinState::Rest
                && hasContact(hammerHandle_, pinHandle_))
            {
                hammerState_ = RealtimeHammerState::Struck;
                pinState_ = RealtimePinState::Driving;
                hammerStrikeAngle_ = hammerAngleAfter;
                Emit(RealtimeMechanismEventType::HammerStruck, hammerOmegaAfter);
            }
        }
        else if (hammerAngleAfter <= hammerContactAngle_ && hammerOmegaAfter < 0.0f)
        {
            hammerState_ = RealtimeHammerState::Struck;
            world_.StopBody(hammerHandle_);
            hammerStrikeAngle_ = hammerAngleAfter;
            Emit(RealtimeMechanismEventType::HammerStruck, hammerOmegaAfter);
            world_.AddBodyImpulseX(pinHandle_, design_.hammerImpulse);
            pinState_ = RealtimePinState::Driving;
        }
    }

    if (pinState_ == RealtimePinState::Driving)
    {
        if (useContactConstraints_)
        {
            // The static primer stop is a real Jolt body. PrimerStruck fires
            // only on the OnContactAdded event between pin and stop block.
            if (primerBlockHandle_ != 0
                && hasContact(pinHandle_, primerBlockHandle_))
            {
                pinState_ = RealtimePinState::Returning;
                Emit(RealtimeMechanismEventType::PrimerStruck, pinVelocityBefore);
            }
        }
        else if (pinOffsetAfter >= design_.pinTravel - kPinImpactTolerance
                 && pinVelocityBefore > 0.5f)
        {
            pinState_ = RealtimePinState::Returning;
            Emit(RealtimeMechanismEventType::PrimerStruck, pinVelocityBefore);
        }
    }
    else if (pinState_ == RealtimePinState::Returning)
    {
        if (pinOffsetAfter <= kPinRestTolerance && std::abs(pinVelocityAfter) <= 0.5f)
        {
            pinState_ = RealtimePinState::Rest;
            world_.StopBody(pinHandle_);
            Emit(RealtimeMechanismEventType::PinReturned, pinVelocityAfter);
        }
    }
}

RealtimeHammerState RealtimeFireMechanism::GetHammerState() const { return hammerState_; }
RealtimeTriggerState RealtimeFireMechanism::GetTriggerState() const { return triggerState_; }
RealtimePinState RealtimeFireMechanism::GetPinState() const { return pinState_; }
double RealtimeFireMechanism::GetTimeSeconds() const { return simulatedTimeSeconds_; }

float RealtimeFireMechanism::GetHammerAngle() const
{
    return initialized_ ? world_.GetBodyAngleZ(hammerHandle_) : 0.0f;
}

float RealtimeFireMechanism::GetHammerAngularVelocity() const
{
    return initialized_ ? world_.GetBodyAngularVelocityZ(hammerHandle_) : 0.0f;
}

float RealtimeFireMechanism::GetTriggerAngle() const
{
    return initialized_ ? world_.GetBodyAngleZ(triggerHandle_) : 0.0f;
}

float RealtimeFireMechanism::GetTriggerAngularVelocity() const
{
    return initialized_ ? world_.GetBodyAngularVelocityZ(triggerHandle_) : 0.0f;
}

float RealtimeFireMechanism::GetPinOffset() const
{
    return initialized_ ? world_.GetBodyPositionX(pinHandle_) - pinStartX_ : 0.0f;
}

float RealtimeFireMechanism::GetPinVelocity() const
{
    return initialized_ ? world_.GetBodyVelocityX(pinHandle_) : 0.0f;
}

float RealtimeFireMechanism::GetSearAngle() const
{
    return initialized_ && searHandle_ != 0
        ? world_.GetBodyAngleZ(searHandle_)
        : 0.0f;
}

float RealtimeFireMechanism::GetHammerContactAngle() const { return hammerContactAngle_; }
float RealtimeFireMechanism::GetHammerStrikeAngle() const { return hammerStrikeAngle_; }

unsigned int RealtimeFireMechanism::GetSearContactAddedCount() const
{
    return searContactAddedCount_;
}

unsigned int RealtimeFireMechanism::GetSearContactRemovedCount() const
{
    return searContactRemovedCount_;
}

const std::vector<RealtimeMechanismEvent>& RealtimeFireMechanism::GetEvents() const
{
    return events_;
}

bool RealtimeFireMechanism::HasEvent(const RealtimeMechanismEventType type) const
{
    return std::any_of(
        events_.begin(), events_.end(),
        [type](const RealtimeMechanismEvent& event) { return event.type == type; });
}

} // namespace gunforge
