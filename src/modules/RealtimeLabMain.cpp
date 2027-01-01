#include <algorithm>
#include <iomanip>
#include <iostream>
#include <string>

#include "modules/RealtimeFireMechanism.hpp"

using namespace gunforge;

int main(const int argumentCount, char** arguments)
{
    RealtimeMechanismDesign design{};
    float settleBeforePull = 0.0f;
    bool traceLink = false;
    int earlyReleaseSteps = -1;
    float callerDelta = -1.0f;
    bool pullAgainAfterAbort = false;
    double pullAgainDelay = 0.5;
    for (int index = 1; index < argumentCount; ++index)
    {
        const std::string argument = arguments[index];
        if (argument == "--contact")
        {
            design = MakeContactFireMechanismDesign();
            continue;
        }
        if (argument == "--sear")
        {
            design = MakeContactFireMechanismDesign();
            design.useSearContactConstraints = true;
            continue;
        }
        if (argument == "--sear-link")
        {
            design = MakeContactFireMechanismDesign();
            design.useSearContactConstraints = true;
            design.useSearLinkConstraint = true;
            continue;
        }
        if (argument == "--trace-link")
        {
            traceLink = true;
            continue;
        }
        if (argument == "--pull-again")
        {
            pullAgainAfterAbort = true;
            continue;
        }
        if (argument == "--pull-again-delay" && index + 1 < argumentCount)
        {
            pullAgainDelay = std::stod(arguments[++index]);
            continue;
        }
        if (argument == "--early-release-steps" && index + 1 < argumentCount)
        {
            earlyReleaseSteps = std::stoi(arguments[++index]);
            continue;
        }
        if (argument == "--call-delta" && index + 1 < argumentCount)
        {
            callerDelta = std::stof(arguments[++index]);
            continue;
        }
        if (argument == "--settle-before-pull" && index + 1 < argumentCount)
        {
            settleBeforePull = std::stof(arguments[++index]);
            continue;
        }
        if (index + 1 < argumentCount
            && (argument == "--hammer-spring" || argument == "--hammer-damping"
                || argument == "--pin-mass" || argument == "--pin-spring"
                || argument == "--pin-travel" || argument == "--sear-length"
                || argument == "--sear-angle" || argument == "--sear-half-height"
                || argument == "--trigger-return-stiffness"
                || argument == "--trigger-finger-torque"
                || argument == "--trigger-return-damping"
                || argument == "--pin-contact-angle"
                || argument == "--pin-contact-dx"
                || argument == "--pin-contact-dy"
                || argument == "--pin-contact-rotation"
                || argument == "--hammer-rest-angle"
                || argument == "--hammer-cocked-angle"
                || argument == "--sear-mass"
                || argument == "--sear-pivot-x"
                || argument == "--sear-pivot-y"
                || argument == "--sear-pulled-angle"
                || argument == "--trigger-link-radius"
                || argument == "--sear-link-radius"))
        {
            const float value = std::stof(arguments[++index]);
            if (argument == "--hammer-spring") { design.hammer.springStiffness = value; }
            else if (argument == "--hammer-damping") { design.hammer.springDamping = value; }
            else if (argument == "--pin-mass") { design.pinMass = value; }
            else if (argument == "--pin-spring") { design.pinSpringStiffness = value; }
            else if (argument == "--pin-travel") { design.pinTravel = value; }
            else if (argument == "--sear-length") { design.searLength = value; }
            else if (argument == "--sear-angle") { design.searRestAngle = value; }
            else if (argument == "--sear-half-height") { design.searHalfHeight = value; }
            else if (argument == "--trigger-return-stiffness") { design.triggerReturnStiffness = value; }
            else if (argument == "--trigger-finger-torque") { design.triggerFingerTorque = value; }
            else if (argument == "--trigger-return-damping") { design.triggerReturnDamping = value; }
            else if (argument == "--pin-contact-angle") { design.pinContactHammerAngle = value; }
            else if (argument == "--pin-contact-dx") { design.pinContactOffsetX = value; }
            else if (argument == "--pin-contact-dy") { design.pinContactOffsetY = value; }
            else if (argument == "--pin-contact-rotation") { design.pinContactRotation = value; }
            else if (argument == "--hammer-rest-angle") { design.hammer.restAngle = value; }
            else if (argument == "--hammer-cocked-angle") { design.hammer.cockedAngle = value; }
            else if (argument == "--sear-mass") { design.searMass = value; }
            else if (argument == "--sear-pivot-x") { design.searPivotX = value; }
            else if (argument == "--sear-pivot-y") { design.searPivotY = value; }
            else if (argument == "--sear-pulled-angle") { design.searPulledAngle = value; }
            else if (argument == "--trigger-link-radius") { design.triggerSearLinkRadius = value; }
            else if (argument == "--sear-link-radius") { design.searLinkRadius = value; }
        }
    }
    RealtimeFireMechanism mechanism(design);
    const float advanceDelta = callerDelta > 0.0f
        ? callerDelta
        : 1.0f / design.sampleRate;
    std::string error;
    if (!mechanism.Initialize(&error))
    {
        std::cerr << "Realtime mechanism initialization failed: " << error << '\n';
        return 1;
    }

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "GunForge realtime-fire experiment\n";
    std::cout << "  world: shared Jolt world at " << design.sampleRate << " Hz\n";
    std::cout << "  hammer->pin coupling: "
              << (design.useContactConstraints
                      ? "real ContactA/ContactB Jolt collision"
                      : "proxy contact angle + prescribed impulse")
              << '\n';
    std::cout << "  primer boundary: "
              << (design.useContactConstraints
                      ? "real static stop contact (ContactB vs NonMoving)"
                      : "pin forward-travel threshold")
              << '\n';
    std::cout << "  trigger->hammer coupling: "
              << (design.useSearContactConstraints
                      ? (design.useSearLinkConstraint
                             ? "ContactC sear arm vs ContactA hammer; trigger/sear rigid link"
                             : "real ContactC sear arm vs ContactA hammer")
                      : (design.useContactConstraints
                             ? "TriggerBreak angle threshold (trigger lever not in contact)"
                             : "TriggerBreak angle threshold"))
              << '\n';
    std::cout << "  hammer-head contact angle: " << mechanism.GetHammerContactAngle()
              << " rad\n";
    std::cout << "  no behavior packages / no baked frame tracks in this run\n\n";

    std::size_t printedEvents = 0;
    const auto printEvents = [&]()
    {
        const auto& events = mechanism.GetEvents();
        for (; printedEvents < events.size(); ++printedEvents)
        {
            const RealtimeMechanismEvent& event = events[printedEvents];
            std::cout << "  t=" << std::setw(7) << event.timeSeconds << " s  "
                      << std::setw(14) << std::left << ToString(event.type)
                      << std::right << " value=" << event.value << '\n';
        }
    };

    if (!mechanism.CockHammer())
    {
        std::cerr << "CockHammer rejected at startup\n";
        return 1;
    }
    for (int step = 0; step < design.sampleRate * 4
         && mechanism.GetHammerState() != RealtimeHammerState::Cocked; ++step)
    {
        mechanism.Advance(advanceDelta);
        if (traceLink && step % 24 == 0)
        {
            std::cout << "  TRACE t=" << mechanism.GetTimeSeconds()
                      << " h=" << mechanism.GetHammerAngle()
                      << " tr=" << mechanism.GetTriggerAngle()
                      << " sear=" << mechanism.GetSearAngle() << '\n';
        }
    }
    printEvents();
    if (mechanism.GetHammerState() != RealtimeHammerState::Cocked)
    {
        std::cerr << "Hammer did not cock in realtime mode\n";
        return 1;
    }
    std::cout << "  hammer cocked: angle=" << mechanism.GetHammerAngle() << " rad\n\n";

    for (int step = 0; step < static_cast<int>(settleBeforePull * design.sampleRate); ++step)
    {
        mechanism.Advance(advanceDelta);
    }
    if (settleBeforePull > 0.0f)
    {
        std::cout << "  after " << settleBeforePull << " s idle: hammer="
                  << ToString(mechanism.GetHammerState())
                  << ", angle=" << mechanism.GetHammerAngle()
                  << ", trigger=" << mechanism.GetTriggerAngle()
                  << ", sear=" << mechanism.GetSearAngle()
                  << ", pin=" << ToString(mechanism.GetPinState()) << "\n\n";
        printEvents();
    }

    if (!mechanism.PullTrigger())
    {
        std::cerr << "PullTrigger rejected from Idle\n";
        return 1;
    }
    bool triggerReleased = false;
    bool secondPullIssued = false;
    double earlyReleaseTime = 0.0;
    float maxPinOffset = 0.0f;
    float maxPinVelocity = 0.0f;
    for (int step = 0; step < design.sampleRate * 4; ++step)
    {
        mechanism.Advance(advanceDelta);
        if (traceLink && step % 24 == 0)
        {
            std::cout << "  TRACE t=" << mechanism.GetTimeSeconds()
                      << " h=" << mechanism.GetHammerAngle()
                      << " tr=" << mechanism.GetTriggerAngle()
                      << " sear=" << mechanism.GetSearAngle() << '\n';
        }
        if (earlyReleaseSteps >= 0 && step + 1 == earlyReleaseSteps && !triggerReleased)
        {
            triggerReleased = mechanism.ReleaseTrigger();
            earlyReleaseTime = mechanism.GetTimeSeconds();
            if (pullAgainAfterAbort)
            {
                triggerReleased = false;
            }
        }
        if (pullAgainAfterAbort && earlyReleaseSteps >= 0 && !secondPullIssued
            && mechanism.GetTimeSeconds() >= earlyReleaseTime + pullAgainDelay
            && mechanism.GetTriggerState() == RealtimeTriggerState::Idle
            && mechanism.GetHammerState() == RealtimeHammerState::Cocked)
        {
            if (mechanism.PullTrigger())
            {
                secondPullIssued = true;
                triggerReleased = false;
            }
        }
        maxPinOffset = std::max(maxPinOffset, mechanism.GetPinOffset());
        maxPinVelocity = std::max(maxPinVelocity, mechanism.GetPinVelocity());
        if (!triggerReleased && mechanism.HasEvent(RealtimeMechanismEventType::PrimerStruck))
        {
            triggerReleased = mechanism.ReleaseTrigger();
        }
        const bool settled = mechanism.GetHammerState() == RealtimeHammerState::Struck
            && mechanism.GetPinState() == RealtimePinState::Rest
            && mechanism.GetTriggerState() == RealtimeTriggerState::Idle;
        if (settled && triggerReleased)
        {
            break;
        }
    }
    printEvents();

    std::cout << "\n  final: hammer=" << ToString(mechanism.GetHammerState())
              << ", trigger=" << ToString(mechanism.GetTriggerState())
              << ", pin=" << ToString(mechanism.GetPinState())
              << ", pinOffset=" << mechanism.GetPinOffset()
              << ", pinVelocity=" << mechanism.GetPinVelocity()
              << ", maxPinOffset=" << maxPinOffset
              << ", maxPinVelocity=" << maxPinVelocity
              << ", hammerAngle=" << mechanism.GetHammerAngle()
              << ", triggerAngle=" << mechanism.GetTriggerAngle()
              << ", searAngle=" << mechanism.GetSearAngle()
              << ", searContactsAdded=" << mechanism.GetSearContactAddedCount()
              << ", searContactsRemoved=" << mechanism.GetSearContactRemovedCount()
              << ", hammerStrikeAngle=" << mechanism.GetHammerStrikeAngle() << '\n';

    const bool complete =
        mechanism.HasEvent(RealtimeMechanismEventType::TriggerBreak)
        && mechanism.HasEvent(RealtimeMechanismEventType::HammerCocked)
        && mechanism.HasEvent(RealtimeMechanismEventType::HammerStruck)
        && mechanism.HasEvent(RealtimeMechanismEventType::PrimerStruck)
        && mechanism.HasEvent(RealtimeMechanismEventType::PinReturned)
        && mechanism.HasEvent(RealtimeMechanismEventType::TriggerReset)
        && mechanism.GetHammerState() == RealtimeHammerState::Struck
        && mechanism.GetPinState() == RealtimePinState::Rest
        && mechanism.GetTriggerState() == RealtimeTriggerState::Idle;
    std::cout << (complete ? "PASS: realtime Jolt chain completed\n"
                           : "FAIL: realtime chain incomplete\n");
    return complete ? 0 : 1;
}
