#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "modules/RealtimeFireMechanism.hpp"

namespace
{

using namespace gunforge;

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

bool Near(const double a, const double b, const double epsilon = 1.0e-3)
{
    return std::abs(a - b) <= epsilon;
}

const RealtimeMechanismEvent* FindEvent(
    const std::vector<RealtimeMechanismEvent>& events,
    const RealtimeMechanismEventType type)
{
    for (const RealtimeMechanismEvent& event : events)
    {
        if (event.type == type)
        {
            return &event;
        }
    }
    return nullptr;
}

struct RealtimeRun
{
    bool initialized = false;
    bool shotCompleted = false;
    RealtimeHammerState hammerState = RealtimeHammerState::Rest;
    RealtimeTriggerState triggerState = RealtimeTriggerState::Idle;
    RealtimePinState pinState = RealtimePinState::Rest;
    float pinOffset = 0.0f;
    float hammerStrikeAngle = 0.0f;
    unsigned int searContactsAdded = 0;
    unsigned int searContactsRemoved = 0;
    double time = 0.0;
    std::vector<RealtimeMechanismEvent> events;
};

RealtimeRun RunRealtimeShot(
    const RealtimeMechanismDesign& design,
    const double frameDelta,
    const bool releaseTriggerAfterPrimer)
{
    RealtimeRun run{};
    RealtimeFireMechanism mechanism(design);
    std::string error;
    if (!mechanism.Initialize(&error) || !mechanism.CockHammer())
    {
        return run;
    }
    run.initialized = true;

    for (int i = 0; i < 10000 && mechanism.GetHammerState() != RealtimeHammerState::Cocked; ++i)
    {
        mechanism.Advance(frameDelta);
    }
    if (mechanism.GetHammerState() != RealtimeHammerState::Cocked
        || !mechanism.PullTrigger())
    {
        return run;
    }

    bool released = false;
    for (int i = 0; i < 10000; ++i)
    {
        mechanism.Advance(frameDelta);
        if (releaseTriggerAfterPrimer && !released
            && mechanism.HasEvent(RealtimeMechanismEventType::PrimerStruck))
        {
            released = mechanism.ReleaseTrigger();
        }
        if (releaseTriggerAfterPrimer)
        {
            if (released
                && mechanism.GetHammerState() == RealtimeHammerState::Struck
                && mechanism.GetPinState() == RealtimePinState::Rest
                && mechanism.GetTriggerState() == RealtimeTriggerState::Idle
                && mechanism.HasEvent(RealtimeMechanismEventType::PinReturned)
                && mechanism.HasEvent(RealtimeMechanismEventType::TriggerReset))
            {
                run.shotCompleted = true;
                break;
            }
        }
        else if (mechanism.GetHammerState() == RealtimeHammerState::Struck
                 && mechanism.GetPinState() == RealtimePinState::Rest
                 && mechanism.GetTriggerState() == RealtimeTriggerState::Held
                 && mechanism.HasEvent(RealtimeMechanismEventType::PrimerStruck))
        {
            run.shotCompleted = true;
            break;
        }
    }
    run.hammerState = mechanism.GetHammerState();
    run.triggerState = mechanism.GetTriggerState();
    run.pinState = mechanism.GetPinState();
    run.pinOffset = mechanism.GetPinOffset();
    run.hammerStrikeAngle = mechanism.GetHammerStrikeAngle();
    run.searContactsAdded = mechanism.GetSearContactAddedCount();
    run.searContactsRemoved = mechanism.GetSearContactRemovedCount();
    run.time = mechanism.GetTimeSeconds();
    run.events = mechanism.GetEvents();
    return run;
}

} // namespace

int main()
{
    int failures = 0;
    const RealtimeMechanismDesign design{};

    RealtimeFireMechanism mechanism(design);
    std::string error;
    failures += Expect(mechanism.Initialize(&error) && mechanism.IsInitialized(),
        "realtime mechanism initializes one shared Jolt world");
    failures += Expect(mechanism.GetHammerState() == RealtimeHammerState::Rest
                           && mechanism.GetTriggerState() == RealtimeTriggerState::Idle
                           && mechanism.GetPinState() == RealtimePinState::Rest
                           && Near(mechanism.GetPinOffset(), 0.0, 0.0001),
        "realtime mechanism starts with hammer Rest, trigger Idle, pin at rest");
    failures += Expect(mechanism.GetHammerContactAngle() < design.hammer.cockedAngle
                           && mechanism.GetHammerContactAngle() > design.hammer.restAngle,
        "hammer-to-pin contact angle is found from the actual proxy geometry");
    std::cout << "  contact angle=" << mechanism.GetHammerContactAngle() << " rad\n";
    failures += Expect(mechanism.PullTrigger(), "fresh trigger Idle accepts PullTrigger");
    mechanism.Reset();

    failures += Expect(mechanism.CockHammer() && mechanism.GetHammerState() == RealtimeHammerState::Cocking,
        "CockHammer starts realtime hinge cocking");
    for (int i = 0; i < design.sampleRate * 4
         && mechanism.GetHammerState() != RealtimeHammerState::Cocked; ++i)
    {
        mechanism.Advance(1.0 / design.sampleRate);
    }
    failures += Expect(mechanism.GetHammerState() == RealtimeHammerState::Cocked
                           && mechanism.HasEvent(RealtimeMechanismEventType::HammerCocked)
                           && std::abs(mechanism.GetHammerAngle() - design.hammer.cockedAngle) <= 0.05f,
        "realtime hammer reaches and holds the cocked angle");
    failures += Expect(!mechanism.CockHammer() && mechanism.PullTrigger(),
        "Cocked hammer rejects CockHammer while Idle trigger accepts PullTrigger");
    mechanism.Advance(1.0 / design.sampleRate);
    failures += Expect(mechanism.GetTriggerState() == RealtimeTriggerState::Pulling
                           && mechanism.GetHammerState() == RealtimeHammerState::Cocked,
        "first trigger step is pretravel and leaves hammer Cocked");

    const RealtimeRun run = RunRealtimeShot(design, 1.0 / 240.0, true);
    failures += Expect(run.initialized && run.shotCompleted
                           && run.hammerState == RealtimeHammerState::Struck
                           && run.pinState == RealtimePinState::Rest
                           && run.triggerState == RealtimeTriggerState::Idle,
        "realtime shot completes hammer, pin and trigger return states");
    const RealtimeMechanismEvent* triggerBreak =
        FindEvent(run.events, RealtimeMechanismEventType::TriggerBreak);
    const RealtimeMechanismEvent* triggerPulled =
        FindEvent(run.events, RealtimeMechanismEventType::TriggerPulled);
    const RealtimeMechanismEvent* hammerStruck =
        FindEvent(run.events, RealtimeMechanismEventType::HammerStruck);
    const RealtimeMechanismEvent* primerStruck =
        FindEvent(run.events, RealtimeMechanismEventType::PrimerStruck);
    const RealtimeMechanismEvent* pinReturned =
        FindEvent(run.events, RealtimeMechanismEventType::PinReturned);
    const RealtimeMechanismEvent* triggerReset =
        FindEvent(run.events, RealtimeMechanismEventType::TriggerReset);
    failures += Expect(triggerBreak != nullptr && triggerPulled != nullptr
                           && hammerStruck != nullptr && primerStruck != nullptr
                           && pinReturned != nullptr && triggerReset != nullptr,
        "realtime chain emits Break, Pulled, HammerStruck, PrimerStruck, PinReturned, TriggerReset");
    if (triggerBreak == nullptr || triggerPulled == nullptr || hammerStruck == nullptr
        || primerStruck == nullptr || pinReturned == nullptr || triggerReset == nullptr)
    {
        return 1;
    }
    failures += Expect(triggerBreak->timeSeconds < hammerStruck->timeSeconds
                           && hammerStruck->timeSeconds < primerStruck->timeSeconds
                           && primerStruck->timeSeconds < pinReturned->timeSeconds
                           && primerStruck->timeSeconds < triggerReset->timeSeconds
                           && triggerBreak->timeSeconds < triggerPulled->timeSeconds,
        "realtime events preserve the trigger -> hammer -> primer -> pin-return order");
    std::cout << "  realtime chain: break=" << triggerBreak->timeSeconds
              << " s, hammer=" << hammerStruck->timeSeconds
              << " s, primer=" << primerStruck->timeSeconds
              << " s, pinReturned=" << pinReturned->timeSeconds
              << " s, triggerReset=" << triggerReset->timeSeconds << " s\n";
    failures += Expect(hammerStruck->value < 0.0f && primerStruck->value > 0.5f
                           && triggerBreak->value < 0.0f,
        "realtime events carry physically directed impact velocities");
    failures += Expect(std::abs(run.pinOffset) <= 0.005f,
        "realtime pin returns to its rest offset after primer strike");

    const RealtimeRun coarse = RunRealtimeShot(design, 1.0 / 30.0, true);
    failures += Expect(coarse.shotCompleted && coarse.events.size() == run.events.size(),
        "30 Hz frame callers complete the same realtime chain");
    if (coarse.shotCompleted && coarse.events.size() == run.events.size())
    {
        bool sameTimes = true;
        const double coarseBreak = coarse.events[1].timeSeconds;
        const double fineBreak = run.events[1].timeSeconds;
        for (std::size_t i = 1; i < run.events.size(); ++i)
        {
            // Physics-driven events stay on fixed-step times. TriggerReset is
            // scheduled by the test's frame-boundary ReleaseTrigger call, so
            // it may differ by up to one coarse frame.
            const double tolerance =
                run.events[i].type == RealtimeMechanismEventType::TriggerReset
                    ? 0.04
                    : 0.002;
            // The helper issues commands at frame boundaries, so the amount
            // of idle hold before PullTrigger can differ between 30 Hz and
            // 240 Hz callers. Compare offsets from TriggerBreak (which is
            // generated inside the fixed solver) instead of absolute times.
            const double coarseRelative =
                coarse.events[i].timeSeconds - coarseBreak;
            const double fineRelative = run.events[i].timeSeconds - fineBreak;
            sameTimes = sameTimes && coarse.events[i].type == run.events[i].type
                && Near(coarseRelative, fineRelative, tolerance);
            if (coarse.events[i].type != run.events[i].type
                || !Near(coarseRelative, fineRelative, tolerance))
            {
                std::cout << "  coarse/fine mismatch at " << i << ": "
                          << ToString(coarse.events[i].type) << " "
                          << coarseRelative << " vs "
                          << ToString(run.events[i].type) << " "
                          << fineRelative << '\n';
            }
        }
        failures += Expect(sameTimes,
            "realtime physics events stay on fixed-step times across caller frame deltas");
    }

    const RealtimeRun held = RunRealtimeShot(design, 1.0 / 240.0, false);
    failures += Expect(held.shotCompleted && held.triggerState == RealtimeTriggerState::Held
                           && FindEvent(held.events, RealtimeMechanismEventType::TriggerReset) == nullptr
                           && FindEvent(held.events, RealtimeMechanismEventType::TriggerPulled) != nullptr,
        "holding the physical trigger after PrimerStruck keeps it Held without Reset");

    RealtimeFireMechanism abortMechanism(design);
    failures += Expect(abortMechanism.Initialize(&error) && abortMechanism.CockHammer(),
        "abort-test mechanism initializes and starts cocking");
    for (int i = 0; i < design.sampleRate * 4
         && abortMechanism.GetHammerState() != RealtimeHammerState::Cocked; ++i)
    {
        abortMechanism.Advance(1.0 / design.sampleRate);
    }
    failures += Expect(abortMechanism.PullTrigger()
                           && abortMechanism.GetTriggerState() == RealtimeTriggerState::Pulling,
        "abort-test trigger starts Pulling");
    abortMechanism.Advance(1.0 / design.sampleRate);
    abortMechanism.Advance(1.0 / design.sampleRate);
    failures += Expect(!abortMechanism.HasEvent(RealtimeMechanismEventType::TriggerBreak)
                           && abortMechanism.ReleaseTrigger(),
        "releasing before the break point aborts the pull without firing");
    const std::size_t abortEvents = abortMechanism.GetEvents().size();
    for (int i = 0; i < design.sampleRate * 2
         && abortMechanism.GetTriggerState() != RealtimeTriggerState::Idle; ++i)
    {
        abortMechanism.Advance(1.0 / design.sampleRate);
    }
    failures += Expect(abortMechanism.GetTriggerState() == RealtimeTriggerState::Idle
                           && abortMechanism.GetHammerState() == RealtimeHammerState::Cocked
                           && !abortMechanism.HasEvent(RealtimeMechanismEventType::HammerStruck)
                           && abortMechanism.GetEvents().size() >= abortEvents
                           && abortMechanism.HasEvent(RealtimeMechanismEventType::TriggerReset),
        "released trigger returns Idle by its spring while the hammer stays Cocked");
    failures += Expect(abortMechanism.PullTrigger(), "aborted trigger can be pulled again after Reset");
    abortMechanism.Advance(0.0);
    failures += Expect(abortMechanism.GetTriggerState() == RealtimeTriggerState::Pulling,
        "zero Advance delta does not advance the realtime mechanism");

    RealtimeFireMechanism restMechanism(design);
    failures += Expect(restMechanism.Initialize(&error) && restMechanism.CockHammer(),
        "second realtime mechanism initializes while the first world exists"); // see note below
    restMechanism.Reset();
    failures += Expect(restMechanism.GetHammerState() == RealtimeHammerState::Rest
                           && restMechanism.GetTriggerState() == RealtimeTriggerState::Idle
                           && restMechanism.GetPinState() == RealtimePinState::Rest
                           && restMechanism.GetEvents().empty()
                           && Near(restMechanism.GetTimeSeconds(), 0.0),
        "Reset rebuilds the realtime world at initial states with no events");

    const RealtimeMechanismDesign contactDesign = MakeContactFireMechanismDesign();
    const RealtimeRun contactRun = RunRealtimeShot(contactDesign, 1.0 / 240.0, true);
    const RealtimeMechanismEvent* contactBreak =
        FindEvent(contactRun.events, RealtimeMechanismEventType::TriggerBreak);
    const RealtimeMechanismEvent* contactHammer =
        FindEvent(contactRun.events, RealtimeMechanismEventType::HammerStruck);
    const RealtimeMechanismEvent* contactPrimer =
        FindEvent(contactRun.events, RealtimeMechanismEventType::PrimerStruck);
    const RealtimeMechanismEvent* contactReturn =
        FindEvent(contactRun.events, RealtimeMechanismEventType::PinReturned);
    failures += Expect(contactDesign.useContactConstraints
                           && contactDesign.useSearContactConstraints
                           && contactRun.initialized && contactRun.shotCompleted
                           && contactRun.hammerState == RealtimeHammerState::Struck
                           && contactRun.triggerState == RealtimeTriggerState::Idle
                           && contactRun.pinState == RealtimePinState::Rest
                           && contactBreak != nullptr && contactHammer != nullptr
                           && contactPrimer != nullptr && contactReturn != nullptr
                           && contactRun.searContactsAdded >= 1
                           && contactRun.searContactsRemoved >= 1
                           && std::abs(contactRun.hammerStrikeAngle - 1.5707963f) < 0.10f,
        "short-stroke hammer strikes the axis pin near vertical-up (pi/2), not near horizontal");
    if (contactBreak != nullptr && contactHammer != nullptr
        && contactPrimer != nullptr && contactReturn != nullptr)
    {
        failures += Expect(contactBreak->timeSeconds < contactHammer->timeSeconds
                               && contactHammer->timeSeconds < contactPrimer->timeSeconds
                               && contactPrimer->timeSeconds < contactReturn->timeSeconds,
            "real-contact events preserve hammer-before-primer-before-pin-return order");
        std::cout << "  contact chain: break=" << contactBreak->timeSeconds
                  << " s, hammer=" << contactHammer->timeSeconds
                  << " s, primer=" << contactPrimer->timeSeconds
                  << " s, pinReturned=" << contactReturn->timeSeconds << " s\n";
    }

    RealtimeMechanismDesign linkDesign = MakeContactFireMechanismDesign();
    linkDesign.useSearLinkConstraint = true;
    const RealtimeRun linkRun = RunRealtimeShot(linkDesign, 1.0 / 240.0, true);
    const RealtimeMechanismEvent* linkBreak =
        FindEvent(linkRun.events, RealtimeMechanismEventType::TriggerBreak);
    const RealtimeMechanismEvent* linkHammer =
        FindEvent(linkRun.events, RealtimeMechanismEventType::HammerStruck);
    const RealtimeMechanismEvent* linkPrimer =
        FindEvent(linkRun.events, RealtimeMechanismEventType::PrimerStruck);
    const RealtimeMechanismEvent* linkReturn =
        FindEvent(linkRun.events, RealtimeMechanismEventType::PinReturned);
    failures += Expect(linkDesign.useSearContactConstraints
                           && Near(linkDesign.triggerSearLinkRadius, -0.20)
                           && Near(linkDesign.searLinkRadius, 0.14)
                           && linkRun.initialized && linkRun.shotCompleted
                           && linkRun.hammerState == RealtimeHammerState::Struck
                           && linkRun.triggerState == RealtimeTriggerState::Idle
                           && linkRun.pinState == RealtimePinState::Rest
                           && linkBreak != nullptr && linkHammer != nullptr
                           && linkPrimer != nullptr && linkReturn != nullptr
                           && linkRun.searContactsAdded >= 1
                           && linkRun.searContactsRemoved >= 1
                           && std::abs(linkRun.hammerStrikeAngle - 1.5707963f) < 0.12f,
        "new-pivot trigger/sear rigid-link four-bar completes the short-stroke axis shot");
    if (linkBreak != nullptr && linkHammer != nullptr
        && linkPrimer != nullptr && linkReturn != nullptr)
    {
        std::cout << "  link four-bar chain: break=" << linkBreak->timeSeconds
                  << " s, hammer=" << linkHammer->timeSeconds
                  << " s, primer=" << linkPrimer->timeSeconds
                  << " s, pinReturned=" << linkReturn->timeSeconds << " s\n";
    }

    RealtimeFireMechanism linkAbort(linkDesign);
    bool linkAbortOk = linkAbort.Initialize(&error) && linkAbort.CockHammer();
    for (int i = 0; i < linkDesign.sampleRate * 2
         && linkAbort.GetHammerState() != RealtimeHammerState::Cocked; ++i)
    {
        linkAbort.Advance(1.0 / linkDesign.sampleRate);
    }
    linkAbortOk = linkAbortOk && linkAbort.GetHammerState() == RealtimeHammerState::Cocked
        && linkAbort.PullTrigger();
    linkAbort.Advance(1.0 / linkDesign.sampleRate);
    linkAbort.Advance(1.0 / linkDesign.sampleRate);
    const bool linkEarlyReleased = linkAbort.ReleaseTrigger();
    for (int i = 0; i < linkDesign.sampleRate * 2; ++i)
    {
        linkAbort.Advance(1.0 / linkDesign.sampleRate);
    }
    failures += Expect(linkAbortOk && linkEarlyReleased
                           && linkAbort.HasEvent(RealtimeMechanismEventType::TriggerReset)
                           && !linkAbort.HasEvent(RealtimeMechanismEventType::TriggerBreak)
                           && !linkAbort.HasEvent(RealtimeMechanismEventType::HammerStruck)
                           && linkAbort.GetTriggerState() == RealtimeTriggerState::Idle
                           && linkAbort.GetHammerState() == RealtimeHammerState::Cocked
                           && linkAbort.GetPinState() == RealtimePinState::Rest
                           && Near(linkAbort.GetTriggerAngle(), linkDesign.trigger.restAngle, 0.03f)
                           && Near(linkAbort.GetSearAngle(), linkDesign.searRestAngle, 0.03f)
                           && Near(linkAbort.GetHammerAngle(), linkDesign.hammer.cockedAngle, 0.12f)
                           && linkAbort.GetHammerAngle() >= linkDesign.hammer.cockedAngle,
        "linked four-bar early abort returns both cranks to rest and recocks the hammer");

    const bool linkRepullOk = linkAbort.PullTrigger();
    bool linkRepullReleased = false;
    for (int i = 0; i < linkDesign.sampleRate * 2; ++i)
    {
        linkAbort.Advance(1.0 / linkDesign.sampleRate);
        if (!linkRepullReleased
            && linkAbort.HasEvent(RealtimeMechanismEventType::PrimerStruck))
        {
            linkRepullReleased = linkAbort.ReleaseTrigger();
        }
        if (linkRepullReleased
            && linkAbort.GetHammerState() == RealtimeHammerState::Struck
            && linkAbort.GetPinState() == RealtimePinState::Rest
            && linkAbort.GetTriggerState() == RealtimeTriggerState::Idle
            && linkAbort.HasEvent(RealtimeMechanismEventType::TriggerReset))
        {
            break;
        }
    }
    std::cout << "  link repull: accepted=" << linkRepullOk
              << " released=" << linkRepullReleased
              << " hammer=" << ToString(linkAbort.GetHammerState())
              << " trigger=" << ToString(linkAbort.GetTriggerState())
              << " pin=" << ToString(linkAbort.GetPinState())
              << " hammerAngle=" << linkAbort.GetHammerAngle()
              << " triggerAngle=" << linkAbort.GetTriggerAngle()
              << " searAngle=" << linkAbort.GetSearAngle()
              << " break=" << linkAbort.HasEvent(RealtimeMechanismEventType::TriggerBreak)
              << " primer=" << linkAbort.HasEvent(RealtimeMechanismEventType::PrimerStruck)
              << " strikeAngle=" << linkAbort.GetHammerStrikeAngle() << '\n';
    failures += Expect(linkRepullOk && linkRepullReleased
                           && linkAbort.GetHammerState() == RealtimeHammerState::Struck
                           && linkAbort.GetPinState() == RealtimePinState::Rest
                           && linkAbort.GetTriggerState() == RealtimeTriggerState::Idle
                           && linkAbort.HasEvent(RealtimeMechanismEventType::TriggerBreak)
                           && linkAbort.HasEvent(RealtimeMechanismEventType::PrimerStruck)
                           && std::abs(linkAbort.GetHammerStrikeAngle() - 1.5707963f) < 0.12f,
        "linked four-bar fires normally on the pull after an early abort");

    RealtimeFireMechanism latchMechanism(MakeContactFireMechanismDesign());
    bool latchOk = latchMechanism.Initialize(&error) && latchMechanism.CockHammer();
    for (int i = 0; i < latchMechanism.GetDesign().sampleRate * 2
         && latchMechanism.GetHammerState() != RealtimeHammerState::Cocked; ++i)
    {
        latchMechanism.Advance(1.0 / latchMechanism.GetDesign().sampleRate);
    }
    const float latchAngle = latchMechanism.GetHammerAngle();
    for (int i = 0; i < latchMechanism.GetDesign().sampleRate / 2; ++i)
    {
        latchMechanism.Advance(1.0 / latchMechanism.GetDesign().sampleRate);
    }
    failures += Expect(latchOk
                           && latchMechanism.GetHammerState() == RealtimeHammerState::Cocked
                           && latchMechanism.GetPinState() == RealtimePinState::Rest
                           && latchMechanism.GetHammerAngle() > latchAngle - 0.10f
                           && !latchMechanism.HasEvent(RealtimeMechanismEventType::HammerStruck),
        "sear contact holds a Cocked hammer against the mainspring during idle");

    RealtimeFireMechanism searAbort(MakeContactFireMechanismDesign());
    bool searAbortOk = searAbort.Initialize(&error) && searAbort.CockHammer();
    for (int i = 0; i < searAbort.GetDesign().sampleRate * 2
         && searAbort.GetHammerState() != RealtimeHammerState::Cocked; ++i)
    {
        searAbort.Advance(1.0 / searAbort.GetDesign().sampleRate);
    }
    searAbortOk = searAbortOk && searAbort.GetHammerState() == RealtimeHammerState::Cocked
        && searAbort.PullTrigger();
    searAbort.Advance(1.0 / searAbort.GetDesign().sampleRate);
    searAbort.Advance(1.0 / searAbort.GetDesign().sampleRate);
    const bool searReleasedEarly = searAbort.ReleaseTrigger();
    for (int i = 0; i < searAbort.GetDesign().sampleRate * 2
         && searAbort.GetTriggerState() != RealtimeTriggerState::Idle; ++i)
    {
        searAbort.Advance(1.0 / searAbort.GetDesign().sampleRate);
    }
    failures += Expect(searAbortOk && searReleasedEarly
                           && searAbort.GetTriggerState() == RealtimeTriggerState::Idle
                           && searAbort.GetHammerState() == RealtimeHammerState::Cocked
                           && !searAbort.HasEvent(RealtimeMechanismEventType::TriggerBreak)
                           && !searAbort.HasEvent(RealtimeMechanismEventType::HammerStruck),
        "sear latch holds a Cocked hammer when the trigger is released before Break");

    RealtimeMechanismDesign bad = design;
    bad.sampleRate = 10;
    RealtimeFireMechanism badMechanism(bad);
    failures += Expect(!badMechanism.Initialize(&error) && !error.empty(),
        "realtime mechanism rejects an invalid sample rate");
    bad = design;
    bad.triggerFingerTorque = 0.0f;
    RealtimeFireMechanism badTorque(bad);
    failures += Expect(!badTorque.Initialize(&error) && !error.empty(),
        "realtime mechanism rejects zero trigger torque");
    bad = design;
    bad.pinTravel = 0.0f;
    RealtimeFireMechanism badPin(bad);
    failures += Expect(!badPin.Initialize(&error) && !error.empty(),
        "realtime mechanism rejects zero firing-pin travel");

    return failures == 0 ? 0 : 1;
}
