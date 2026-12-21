#include <cmath>
#include <iostream>
#include <string>

#include "modules/HammerAssembly.hpp"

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

bool Near(const double a, const double b, const double epsilon = 1.0e-4)
{
    return std::abs(a - b) <= epsilon;
}

int RunToStruck(HammerAssembly& assembly, const double deltaSeconds, double& outHostTime)
{
    for (int step = 0; step < 10000; ++step)
    {
        if (assembly.GetState() == HammerAssemblyState::Cocked)
        {
            if (Expect(assembly.Release(), "assembly releases from Cocked") != 0)
            {
                return 1;
            }
            continue;
        }
        if (assembly.GetState() == HammerAssemblyState::Struck
            || assembly.GetState() == HammerAssemblyState::MissedNoContact)
        {
            outHostTime = assembly.GetHostTimeSeconds();
            return 0;
        }
        if (assembly.GetState() == HammerAssemblyState::Rest)
        {
            if (Expect(assembly.Cock(), "assembly can start cocking from Rest") != 0)
            {
                return 1;
            }
            continue;
        }
        assembly.Advance(deltaSeconds);
    }
    return Expect(false, "assembly reaches a terminal state in bounded time");
}

} // namespace

int main()
{
    int failures = 0;
    const HammerDesign design{};
    const auto package = BakeHammerBehavior(design);
    failures += Expect(package.has_value(), "default hammer package bakes for assembly test");
    if (!package)
    {
        return 1;
    }

    const HammerEvent* bakedCocked = package->FindEvent(HammerEventType::Cocked);
    const HammerEvent* bakedReleased = package->FindEvent(HammerEventType::Released);
    const HammerEvent* bakedRestImpact = package->FindEvent(HammerEventType::RestImpact);
    failures += Expect(
        bakedCocked != nullptr && bakedReleased != nullptr && bakedRestImpact != nullptr,
        "assembly test package has the expected lifecycle events");
    if (bakedCocked == nullptr || bakedReleased == nullptr || bakedRestImpact == nullptr)
    {
        return 1;
    }

    const CollisionBox firingPin = DefaultHammerFiringPinProbe();
    HammerAssembly assembly(*package, firingPin);
    failures += Expect(assembly.IsValid(), "assembly runtime accepts the hammer package");
    failures += Expect(assembly.GetState() == HammerAssemblyState::Rest,
        "assembly runtime starts at Rest");
    failures += Expect(assembly.GetEvents().empty(),
        "assembly runtime starts without events");

    assembly.Advance(1.0);
    failures += Expect(assembly.GetState() == HammerAssemblyState::Rest
                           && Near(assembly.GetHostTimeSeconds(), 0.0),
        "Rest does not advance by itself");
    failures += Expect(!assembly.Release(), "Release is rejected while Rest");
    failures += Expect(assembly.Cock(), "Cock command moves Rest into Cocking");
    failures += Expect(assembly.GetState() == HammerAssemblyState::Cocking,
        "assembly reports Cocking after the Cock command");
    failures += Expect(!assembly.Cock(), "Cock is rejected while Cocking");
    failures += Expect(!assembly.Release(), "Release is rejected while Cocking");

    // One large call intentionally spans the entire Cocking segment: the
    // runtime must clamp exactly to the baked Cocked event time and then hold.
    assembly.Advance(1.0);
    failures += Expect(assembly.GetState() == HammerAssemblyState::Cocked,
        "Cocking completes at the baked Cocked event and stops there");
    failures += Expect(Near(assembly.GetHostTimeSeconds(), bakedCocked->timeSeconds),
        "Cocking advances the host clock to the baked Cocked time");
    failures += Expect(Near(assembly.GetCycleTimeSeconds(), bakedCocked->timeSeconds),
        "Cocked state uses the baked Cocked cycle time");
    failures += Expect(assembly.GetEvents().size() == 1
                           && assembly.GetEvents().back().type
                               == HammerAssemblyEventType::Cocked,
        "Cocking emits exactly one Cocked event");
    const HammerPlaybackPose cockedPose = assembly.GetPose();
    const double hostAtCock = assembly.GetHostTimeSeconds();

    // Cocked is commandable hold, not an animation that auto-releases.
    assembly.Advance(100.0);
    failures += Expect(assembly.GetState() == HammerAssemblyState::Cocked
                           && Near(assembly.GetHostTimeSeconds(), hostAtCock)
                           && assembly.GetEvents().size() == 1
                           && Near(assembly.GetPose().angle, cockedPose.angle, 1.0e-6),
        "Cocked holds indefinitely until an explicit Release command");

    failures += Expect(assembly.Release(), "Release moves Cocked into Falling");
    failures += Expect(assembly.GetState() == HammerAssemblyState::Falling,
        "assembly reports Falling after Release");
    failures += Expect(Near(assembly.GetHostTimeSeconds(), hostAtCock),
        "Release itself does not consume host time");
    failures += Expect(Near(assembly.GetCycleTimeSeconds(), bakedReleased->timeSeconds),
        "Release jumps the module clock to the baked Released time");
    failures += Expect(assembly.GetEvents().size() == 2
                           && assembly.GetEvents().back().type
                               == HammerAssemblyEventType::Released,
        "Release emits the Released assembly event");
    failures += Expect(assembly.GetPlannedStrikeCycleTime().has_value(),
        "Release precomputes a firing-pin proxy contact time");

    if (!assembly.GetPlannedStrikeCycleTime())
    {
        return 1;
    }
    const double plannedStrike = *assembly.GetPlannedStrikeCycleTime();
    failures += Expect(plannedStrike >= bakedReleased->timeSeconds
                           && plannedStrike <= bakedRestImpact->timeSeconds,
        "planned proxy contact lies inside the baked falling segment");
    failures += Expect(plannedStrike < bakedRestImpact->timeSeconds - 0.005,
        "external firing pin intercepts the hammer before the isolated rest stop");

    // One very large Advance call should stop exactly at the first proxy
    // contact, not run through to the baked RestImpact or Settled event.
    assembly.Advance(10.0);
    failures += Expect(assembly.GetState() == HammerAssemblyState::Struck,
        "proxy contact transitions Falling to Struck");
    failures += Expect(assembly.GetEvents().size() == 3
                           && assembly.GetEvents().back().type
                               == HammerAssemblyEventType::FiringPinStruck,
        "first proxy contact emits exactly one FiringPinStruck event");
    const HammerAssemblyEvent struckEvent = assembly.GetEvents().back();
    failures += Expect(Near(struckEvent.cycleTimeSeconds, plannedStrike, 1.0e-5),
        "FiringPinStruck uses the precomputed cycle time");
    failures += Expect(Near(struckEvent.hostTimeSeconds,
                            hostAtCock + (plannedStrike - bakedReleased->timeSeconds), 1.0e-4),
        "FiringPinStruck host time is the clamped runtime timeline");
    failures += Expect(Near(assembly.GetPose().timeSeconds, plannedStrike, 1.0e-5),
        "Struck pose is frozen at the proxy contact time");
    const CollisionBox& struckHead = assembly.GetPose().collisionBoxes[
        static_cast<std::size_t>(HammerProxyIndex::Head)];
    failures += Expect(CollisionBoxesOverlap(struckHead, firingPin),
        "Struck pose really overlaps the external firing-pin proxy");
    failures += Expect(struckEvent.angularVelocity < -0.5f,
        "FiringPinStruck event carries a negative incoming angular velocity");

    // Terminal state: keep holding the contact pose without repeating events.
    const HammerPlaybackPose poseAtStrike = assembly.GetPose();
    const double hostAtStrike = assembly.GetHostTimeSeconds();
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == HammerAssemblyState::Struck
                           && assembly.GetEvents().size() == 3
                           && Near(assembly.GetHostTimeSeconds(), hostAtStrike)
                           && Near(assembly.GetPose().timeSeconds, poseAtStrike.timeSeconds, 1.0e-6),
        "Struck is terminal and holds the contact pose");

    // Reset enables a fresh shot; coarse and fine caller step sizes clamp to
    // the same event times because transitions are solved, not quantized.
    failures += Expect(assembly.Cock() == false,
        "a terminal shot must be Reset before Cock is accepted");
    assembly.Reset();
    failures += Expect(assembly.GetState() == HammerAssemblyState::Rest
                           && assembly.GetEvents().empty()
                           && Near(assembly.GetHostTimeSeconds(), 0.0)
                           && Near(assembly.GetPose().timeSeconds, 0.0),
        "Reset restores Rest, clears events, and rewinds both clocks");
    failures += Expect(assembly.Cock(), "Reset assembly can be cocked again");

    double coarseHostTime = 0.0;
    RunToStruck(assembly, 1.0 / 30.0, coarseHostTime);
    if (assembly.GetState() != HammerAssemblyState::Struck)
    {
        std::cerr << "  30 Hz diagnostic: state=" << ToString(assembly.GetState())
                  << " host=" << assembly.GetHostTimeSeconds()
                  << " cycle=" << assembly.GetCycleTimeSeconds()
                  << " planned=" << (assembly.GetPlannedStrikeCycleTime()
                                         ? *assembly.GetPlannedStrikeCycleTime()
                                         : -1.0)
                  << '\n';
        for (const HammerAssemblyEvent& event : assembly.GetEvents())
        {
            std::cerr << "    " << ToString(event.type) << " host="
                      << event.hostTimeSeconds << " cycle=" << event.cycleTimeSeconds << '\n';
        }
    }
    failures += Expect(assembly.GetState() == HammerAssemblyState::Struck,
        "a 30 Hz caller reaches Struck");
    const HammerAssemblyEvent coarseEvent = assembly.GetEvents().back();
    failures += Expect(Near(coarseEvent.cycleTimeSeconds, plannedStrike, 1.0e-5)
                           && Near(coarseHostTime,
                                   hostAtCock + (plannedStrike - bakedReleased->timeSeconds),
                                   1.0e-4),
        "30 Hz caller events match the large-step contact result");

    assembly.Reset();
    failures += Expect(assembly.Cock(), "assembly starts a second independent shot");
    double fineHostTime = 0.0;
    RunToStruck(assembly, 1.0 / 240.0, fineHostTime);
    failures += Expect(assembly.GetState() == HammerAssemblyState::Struck,
        "a 240 Hz caller reaches Struck");
    const HammerAssemblyEvent fineEvent = assembly.GetEvents().back();
    failures += Expect(Near(fineEvent.cycleTimeSeconds, coarseEvent.cycleTimeSeconds, 1.0e-5)
                           && Near(fineEvent.hostTimeSeconds, coarseEvent.hostTimeSeconds, 1.0e-4),
        "contact timing is independent of caller frame rate");

    // Neighbour proxy out of reach: the module must report a miss rather than
    // fake a firing-pin contact from the baked rest-stop event.
    CollisionBox unreachablePin = firingPin;
    unreachablePin.centerX += 5.0f;
    HammerAssembly missedAssembly(*package, unreachablePin);
    failures += Expect(missedAssembly.IsValid(), "assembly runtime accepts an out-of-reach pin");
    failures += Expect(missedAssembly.Cock(), "out-of-reach assembly cocks");
    missedAssembly.Advance(1.0);
    failures += Expect(missedAssembly.GetState() == HammerAssemblyState::Cocked,
        "out-of-reach assembly reaches Cocked");
    failures += Expect(missedAssembly.Release(), "out-of-reach assembly releases");
    failures += Expect(!missedAssembly.GetPlannedStrikeCycleTime().has_value(),
        "no proxy contact is planned when the firing pin is out of reach");
    missedAssembly.Advance(10.0);
    failures += Expect(missedAssembly.GetState() == HammerAssemblyState::MissedNoContact,
        "no proxy contact before RestImpact ends in MissedNoContact");
    failures += Expect(missedAssembly.GetEvents().size() == 3
                           && missedAssembly.GetEvents().back().type
                               == HammerAssemblyEventType::FiringPinMissed,
        "missed contact emits FiringPinMissed, not FiringPinStruck");
    failures += Expect(Near(missedAssembly.GetCycleTimeSeconds(),
                            bakedRestImpact->timeSeconds, 1.0e-5),
        "missed shot reaches the baked RestImpact time");
    missedAssembly.Reset();
    failures += Expect(missedAssembly.GetState() == HammerAssemblyState::Rest
                           && missedAssembly.GetEvents().empty(),
        "a missed shot can be Reset");

    // A proxy overlapping the cocked hammer is an immediate interference:
    // contact is reported at release time without waiting for a fall step.
    CollisionBox coveringPin = firingPin;
    coveringPin.halfX = 5.0f;
    coveringPin.halfY = 5.0f;
    coveringPin.halfZ = 5.0f;
    coveringPin.centerX = design.pivotX;
    coveringPin.centerY = design.pivotY;
    HammerAssembly overlappingAssembly(*package, coveringPin);
    failures += Expect(overlappingAssembly.Cock(), "interference assembly cocks");
    overlappingAssembly.Advance(1.0);
    failures += Expect(overlappingAssembly.Release(), "interference assembly releases");
    failures += Expect(overlappingAssembly.GetPlannedStrikeCycleTime().has_value()
                           && Near(*overlappingAssembly.GetPlannedStrikeCycleTime(),
                                   bakedReleased->timeSeconds, 1.0e-5),
        "already-overlapping firing pin plans contact at release time");
    overlappingAssembly.Advance(1.0 / 60.0);
    failures += Expect(overlappingAssembly.GetState() == HammerAssemblyState::Struck
                           && Near(overlappingAssembly.GetCycleTimeSeconds(),
                                   bakedReleased->timeSeconds, 1.0e-5)
                           && overlappingAssembly.GetEvents().size() == 3
                           && overlappingAssembly.GetEvents().back().type
                               == HammerAssemblyEventType::FiringPinStruck,
        "overlapping interference reports FiringPinStruck immediately");

    // An empty package is rejected without dereferencing anything.
    HammerBehaviorPackage emptyPackage{};
    HammerAssembly invalidAssembly(emptyPackage, firingPin);
    failures += Expect(!invalidAssembly.IsValid() && !invalidAssembly.GetInvalidReason().empty(),
        "assembly runtime rejects an invalid/empty package with a reason");
    failures += Expect(!invalidAssembly.Cock() && !invalidAssembly.Release(),
        "invalid assembly rejects commands");
    invalidAssembly.Advance(1.0);
    failures += Expect(invalidAssembly.GetState() == HammerAssemblyState::Rest
                           && invalidAssembly.GetEvents().empty(),
        "invalid assembly remains inert");

    return failures == 0 ? 0 : 1;
}
