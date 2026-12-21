#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <system_error>

#include "modules/BoltGroupAssembly.hpp"
#include "modules/BoltModule.hpp"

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

bool NearBox(const CollisionBox& a, const CollisionBox& b, const double epsilon = 1.0e-4)
{
    return Near(a.centerX, b.centerX, epsilon) && Near(a.centerY, b.centerY, epsilon)
        && Near(a.centerZ, b.centerZ, epsilon) && Near(a.halfX, b.halfX, epsilon)
        && Near(a.halfY, b.halfY, epsilon) && Near(a.halfZ, b.halfZ, epsilon)
        && Near(a.rotationZ, b.rotationZ, epsilon);
}

std::size_t CountOccurrences(const std::string& text, const std::string& needle)
{
    std::size_t count = 0;
    std::size_t position = 0;
    while ((position = text.find(needle, position)) != std::string::npos)
    {
        ++count;
        position += needle.size();
    }
    return count;
}

struct AssemblyRun
{
    std::vector<BoltGroupAssemblyEvent> events;
    BoltGroupState finalState = BoltGroupState::Closed;
    double hostTime = 0.0;
    double boltX = 0.0;
    double pinOffset = 0.0;
};

AssemblyRun RunCommandedBoltCycle(const BoltGroupBehaviorPackage& package, const double step)
{
    AssemblyRun run{};
    BoltGroupAssembly assembly(package);
    if (!assembly.IsValid())
    {
        return run;
    }
    assembly.OpenBolt();
    for (int i = 0; i < 100000 && assembly.GetState() != BoltGroupState::Open; ++i)
    {
        assembly.Advance(step);
    }
    assembly.CloseBolt();
    for (int i = 0; i < 100000 && assembly.GetState() != BoltGroupState::Closed; ++i)
    {
        assembly.Advance(step);
    }
    assembly.StrikeFiringPin();
    for (int i = 0; i < 100000 && assembly.GetState() != BoltGroupState::Closed; ++i)
    {
        assembly.Advance(step);
    }
    run.events = assembly.GetEvents();
    run.finalState = assembly.GetState();
    run.hostTime = assembly.GetHostTimeSeconds();
    run.boltX = assembly.GetPose().boltX;
    run.pinOffset = assembly.GetPose().pinOffset;
    return run;
}

} // namespace

int main()
{
    int failures = 0;
    const BoltGroupDesign design{};

    std::string error = "not cleared";
    const auto package = BakeBoltGroupBehavior(design, &error);
    failures += Expect(package.has_value(), "default bolt group bakes successfully");
    if (!package)
    {
        std::cerr << "  bake error: " << error << '\n';
        return 1;
    }
    failures += Expect(error.empty(), "successful bolt bake clears the error message");
    failures += Expect(package->designHash != 0, "bolt package carries a design hash");
    failures += Expect(package->boltFrames.size() > 50 && package->pinFrames.size() > 10,
        "bolt package contains dense bolt and pin frame tracks");
    failures += Expect(package->primerImpactVelocity > 0.5f,
        "pin reaches the primer stop with positive impact velocity");

    const BoltGroupEvent* opened = package->FindEvent(BoltGroupEventType::Opened);
    const BoltGroupEvent* closed = package->FindEvent(BoltGroupEventType::Closed);
    const BoltGroupEvent* primer = package->FindEvent(BoltGroupEventType::PrimerStruck);
    const BoltGroupEvent* returned = package->FindEvent(BoltGroupEventType::PinReturned);
    failures += Expect(
        opened != nullptr && closed != nullptr && primer != nullptr && returned != nullptr,
        "bolt package contains all four lifecycle events");
    if (opened == nullptr || closed == nullptr || primer == nullptr || returned == nullptr)
    {
        return 1;
    }
    failures += Expect(opened->timeSeconds < closed->timeSeconds
                           && primer->timeSeconds < returned->timeSeconds,
        "bolt and pin track events are ordered");
    failures += Expect(Near(primer->velocity, package->primerImpactVelocity, 1.0e-4),
        "PrimerStruck event carries the baked impact velocity");

    // Deterministic re-bake.
    const auto second = BakeBoltGroupBehavior(design);
    failures += Expect(second.has_value() && second->designHash == package->designHash
                           && second->boltFrames.size() == package->boltFrames.size()
                           && second->pinFrames.size() == package->pinFrames.size(),
        "re-baking the same bolt design reproduces the package shape");
    if (second && second->boltFrames.size() == package->boltFrames.size()
        && second->pinFrames.size() == package->pinFrames.size())
    {
        float maxBoltDelta = 0.0f;
        float maxPinDelta = 0.0f;
        for (std::size_t i = 0; i < package->boltFrames.size(); ++i)
        {
            maxBoltDelta = std::max(
                maxBoltDelta,
                std::abs(package->boltFrames[i].boltX - second->boltFrames[i].boltX));
        }
        for (std::size_t i = 0; i < package->pinFrames.size(); ++i)
        {
            maxPinDelta = std::max(
                maxPinDelta,
                std::abs(package->pinFrames[i].pinOffset - second->pinFrames[i].pinOffset));
        }
        failures += Expect(maxBoltDelta < 0.0005f && maxPinDelta < 0.0005f,
            "re-baking reproduces both bolt and pin tracks");
    }

    // Bolt track structural invariants.
    bool boltTimesIncrease = true;
    bool boltFixedStep = true;
    bool boltPhaseOrder = true;
    bool boltBoxesMatch = true;
    bool boltPinRides = true;
    bool boltPositionsInRange = true;
    int openingFrames = 0;
    int closingFrames = 0;
    float previousTime = -1.0f;
    int previousPhase = -1;
    for (const BoltCycleFrame& frame : package->boltFrames)
    {
        const int phase = static_cast<int>(frame.phase);
        boltPhaseOrder = boltPhaseOrder && phase >= previousPhase;
        previousPhase = phase;
        boltTimesIncrease = boltTimesIncrease && frame.timeSeconds > previousTime;
        if (previousTime >= 0.0f)
        {
            boltFixedStep = boltFixedStep
                && Near(frame.timeSeconds - previousTime, package->fixedDeltaSeconds, 0.0002);
        }
        previousTime = frame.timeSeconds;
        boltPositionsInRange = boltPositionsInRange
            && frame.boltX >= design.openX - 0.02f && frame.boltX <= design.closedX + 0.002f;
        const auto expected = ComputeBoltCycleCollisionBoxes(design, frame.boltX);
        for (int boxIndex = 0; boxIndex < kBoltGroupCollisionBoxCount; ++boxIndex)
        {
            boltBoxesMatch = boltBoxesMatch
                && NearBox(frame.collisionBoxes[static_cast<std::size_t>(boxIndex)],
                           expected[static_cast<std::size_t>(boxIndex)]);
        }
        const CollisionBox& body = frame.collisionBoxes[
            static_cast<std::size_t>(BoltProxyIndex::Body)];
        const CollisionBox& pinAtRest = frame.collisionBoxes[
            static_cast<std::size_t>(BoltProxyIndex::PinAtRest)];
        boltPinRides = boltPinRides
            && Near(pinAtRest.centerX - body.centerX, design.pinRestLocalX, 0.0003);
        if (frame.phase == BoltCyclePhase::Opening)
        {
            ++openingFrames;
        }
        else
        {
            ++closingFrames;
        }
    }
    failures += Expect(boltTimesIncrease && boltFixedStep,
        "bolt track timestamps advance by the fixed step");
    failures += Expect(boltPhaseOrder && openingFrames > 0 && closingFrames > 0,
        "bolt track runs Opening before Closing");
    failures += Expect(boltPositionsInRange, "bolt track stays within its travel");
    failures += Expect(boltBoxesMatch, "bolt-track collision boxes match the proxy formula");
    failures += Expect(boltPinRides, "firing-pin rest proxy rides with the bolt body proxy");
    const BoltCycleFrame& firstBoltFrame = package->boltFrames.front();
    const BoltCycleFrame& lastBoltFrame = package->boltFrames.back();
    failures += Expect(Near(firstBoltFrame.boltX, design.closedX, 0.0001)
                           && firstBoltFrame.phase == BoltCyclePhase::Opening
                           && Near(lastBoltFrame.boltX, design.closedX, 0.02)
                           && lastBoltFrame.phase == BoltCyclePhase::Closing,
        "bolt track starts closed and returns closed");
    const auto openedFrame = std::min_element(
        package->boltFrames.begin(), package->boltFrames.end(),
        [](const BoltCycleFrame& a, const BoltCycleFrame& b) { return a.boltX < b.boltX; });
    failures += Expect(openedFrame != package->boltFrames.end()
                           && Near(openedFrame->boltX, design.openX, 0.02),
        "bolt track reaches the configured open position");

    // Pin track structural invariants.
    bool pinTimesIncrease = true;
    bool pinFixedStep = true;
    bool pinPhaseOrder = true;
    bool pinBoxesMatch = true;
    bool pinOffsetsInRange = true;
    int drivingFrames = 0;
    int returningFrames = 0;
    float maxPinOffset = 0.0f;
    previousTime = -1.0f;
    previousPhase = -1;
    for (const PinStrikeFrame& frame : package->pinFrames)
    {
        const int phase = static_cast<int>(frame.phase);
        pinPhaseOrder = pinPhaseOrder && phase >= previousPhase;
        previousPhase = phase;
        pinTimesIncrease = pinTimesIncrease && frame.timeSeconds > previousTime;
        if (previousTime >= 0.0f)
        {
            pinFixedStep = pinFixedStep
                && Near(frame.timeSeconds - previousTime, package->fixedDeltaSeconds, 0.0002);
        }
        previousTime = frame.timeSeconds;
        pinOffsetsInRange = pinOffsetsInRange
            && frame.pinOffset >= -0.01f && frame.pinOffset <= design.pinTravel + 0.01f;
        maxPinOffset = std::max(maxPinOffset, frame.pinOffset);
        pinBoxesMatch = pinBoxesMatch
            && NearBox(frame.pinCollisionBox,
                       ComputePinStrikeCollisionBox(design, frame.pinOffset));
        if (frame.phase == PinStrikePhase::Driving)
        {
            ++drivingFrames;
        }
        else
        {
            ++returningFrames;
        }
    }
    failures += Expect(pinTimesIncrease && pinFixedStep,
        "pin track timestamps advance by the fixed step");
    failures += Expect(pinPhaseOrder && drivingFrames > 0 && returningFrames > 0,
        "pin track runs Driving before Returning");
    failures += Expect(pinOffsetsInRange && Near(maxPinOffset, design.pinTravel, 0.01),
        "firing pin reaches its forward stop and stays within travel");
    failures += Expect(pinBoxesMatch, "pin-track collision boxes match the proxy formula");
    failures += Expect(Near(package->pinFrames.front().pinVelocity,
                            design.hammerImpulse / design.pinMass, 0.001),
        "pin track starts at the impulse-derived launch velocity");
    failures += Expect(Near(package->pinFrames.back().pinOffset, 0.0, 0.01)
                           && std::abs(package->pinFrames.back().pinVelocity) <= 0.5f,
        "pin returns to its rest offset with low residual velocity");

    // JSON contract.
    const std::string json = SerializeBoltGroupBehaviorJson(*package);
    failures += Expect(json.find("\"format\": \"gunforge.bolt-group-behavior\"")
                           != std::string::npos,
        "bolt JSON uses the bolt-group format identifier");
    failures += Expect(json.find("\"boltFrames\": [") != std::string::npos
                           && json.find("\"pinFrames\": [") != std::string::npos
                           && json.find("\"events\": [") != std::string::npos
                           && json.find("\"validity\": {") != std::string::npos,
        "bolt JSON contains both tracks, events and validity metadata");
    failures += Expect(CountOccurrences(json, "\"boltX\":") == package->boltFrames.size()
                           && CountOccurrences(json, "\"pinOffset\":") == package->pinFrames.size(),
        "bolt JSON exports every bolt and pin frame");
    const std::filesystem::path outputPath =
        std::filesystem::temp_directory_path() / "gunforge_bolt_group_test.json";
    std::error_code fileError;
    std::filesystem::remove(outputPath, fileError);
    error.clear();
    const bool saved = SaveBoltGroupBehaviorJson(*package, outputPath, &error);
    failures += Expect(saved, "bolt-group JSON saves to disk");
    if (saved)
    {
        const std::uintmax_t size = std::filesystem::file_size(outputPath, fileError);
        failures += Expect(!fileError && size == json.size(),
            "saved bolt-group JSON matches the serialized size");
    }
    std::filesystem::remove(outputPath, fileError);

    // Physics-free assembly runtime.
    BoltGroupAssembly assembly(*package);
    failures += Expect(assembly.IsValid(), "bolt assembly accepts the baked package");
    failures += Expect(assembly.GetState() == BoltGroupState::Closed
                           && Near(assembly.GetPose().boltX, design.closedX, 0.0001)
                           && Near(assembly.GetPinOffset(), 0.0, 0.0001),
        "bolt assembly starts Closed with the firing pin at rest");
    failures += Expect(!assembly.CloseBolt() && !assembly.CloseBolt(),
        "CloseBolt is rejected while already Closed");
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == BoltGroupState::Closed
                           && Near(assembly.GetHostTimeSeconds(), 0.0)
                           && assembly.GetEvents().empty(),
        "Closed is a commandable hold state that does not advance by itself");

    failures += Expect(assembly.OpenBolt(), "OpenBolt starts an opening cycle");
    failures += Expect(assembly.GetState() == BoltGroupState::Opening, "state becomes Opening");
    failures += Expect(!assembly.OpenBolt() && !assembly.CloseBolt()
                           && !assembly.StrikeFiringPin(),
        "bolt commands are rejected while Opening");
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == BoltGroupState::Open
                           && assembly.GetEvents().size() == 1
                           && assembly.GetEvents().back().type
                               == BoltGroupAssemblyEventType::BoltOpened
                           && Near(assembly.GetHostTimeSeconds(), opened->timeSeconds),
        "Opening clamps to BoltOpened and holds at Open");
    const double hostAtOpen = assembly.GetHostTimeSeconds();
    assembly.Advance(10.0);
    failures += Expect(assembly.GetState() == BoltGroupState::Open
                           && assembly.GetEvents().size() == 1
                           && Near(assembly.GetHostTimeSeconds(), hostAtOpen),
        "Open holds indefinitely until CloseBolt");
    failures += Expect(!assembly.OpenBolt() && !assembly.StrikeFiringPin(),
        "OpenBolt and StrikeFiringPin are rejected while Open");
    const double boltAtOpen = assembly.GetPose().boltX;
    failures += Expect(Near(boltAtOpen, design.openX, 0.02),
        "Open pose is at the rear stop");

    failures += Expect(assembly.CloseBolt(), "CloseBolt starts a closing cycle");
    failures += Expect(assembly.GetState() == BoltGroupState::Closing, "state becomes Closing");
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == BoltGroupState::Closed
                           && assembly.GetEvents().size() == 2
                           && assembly.GetEvents().back().type
                               == BoltGroupAssemblyEventType::BoltClosed
                           && Near(assembly.GetPose().boltX, design.closedX, 0.0001),
        "Closing clamps to BoltClosed and returns to the closed pose");
    const double hostAtClosed = assembly.GetHostTimeSeconds();
    failures += Expect(Near(hostAtClosed, opened->timeSeconds + (closed->timeSeconds
                                                                - package->boltFrames[openingFrames].timeSeconds),
                            0.002),
        "bolt host clock equals the two clamped track segments");

    failures += Expect(assembly.StrikeFiringPin(), "StrikeFiringPin starts a pin strike");
    failures += Expect(assembly.GetState() == BoltGroupState::PinDriving,
        "state becomes PinDriving");
    failures += Expect(!assembly.OpenBolt() && !assembly.StrikeFiringPin(),
        "bolt and pin commands are rejected while PinDriving");
    assembly.Advance(0.001);
    failures += Expect(assembly.GetState() == BoltGroupState::PinDriving,
        "pin remains in flight before its primer stop");
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == BoltGroupState::PinReturning
                           && assembly.GetEvents().size() == 3
                           && assembly.GetEvents().back().type
                               == BoltGroupAssemblyEventType::PrimerStruck,
        "primer stop transitions to PinReturning and emits PrimerStruck");
    const BoltGroupAssemblyEvent primerEvent = assembly.GetEvents().back();
    failures += Expect(Near(primerEvent.trackTimeSeconds, primer->timeSeconds, 1.0e-4)
                           && Near(primerEvent.velocity, primer->velocity, 1.0e-4),
        "PrimerStruck runtime event matches the baked pin impact");
    const double hostAtPrimer = assembly.GetHostTimeSeconds();
    failures += Expect(Near(hostAtPrimer, hostAtClosed + primer->timeSeconds, 0.002),
        "PrimerStruck host time equals closed hold plus pin driving time");
    failures += Expect(!assembly.OpenBolt() && !assembly.CloseBolt()
                           && !assembly.StrikeFiringPin(),
        "all commands are rejected while PinReturning/PinDriving");
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == BoltGroupState::Closed
                           && assembly.GetEvents().size() == 4
                           && assembly.GetEvents().back().type
                               == BoltGroupAssemblyEventType::PinReturned
                           && Near(assembly.GetPose().boltX, design.closedX, 0.0001)
                           && Near(assembly.GetPinOffset(), 0.0, 0.0001),
        "pin return completes at Closed with the pin back at rest");
    const double hostAtReturn = assembly.GetHostTimeSeconds();
    failures += Expect(Near(hostAtReturn, hostAtPrimer + (returned->timeSeconds
                                                           - primer->timeSeconds), 0.002),
        "PinReturned host time equals primer time plus pin return time");
    failures += Expect(assembly.GetState() == BoltGroupState::Closed
                           && assembly.StrikeFiringPin(),
        "a closed bolt with returned pin can fire again");
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == BoltGroupState::PinReturning
                           && assembly.GetEvents().size() == 5,
        "second pin strike emits another PrimerStruck");
    assembly.Advance(5.0);
    failures += Expect(assembly.GetState() == BoltGroupState::Closed
                           && assembly.GetEvents().size() == 6,
        "second pin strike completes with PinReturned");

    assembly.Reset();
    failures += Expect(assembly.GetState() == BoltGroupState::Closed
                           && assembly.GetEvents().empty()
                           && Near(assembly.GetHostTimeSeconds(), 0.0)
                           && Near(assembly.GetPinOffset(), 0.0, 0.0001),
        "Reset rewinds the bolt group to Closed with no events");

    // Frame-rate independence: 30 Hz and 240 Hz callers clamp to the same
    // lifecycle event times.
    const AssemblyRun coarseRun = RunCommandedBoltCycle(*package, 1.0 / 30.0);
    const AssemblyRun fineRun = RunCommandedBoltCycle(*package, 1.0 / 240.0);
    failures += Expect(coarseRun.finalState == BoltGroupState::Closed
                           && fineRun.finalState == BoltGroupState::Closed
                           && coarseRun.events.size() == 4 && fineRun.events.size() == 4,
        "30 Hz and 240 Hz callers both complete open/close/strike/return");
    if (coarseRun.events.size() == 4 && fineRun.events.size() == 4)
    {
        bool sameTimes = true;
        bool sameTypes = true;
        for (std::size_t i = 0; i < 4; ++i)
        {
            sameTypes = sameTypes && coarseRun.events[i].type == fineRun.events[i].type;
            sameTimes = sameTimes
                && Near(coarseRun.events[i].hostTimeSeconds,
                        fineRun.events[i].hostTimeSeconds, 0.002)
                && Near(coarseRun.events[i].trackTimeSeconds,
                        fineRun.events[i].trackTimeSeconds, 0.002);
        }
    failures += Expect(sameTypes && sameTimes,
            "bolt-group event timing is independent of caller frame rate");
    }

    // Combined showcase timeline used by the package studio preview.
    {
        const double boltDuration = package->boltTrackDurationSeconds;
        const double pinDuration = package->pinTrackDurationSeconds;
        const auto atClosed = EvaluateBoltGroupTimeline(*package, 0.0);
        failures += Expect(atClosed && !atClosed->onPinTrack
                               && Near(atClosed->pose.boltX, design.closedX, 0.0001)
                               && Near(atClosed->pose.pinOffset, 0.0, 0.0001),
            "studio timeline starts on the closed bolt track");
        const double openHalfTime = opened->timeSeconds * 0.5;
        const auto duringOpening = EvaluateBoltGroupTimeline(*package, openHalfTime);
        failures += Expect(duringOpening && !duringOpening->onPinTrack
                               && duringOpening->pose.boltX < design.closedX - 0.05f
                               && duringOpening->pose.boltX > design.openX
                               && Near(duringOpening->pose.pinOffset, 0.0, 0.0001),
            "studio timeline samples the opening bolt with its pin proxy riding along");
        const auto atPinStart = EvaluateBoltGroupTimeline(*package, boltDuration);
        failures += Expect(atPinStart && atPinStart->onPinTrack
                               && Near(atPinStart->trackTimeSeconds, 0.0, 0.0001)
                               && Near(atPinStart->pose.boltX, design.closedX, 0.0001)
                               && Near(atPinStart->pose.pinOffset, 0.0, 0.0001),
            "studio timeline switches to the pin track after the bolt track");
        const auto atPrimer = EvaluateBoltGroupTimeline(
            *package, boltDuration + primer->timeSeconds);
        failures += Expect(atPrimer && atPrimer->onPinTrack
                               && Near(atPrimer->pose.pinOffset, design.pinTravel, 0.01),
            "studio timeline pin proxy reaches the primer stop");
        const auto atEnd = EvaluateBoltGroupTimeline(
            *package, boltDuration + pinDuration + 1.0);
        failures += Expect(atEnd && atEnd->onPinTrack
                               && Near(atEnd->pose.pinOffset, 0.0, 0.01)
                               && Near(atEnd->pose.boltX, design.closedX, 0.0001),
            "studio timeline clamps at the returned pin and closed bolt");
    }

    // Invalid designs.
    {
        BoltGroupDesign bad = design;
        bad.openX = bad.closedX + 0.1f;
        error.clear();
        failures += Expect(!BakeBoltGroupBehavior(bad, &error) && !error.empty(),
            "a non-positive bolt travel is rejected");
        bad = design;
        bad.pinMass = 0.0f;
        error.clear();
        failures += Expect(!BakeBoltGroupBehavior(bad, &error) && !error.empty(),
            "a zero firing-pin mass is rejected");
        bad = design;
        bad.pinTravel = 0.001f;
        error.clear();
        failures += Expect(!BakeBoltGroupBehavior(bad, &error) && !error.empty(),
            "a too-small firing-pin travel is rejected");
        bad = design;
        bad.hammerImpulse = 0.0f;
        error.clear();
        failures += Expect(!BakeBoltGroupBehavior(bad, &error) && !error.empty(),
            "a zero hammer impulse is rejected");
    }

    // Empty package rejection.
    BoltGroupBehaviorPackage empty{};
    BoltGroupAssembly invalid(empty);
    failures += Expect(!invalid.IsValid() && !invalid.GetInvalidReason().empty()
                           && !invalid.OpenBolt() && !invalid.StrikeFiringPin(),
        "assembly rejects an invalid bolt-group package");

    return failures == 0 ? 0 : 1;
}
