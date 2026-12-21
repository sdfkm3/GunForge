#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <system_error>

#include "modules/HammerModule.hpp"
#include "modules/HammerPlayback.hpp"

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

bool Near(const float a, const float b, const float epsilon = 0.0001f)
{
    return std::abs(a - b) <= epsilon;
}

bool NearBox(const CollisionBox& a, const CollisionBox& b, const float epsilon = 0.0001f)
{
    return Near(a.centerX, b.centerX, epsilon)
        && Near(a.centerY, b.centerY, epsilon)
        && Near(a.centerZ, b.centerZ, epsilon)
        && Near(a.halfX, b.halfX, epsilon)
        && Near(a.halfY, b.halfY, epsilon)
        && Near(a.halfZ, b.halfZ, epsilon)
        && Near(a.rotationZ, b.rotationZ, epsilon);
}

bool IsFiniteBox(const CollisionBox& box)
{
    return std::isfinite(box.centerX) && std::isfinite(box.centerY)
        && std::isfinite(box.centerZ) && std::isfinite(box.halfX)
        && std::isfinite(box.halfY) && std::isfinite(box.halfZ)
        && std::isfinite(box.rotationZ);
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

} // namespace

int main()
{
    int failures = 0;
    const HammerDesign design{};
    const float rest = design.restAngle;
    const float cocked = design.cockedAngle;

    std::string error = "not cleared";
    const auto package = BakeHammerBehavior(design, &error);
    failures += Expect(package.has_value(), "default hammer design bakes successfully");
    if (!package)
    {
        std::cerr << "  bake error: " << error << '\n';
        return 1;
    }
    failures += Expect(error.empty(), "successful bake clears the error message");
    failures += Expect(package->designHash != 0, "package carries a non-zero design hash");
    failures += Expect(package->frames.size() > 50, "package contains a dense frame track");
    failures += Expect(package->durationSeconds > 0.3f && package->durationSeconds < 3.0f,
        "baked cycle duration is plausible");
    failures += Expect(
        Near(package->fixedDeltaSeconds, 1.0f / static_cast<float>(design.sampleRate), 1.0e-7f),
        "package records the solver fixed step");

    // Deterministic re-bake: same design -> same package samples.
    const auto second = BakeHammerBehavior(design);
    failures += Expect(second.has_value() && second->designHash == package->designHash,
        "re-baking the same design produces the same design hash");
    if (second && second->frames.size() == package->frames.size())
    {
        float maximumAngleDelta = 0.0f;
        for (std::size_t index = 0; index < package->frames.size(); ++index)
        {
            maximumAngleDelta = std::max(
                maximumAngleDelta,
                std::abs(package->frames[index].angle - second->frames[index].angle));
        }
        failures += Expect(maximumAngleDelta < 0.0005f,
            "re-baking the same design reproduces the angle track");
    }
    else
    {
        failures += Expect(false, "re-baked package has the same frame count");
    }

    const HammerEvent* cockedEvent = package->FindEvent(HammerEventType::Cocked);
    const HammerEvent* releasedEvent = package->FindEvent(HammerEventType::Released);
    const HammerEvent* strikeEvent = package->FindEvent(HammerEventType::RestImpact);
    const HammerEvent* settledEvent = package->FindEvent(HammerEventType::Settled);
    failures += Expect(
        cockedEvent != nullptr && releasedEvent != nullptr && strikeEvent != nullptr
            && settledEvent != nullptr,
        "baked package contains all four lifecycle events");
    if (cockedEvent == nullptr || releasedEvent == nullptr || strikeEvent == nullptr
        || settledEvent == nullptr)
    {
        return 1;
    }
    failures += Expect(
        cockedEvent->timeSeconds < releasedEvent->timeSeconds
            && releasedEvent->timeSeconds < strikeEvent->timeSeconds
            && strikeEvent->timeSeconds < settledEvent->timeSeconds,
        "lifecycle events occur in cock -> hold -> release -> strike -> settle order");
    failures += Expect(strikeEvent->type == HammerEventType::RestImpact
                           && strikeEvent->phase == HammerPhase::Falling
                           && Near(strikeEvent->phaseProgress, 1.0f),
        "rest-impact event closes the falling phase");
    failures += Expect(strikeEvent->angularVelocity < -2.0f,
        "rest-impact event carries the incoming negative impact angular velocity");
    failures += Expect(
        Near(strikeEvent->angularVelocity, package->impactAngularVelocity, 0.0002f),
        "package impact velocity matches the rest-impact event");

    // Structural invariants of every sampled frame.
    bool timeMonotonic = true;
    bool fixedStep = true;
    bool progressValid = true;
    bool phaseMonotonic = true;
    bool angleInRange = true;
    bool boxesFinite = true;
    bool boxesMatchFormula = true;
    bool pivotPreserved = true;
    bool anglesFinite = true;
    int previousPhase = -1;
    int cockingFrames = 0;
    int cockedFrames = 0;
    int fallingFrames = 0;
    int settlingFrames = 0;
    float previousTime = -1.0f;
    for (const HammerFrame& frame : package->frames)
    {
        const int phase = static_cast<int>(frame.phase);
        timeMonotonic = timeMonotonic && frame.timeSeconds > previousTime;
        if (previousTime >= 0.0f)
        {
            fixedStep = fixedStep
                && Near(frame.timeSeconds - previousTime, package->fixedDeltaSeconds, 0.0002f);
        }
        previousTime = frame.timeSeconds;
        progressValid = progressValid && std::isfinite(frame.phaseProgress)
            && frame.phaseProgress >= 0.0f && frame.phaseProgress <= 1.0f;
        phaseMonotonic = phaseMonotonic && phase >= previousPhase;
        previousPhase = phase;
        anglesFinite = anglesFinite && std::isfinite(frame.angle)
            && std::isfinite(frame.angularVelocity);
        angleInRange = angleInRange && frame.angle >= rest - 0.03f
            && frame.angle <= cocked + 0.03f;

        const auto expectedBoxes = ComputeHammerCollisionBoxes(design, frame.angle);
        for (int boxIndex = 0; boxIndex < kHammerCollisionBoxCount; ++boxIndex)
        {
            const CollisionBox& box = frame.collisionBoxes[static_cast<std::size_t>(boxIndex)];
            boxesFinite = boxesFinite && IsFiniteBox(box);
            boxesMatchFormula = boxesMatchFormula
                && NearBox(box, expectedBoxes[static_cast<std::size_t>(boxIndex)]);
        }

        const CollisionBox& shank = frame.collisionBoxes[
            static_cast<std::size_t>(HammerProxyIndex::Shank)];
        const float expectedCenterX = design.pivotX + std::cos(frame.angle) * design.length * 0.5f;
        const float expectedCenterY = design.pivotY + std::sin(frame.angle) * design.length * 0.5f;
        pivotPreserved = pivotPreserved
            && Near(shank.centerX, expectedCenterX, 0.0002f)
            && Near(shank.centerY, expectedCenterY, 0.0002f);

        switch (frame.phase)
        {
        case HammerPhase::Cocking:
            ++cockingFrames;
            break;
        case HammerPhase::Cocked:
            ++cockedFrames;
            break;
        case HammerPhase::Falling:
            ++fallingFrames;
            break;
        case HammerPhase::Settling:
            ++settlingFrames;
            break;
        }
    }
    failures += Expect(timeMonotonic, "frame timestamps are strictly increasing");
    failures += Expect(fixedStep, "all frames advance by the fixed solver step");
    failures += Expect(progressValid, "every phase progress is finite and within 0..1");
    failures += Expect(phaseMonotonic,
        "phases appear in Cocking -> Cocked -> Falling -> Settling order");
    failures += Expect(anglesFinite && angleInRange, "angles stay finite and inside the hinge range");
    failures += Expect(boxesFinite && boxesMatchFormula,
        "all collision boxes match the lever-to-world proxy formula");
    failures += Expect(pivotPreserved, "shank proxy center remains pinned to the hinge pivot");
    failures += Expect(cockingFrames > 0 && cockedFrames > 0 && fallingFrames > 0
                           && settlingFrames > 0,
        "all four cycle phases contain sampled frames");

    // Release pose, impact and settled pose.
    const auto releasePose = EvaluateHammerPlayback(*package, releasedEvent->timeSeconds);
    failures += Expect(releasePose.has_value() && Near(releasePose->angle, cocked, 0.04f),
        "released pose is held near the cocked angle");
    failures += Expect(!package->frames.empty()
                           && Near(package->frames.back().angle, rest, 0.012f)
                           && std::abs(package->frames.back().angularVelocity) < 0.3f,
        "hammer settles at the rest angle after impact");

    // Physics-free playback: interpolation, clamping and proxy collision.
    const std::size_t probeFrame = package->frames.size() / 2;
    if (probeFrame + 1 < package->frames.size())
    {
        const HammerFrame& a = package->frames[probeFrame];
        const HammerFrame& b = package->frames[probeFrame + 1];
        const auto middle = EvaluateHammerPlayback(
            *package, (a.timeSeconds + b.timeSeconds) * 0.5);
        const float expectedAngle = (a.angle + b.angle) * 0.5f;
        failures += Expect(middle.has_value() && Near(middle->angle, expectedAngle, 0.0002f),
            "playback linearly interpolates the baked angle track");
        if (middle)
        {
            failures += Expect(
                NearBox(middle->collisionBoxes[static_cast<std::size_t>(HammerProxyIndex::Head)],
                        ComputeHammerCollisionBoxes(design, middle->angle)[static_cast<std::size_t>(HammerProxyIndex::Head)]),
                "interpolated playback regenerates collision boxes from the pose");
        }
    }
    const auto beforeStart = EvaluateHammerPlayback(*package, -1.0);
    const auto afterEnd = EvaluateHammerPlayback(*package, 100.0);
    failures += Expect(
        beforeStart.has_value() && afterEnd.has_value()
            && Near(beforeStart->angle, package->frames.front().angle, 0.0001f)
            && Near(afterEnd->angle, package->frames.back().angle, 0.0001f),
        "playback clamps times outside the baked interval");

    const CollisionBox& firingPin = DefaultHammerFiringPinProbe();
    failures += Expect(
        NearBox(MakeHammerFiringPinProbe(design), firingPin, 0.00001f),
        "generic firing-pin probe matches the default probe for the default design");
    if (releasePose)
    {
        const CollisionBox& headAtRelease = releasePose->collisionBoxes[
            static_cast<std::size_t>(HammerProxyIndex::Head)];
        failures += Expect(!CollisionBoxesOverlap(headAtRelease, firingPin),
            "cocked hammer head proxy is clear of the firing-pin probe");
    }
    if (afterEnd)
    {
        const CollisionBox& headAtRest = afterEnd->collisionBoxes[
            static_cast<std::size_t>(HammerProxyIndex::Head)];
        failures += Expect(CollisionBoxesOverlap(headAtRest, firingPin),
            "settled hammer head proxy overlaps the firing-pin probe");
    }

    const auto proxyStrike = PredictHammerStrikeFromProxy(
        *package, firingPin, releasedEvent->timeSeconds);
    failures += Expect(proxyStrike.has_value(),
        "proxy-only playback detects contact with the external firing pin");
    if (proxyStrike)
    {
        const float difference = strikeEvent->timeSeconds - *proxyStrike;
        failures += Expect(*proxyStrike > releasedEvent->timeSeconds
                               && *proxyStrike <= strikeEvent->timeSeconds + package->fixedDeltaSeconds,
            "proxy contact is detected before or at the hinge rest impact");
        failures += Expect(difference >= -0.0002f && difference < 0.05f,
            "proxy contact stays within 50 ms of the baked rest impact");
    }

    // Overlap sanity checks: self, separated, and Z separation.
    const CollisionBox headRest = ComputeHammerCollisionBoxes(design, rest)[
        static_cast<std::size_t>(HammerProxyIndex::Head)];
    CollisionBox far = headRest;
    far.centerX += 5.0f;
    CollisionBox high = headRest;
    high.centerZ += 2.0f;
    failures += Expect(CollisionBoxesOverlap(headRest, headRest),
        "a collision box overlaps itself");
    failures += Expect(!CollisionBoxesOverlap(headRest, far),
        "widely separated proxies do not overlap");
    failures += Expect(!CollisionBoxesOverlap(headRest, high),
        "proxies separated on Z do not overlap");

    // Invalid designs are rejected with an explanatory error.
    {
        HammerDesign bad = design;
        bad.cockedAngle = bad.restAngle - 0.1f;
        error.clear();
        failures += Expect(!BakeHammerBehavior(bad, &error) && !error.empty(),
            "a non-positive hammer sweep is rejected");

        bad = design;
        bad.sampleRate = 0;
        error.clear();
        failures += Expect(!BakeHammerBehavior(bad, &error) && !error.empty(),
            "an invalid sample rate is rejected");

        bad = design;
        bad.springStiffness = 0.0f;
        error.clear();
        failures += Expect(!BakeHammerBehavior(bad, &error) && !error.empty(),
            "a non-positive spring stiffness is rejected");

        bad = design;
        bad.mass = -1.0f;
        error.clear();
        failures += Expect(!BakeHammerBehavior(bad, &error) && !error.empty(),
            "a negative hammer mass is rejected");
    }

    // JSON contract and serialization.
    const std::string json = SerializeHammerBehaviorJson(*package);
    failures += Expect(json.find("\"format\": \"gunforge.hammer-behavior\"") != std::string::npos,
        "JSON contains the hammer behavior format identifier");
    failures += Expect(json.find("\"designHash\": \"0x") != std::string::npos,
        "JSON contains a readable design hash");
    failures += Expect(json.find("\"events\": [") != std::string::npos
                           && json.find("\"frames\": [") != std::string::npos
                           && json.find("\"validity\": {") != std::string::npos,
        "JSON contains events, frames and validity metadata");
    failures += Expect(CountOccurrences(json, "\"boxes\": [") == package->frames.size(),
        "JSON exports collision boxes for every baked frame");

    const std::filesystem::path outputPath =
        std::filesystem::temp_directory_path() / "gunforge_hammer_behavior_test.json";
    std::error_code fileError;
    std::filesystem::remove(outputPath, fileError);
    error.clear();
    const bool saved = SaveHammerBehaviorJson(*package, outputPath, &error);
    failures += Expect(saved, "hammer behavior JSON saves to disk");
    if (saved)
    {
        const std::uintmax_t size = std::filesystem::file_size(outputPath, fileError);
        failures += Expect(!fileError && size == json.size(),
            "saved hammer behavior file matches the serialized size");
        std::ifstream file(outputPath, std::ios::binary);
        std::string prefix(64, '\0');
        file.read(prefix.data(), static_cast<std::streamsize>(prefix.size()));
        failures += Expect(prefix.find("\"format\": \"gunforge.hammer-behavior\"")
                               != std::string::npos,
            "saved hammer behavior file starts with the expected JSON header");
    }
    std::filesystem::remove(outputPath, fileError);

    return failures == 0 ? 0 : 1;
}
