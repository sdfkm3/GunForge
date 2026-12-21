#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <system_error>
#include <vector>

#include "modules/BulletAssembly.hpp"
#include "modules/BulletModule.hpp"
#include "modules/TriggerAssembly.hpp"
#include "modules/TriggerModule.hpp"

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

bool NearBox(const CollisionBox& a, const CollisionBox& b, const double epsilon = 1.0e-4)
{
    return Near(a.centerX, b.centerX, epsilon) && Near(a.centerY, b.centerY, epsilon)
        && Near(a.centerZ, b.centerZ, epsilon) && Near(a.halfX, b.halfX, epsilon)
        && Near(a.halfY, b.halfY, epsilon) && Near(a.halfZ, b.halfZ, epsilon)
        && Near(a.rotationZ, b.rotationZ, epsilon);
}

std::vector<TriggerAssemblyEvent> RunTriggerStroke(
    const TriggerBehaviorPackage& package,
    const double step)
{
    std::vector<TriggerAssemblyEvent> result;
    TriggerAssembly trigger(package);
    if (!trigger.IsValid() || !trigger.Pull())
    {
        return result;
    }
    for (int i = 0; i < 100000 && trigger.GetState() != TriggerAssemblyState::Held; ++i)
    {
        trigger.Advance(step);
    }
    if (trigger.GetState() != TriggerAssemblyState::Held || !trigger.Release())
    {
        return result;
    }
    for (int i = 0; i < 100000 && trigger.GetState() != TriggerAssemblyState::Idle; ++i)
    {
        trigger.Advance(step);
    }
    result = trigger.GetEvents();
    return result;
}

std::vector<BulletAssemblyEvent> RunBulletFlight(
    const BulletBehaviorPackage& package,
    const double step)
{
    std::vector<BulletAssemblyEvent> result;
    BulletAssembly bullet(package);
    if (!bullet.IsValid() || !bullet.Launch())
    {
        return result;
    }
    for (int i = 0; i < 100000 && bullet.GetState() != BulletAssemblyState::Exited; ++i)
    {
        bullet.Advance(step);
    }
    result = bullet.GetEvents();
    return result;
}

} // namespace

int main()
{
    int failures = 0;
    const TriggerDesign triggerDesign{};
    const BulletDesign bulletDesign{};

    // ------------------------------------------------------------------ trigger package
    std::string error = "not cleared";
    const auto triggerPackage = BakeTriggerBehavior(triggerDesign, &error);
    failures += Expect(triggerPackage.has_value(), "default trigger bakes successfully");
    if (!triggerPackage)
    {
        std::cerr << "  trigger bake error: " << error << '\n';
        return 1;
    }
    failures += Expect(error.empty() && triggerPackage->designHash != 0
                           && triggerPackage->frames.size() > 10,
        "trigger package carries frames and a design hash");

    const TriggerEvent* breakEvent =
        triggerPackage->FindEvent(TriggerEventType::Break);
    const TriggerEvent* pulledEvent =
        triggerPackage->FindEvent(TriggerEventType::Pulled);
    const TriggerEvent* resetEvent =
        triggerPackage->FindEvent(TriggerEventType::Reset);
    failures += Expect(
        breakEvent != nullptr && pulledEvent != nullptr && resetEvent != nullptr,
        "trigger package exposes Break, Pulled and Reset");
    if (breakEvent == nullptr || pulledEvent == nullptr || resetEvent == nullptr)
    {
        return 1;
    }
    failures += Expect(breakEvent->timeSeconds < pulledEvent->timeSeconds
                           && pulledEvent->timeSeconds < resetEvent->timeSeconds,
        "trigger event times are ordered");
    std::cout << "  trigger: break=" << breakEvent->timeSeconds
              << " s, pulled=" << pulledEvent->timeSeconds
              << " s, reset=" << resetEvent->timeSeconds << " s\n";
    failures += Expect(breakEvent->angularVelocity < 0.0f
                           && Near(triggerPackage->breakAngle,
                                   triggerDesign.restAngle
                                       + (triggerDesign.pulledAngle - triggerDesign.restAngle)
                                           * triggerDesign.breakProgress),
        "trigger Break occurs clockwise at the configured progress");

    bool triggerPhaseOrder = true;
    bool triggerBoxesMatch = true;
    bool triggerAnglesInRange = true;
    float previousTime = -1.0f;
    int previousPhase = -1;
    for (const TriggerFrame& frame : triggerPackage->frames)
    {
        const int phase = static_cast<int>(frame.phase);
        triggerPhaseOrder = triggerPhaseOrder && phase >= previousPhase;
        previousPhase = phase;
        if (previousTime >= 0.0f)
        {
            triggerPhaseOrder = triggerPhaseOrder
                && Near(frame.timeSeconds - previousTime,
                        triggerPackage->fixedDeltaSeconds, 0.0003);
        }
        previousTime = frame.timeSeconds;
        triggerAnglesInRange = triggerAnglesInRange
            && frame.angle <= triggerDesign.restAngle + 0.01f
            && frame.angle >= triggerDesign.pulledAngle - 0.01f;
        const auto expected = ComputeTriggerCollisionBoxes(triggerDesign, frame.angle);
        for (int index = 0; index < kTriggerCollisionBoxCount; ++index)
        {
            triggerBoxesMatch = triggerBoxesMatch
                && NearBox(frame.collisionBoxes[static_cast<std::size_t>(index)],
                           expected[static_cast<std::size_t>(index)]);
        }
    }
    failures += Expect(triggerPhaseOrder, "trigger frames advance by the fixed step in Pulling then Returning");
    failures += Expect(triggerAnglesInRange && triggerBoxesMatch,
        "trigger angles stay in range and collision boxes follow the hinge");

    const std::string triggerJson = SerializeTriggerBehaviorJson(*triggerPackage);
    failures += Expect(
        triggerJson.find("\"format\": \"gunforge.trigger-behavior\"") != std::string::npos
            && triggerJson.find("\"events\": [") != std::string::npos
            && triggerJson.find("\"frames\": [") != std::string::npos
            && triggerJson.find("\"Break\"") != std::string::npos,
        "trigger JSON includes format, events, Break and frames");
    const auto triggerAgain = BakeTriggerBehavior(triggerDesign);
    failures += Expect(triggerAgain && triggerAgain->designHash == triggerPackage->designHash
                           && triggerAgain->frames.size() == triggerPackage->frames.size()
                           && Near(triggerAgain->events.front().timeSeconds,
                                   triggerPackage->events.front().timeSeconds, 0.0005),
        "trigger rebake is deterministic");

    // -------------------------------------------------------- trigger assembly runtime
    TriggerAssembly trigger(*triggerPackage);
    failures += Expect(trigger.IsValid() && trigger.GetState() == TriggerAssemblyState::Idle
                           && Near(trigger.GetPose().angle, triggerDesign.restAngle, 0.001),
        "trigger assembly starts Idle at the rest angle");
    trigger.Advance(1.0);
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Idle
                           && trigger.GetEvents().empty(),
        "Idle trigger holds without advancing");
    failures += Expect(!trigger.Release() && trigger.Pull(), "Idle accepts Pull and rejects Release");
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Pulling
                           && !trigger.Pull() && !trigger.Release(),
        "Pulling rejects a second Pull or Release before Held");
    trigger.Advance(0.0005);
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Pulling
                           && trigger.GetEvents().empty()
                           && !trigger.IsBreakDelivered(),
        "trigger remains in pretravel before the Break event");
    trigger.Advance(5.0);
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Pulling
                           && trigger.GetEvents().size() == 1
                           && trigger.GetEvents().back().type == TriggerEventType::Break
                           && trigger.IsBreakDelivered()
                           && Near(trigger.GetPose().angle, triggerPackage->breakAngle, 0.02)
                           && Near(trigger.GetHostTimeSeconds(), breakEvent->timeSeconds),
        "Pulling clamps to Break and emits exactly one Break event");
    failures += Expect(!trigger.Release() && !trigger.Pull(),
        "Break does not yet allow Release or another Pull");
    trigger.Advance(5.0);
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Held
                           && trigger.GetEvents().size() == 2
                           && trigger.GetEvents().back().type == TriggerEventType::Pulled
                           && Near(trigger.GetPose().angle, triggerDesign.pulledAngle, 0.02)
                           && Near(trigger.GetHostTimeSeconds(), pulledEvent->timeSeconds),
        "second Advance completes Pull and clamps to Pulled/Held");
    const double heldHost = trigger.GetHostTimeSeconds();
    trigger.Advance(8.0);
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Held
                           && trigger.GetEvents().size() == 2
                           && Near(trigger.GetHostTimeSeconds(), heldHost),
        "Held holds indefinitely without new events");
    failures += Expect(!trigger.Pull() && trigger.Release(),
        "Held rejects Pull and accepts Release");
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Returning,
        "Release enters Returning");
    trigger.Advance(5.0);
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Idle
                           && trigger.GetEvents().size() == 3
                           && trigger.GetEvents().back().type == TriggerEventType::Reset
                           && Near(trigger.GetPose().angle, triggerDesign.restAngle, 0.001)
                           && Near(trigger.GetHostTimeSeconds(), resetEvent->timeSeconds),
        "Returning clamps to Reset and returns Idle at rest");
    trigger.Reset();
    failures += Expect(trigger.GetState() == TriggerAssemblyState::Idle
                           && trigger.GetEvents().empty()
                           && Near(trigger.GetHostTimeSeconds(), 0.0),
        "trigger Reset rewinds clocks and events");
    failures += Expect(trigger.Pull(), "trigger can start another stroke after Reset");
    trigger.Reset();

    const auto coarseTrigger = RunTriggerStroke(*triggerPackage, 1.0 / 30.0);
    const auto fineTrigger = RunTriggerStroke(*triggerPackage, 1.0 / 240.0);
    failures += Expect(coarseTrigger.size() == 3 && fineTrigger.size() == 3,
        "30 Hz and 240 Hz callers complete a full trigger stroke");
    if (coarseTrigger.size() == 3 && fineTrigger.size() == 3)
    {
        bool same = true;
        for (std::size_t i = 0; i < 3; ++i)
        {
            same = same && coarseTrigger[i].type == fineTrigger[i].type
                && Near(coarseTrigger[i].hostTimeSeconds,
                        fineTrigger[i].hostTimeSeconds, 0.002)
                && Near(coarseTrigger[i].trackTimeSeconds,
                        fineTrigger[i].trackTimeSeconds, 0.002);
        }
        failures += Expect(same, "trigger event timing is caller-frame-rate independent");
    }

    // ------------------------------------------------------------------- bullet package
    error = "not cleared";
    const auto bulletPackage = BakeBulletBehavior(bulletDesign, &error);
    failures += Expect(bulletPackage.has_value(), "default bullet bakes successfully");
    if (!bulletPackage)
    {
        std::cerr << "  bullet bake error: " << error << '\n';
        return 1;
    }
    failures += Expect(error.empty() && bulletPackage->designHash != 0
                           && bulletPackage->frames.size() > 20
                           && bulletPackage->muzzleVelocityX > 1.0f,
        "bullet package carries frames, hash and positive muzzle velocity");
    const BulletEvent* ignitedEvent =
        bulletPackage->FindEvent(BulletEventType::Ignited);
    const BulletEvent* muzzleEvent =
        bulletPackage->FindEvent(BulletEventType::MuzzleExit);
    const BulletEvent* endEvent =
        bulletPackage->FindEvent(BulletEventType::DownrangeEnd);
    failures += Expect(
        ignitedEvent != nullptr && muzzleEvent != nullptr && endEvent != nullptr,
        "bullet package exposes Ignited, MuzzleExit and DownrangeEnd");
    if (ignitedEvent == nullptr || muzzleEvent == nullptr || endEvent == nullptr)
    {
        return 1;
    }
    failures += Expect(Near(ignitedEvent->timeSeconds, 0.0, 0.0001)
                           && muzzleEvent->timeSeconds < endEvent->timeSeconds,
        "bullet events are ordered from ignition through muzzle exit");
    std::cout << "  bullet: muzzle=" << bulletPackage->muzzleExitSeconds
              << " s, velocity=" << bulletPackage->muzzleVelocityX
              << ", end=" << bulletPackage->durationSeconds << " s\n";

    bool bulletTimesIncrease = true;
    bool bulletPhasesAdvance = true;
    bool bulletXIncreases = true;
    bool bulletBoxesMatch = true;
    float bulletPreviousTime = -1.0f;
    int bulletPreviousPhase = -1;
    float lastBulletX = -1.0e9f;
    for (const BulletFrame& frame : bulletPackage->frames)
    {
        const int phase = static_cast<int>(frame.phase);
        bulletPhasesAdvance = bulletPhasesAdvance && phase >= bulletPreviousPhase;
        bulletPreviousPhase = phase;
        bulletTimesIncrease = bulletTimesIncrease && frame.timeSeconds > bulletPreviousTime;
        if (bulletPreviousTime >= 0.0f)
        {
            bulletTimesIncrease = bulletTimesIncrease
                && Near(frame.timeSeconds - bulletPreviousTime,
                        bulletPackage->fixedDeltaSeconds, 0.0003);
        }
        bulletPreviousTime = frame.timeSeconds;
        bulletXIncreases = bulletXIncreases && frame.bulletX > lastBulletX;
        lastBulletX = frame.bulletX;
        bulletBoxesMatch = bulletBoxesMatch
            && NearBox(frame.collisionBox,
                       ComputeBulletCollisionBox(bulletDesign, frame.bulletX));
    }
    failures += Expect(bulletTimesIncrease, "bullet frames advance by the fixed step");
    failures += Expect(bulletPhasesAdvance && bulletXIncreases,
        "bullet phases progress Accelerating/Coasting/Downrange while X increases");
    failures += Expect(bulletBoxesMatch, "bullet collision box follows the projectile X");
    failures += Expect(Near(bulletPackage->frames.front().bulletX, bulletDesign.startX, 0.001f)
                           && Near(bulletPackage->frames.back().bulletX,
                                   bulletDesign.endX, 0.05f),
        "bullet track starts at startX and reaches endX");
    failures += Expect(bulletPackage->muzzleExitSeconds > bulletDesign.propulsionDuration
                           && Near(muzzleEvent->velocityX, bulletPackage->muzzleVelocityX, 0.001),
        "bullet crosses the muzzle after propulsion and reports the muzzle speed");

    const std::string bulletJson = SerializeBulletBehaviorJson(*bulletPackage);
    failures += Expect(
        bulletJson.find("\"format\": \"gunforge.bullet-behavior\"") != std::string::npos
            && bulletJson.find("\"events\": [") != std::string::npos
            && bulletJson.find("\"frames\": [") != std::string::npos
            && bulletJson.find("\"MuzzleExit\"") != std::string::npos,
        "bullet JSON includes format, events, MuzzleExit and frames");

    // ---------------------------------------------------------- bullet assembly runtime
    BulletAssembly bullet(*bulletPackage);
    failures += Expect(bullet.IsValid() && bullet.GetState() == BulletAssemblyState::Idle
                           && Near(bullet.GetPose().bulletX, bulletDesign.startX, 0.001),
        "bullet assembly starts Idle at startX");
    bullet.Advance(1.0);
    failures += Expect(bullet.GetState() == BulletAssemblyState::Idle
                           && bullet.GetEvents().empty(),
        "Idle bullet holds in place");
    failures += Expect(bullet.Launch() && bullet.GetState() == BulletAssemblyState::BoreTravel
                           && bullet.GetEvents().size() == 1
                           && bullet.GetEvents().back().type == BulletEventType::Ignited,
        "Launch emits Ignited and enters BoreTravel");
    failures += Expect(!bullet.Launch(), "a flying bullet cannot Launch twice");
    bullet.Advance(0.0005);
    failures += Expect(bullet.GetState() == BulletAssemblyState::BoreTravel
                           && bullet.GetEvents().size() == 1
                           && bullet.GetPose().bulletVelocityX > 0.0f,
        "bullet accelerates in bore travel without reaching muzzle yet");
    bullet.Advance(5.0);
    failures += Expect(bullet.GetState() == BulletAssemblyState::Downrange
                           && bullet.GetEvents().size() == 2
                           && bullet.GetEvents().back().type == BulletEventType::MuzzleExit
                           && Near(bullet.GetPose().bulletX, bulletDesign.muzzleX, 0.05)
                           && Near(bullet.GetHostTimeSeconds(), muzzleEvent->timeSeconds),
        "BoreTravel clamps to MuzzleExit and enters Downrange");
    const double hostAtMuzzle = bullet.GetHostTimeSeconds();
    bullet.Advance(0.0005);
    failures += Expect(bullet.GetState() == BulletAssemblyState::Downrange
                           && bullet.GetEvents().size() == 2
                           && bullet.GetPose().bulletX > bulletDesign.muzzleX,
        "Downrange bullet keeps advancing past the muzzle");
    bullet.Advance(5.0);
    failures += Expect(bullet.GetState() == BulletAssemblyState::Exited
                           && bullet.GetEvents().size() == 3
                           && bullet.GetEvents().back().type == BulletEventType::DownrangeEnd
                           && Near(bullet.GetPose().bulletX, bulletDesign.endX, 0.1)
                           && Near(bullet.GetHostTimeSeconds(), endEvent->timeSeconds)
                           && hostAtMuzzle < endEvent->timeSeconds,
        "Downrange clamps to DownrangeEnd and enters Exited");
    failures += Expect(!bullet.Launch(), "Exited bullet must be Reset before another Launch");
    bullet.Reset();
    failures += Expect(bullet.GetState() == BulletAssemblyState::Idle
                           && bullet.GetEvents().empty()
                           && Near(bullet.GetHostTimeSeconds(), 0.0)
                           && Near(bullet.GetPose().bulletX, bulletDesign.startX, 0.001),
        "bullet Reset rewinds to Idle at startX");

    const auto coarseBullet = RunBulletFlight(*bulletPackage, 1.0 / 30.0);
    const auto fineBullet = RunBulletFlight(*bulletPackage, 1.0 / 240.0);
    failures += Expect(coarseBullet.size() == 3 && fineBullet.size() == 3,
        "30 Hz and 240 Hz callers complete a bullet flight");
    if (coarseBullet.size() == 3 && fineBullet.size() == 3)
    {
        bool same = true;
        for (std::size_t i = 0; i < 3; ++i)
        {
            same = same && coarseBullet[i].type == fineBullet[i].type
                && Near(coarseBullet[i].hostTimeSeconds,
                        fineBullet[i].hostTimeSeconds, 0.002)
                && Near(coarseBullet[i].trackTimeSeconds,
                        fineBullet[i].trackTimeSeconds, 0.002);
        }
        failures += Expect(same, "bullet event times are caller-frame-rate independent");
    }

    // --------------------------------------------------------------- invalid designs/package
    {
        TriggerDesign bad = triggerDesign;
        bad.pulledAngle = bad.restAngle;
        failures += Expect(!BakeTriggerBehavior(bad, &error) && !error.empty(),
            "trigger rejects a non-clockwise pull stroke");
        bad = triggerDesign;
        bad.breakProgress = 0.99f;
        failures += Expect(!BakeTriggerBehavior(bad, &error) && !error.empty(),
            "trigger rejects an out-of-range breakProgress");
        bad = triggerDesign;
        bad.mass = 0.0f;
        failures += Expect(!BakeTriggerBehavior(bad, &error) && !error.empty(),
            "trigger rejects zero mass");

        BulletDesign badBullet = bulletDesign;
        badBullet.endX = badBullet.muzzleX;
        failures += Expect(!BakeBulletBehavior(badBullet, &error) && !error.empty(),
            "bullet rejects endX not beyond muzzleX");
        badBullet = bulletDesign;
        badBullet.mass = 0.0f;
        failures += Expect(!BakeBulletBehavior(badBullet, &error) && !error.empty(),
            "bullet rejects zero mass");
        badBullet = bulletDesign;
        badBullet.propulsionForce = 0.0f;
        failures += Expect(!BakeBulletBehavior(badBullet, &error) && !error.empty(),
            "bullet rejects zero propulsion force");
    }
    TriggerBehaviorPackage emptyTrigger{};
    TriggerAssembly invalidTrigger(emptyTrigger);
    failures += Expect(!invalidTrigger.IsValid() && !invalidTrigger.GetInvalidReason().empty()
                           && !invalidTrigger.Pull(),
        "trigger assembly rejects an empty package");
    BulletBehaviorPackage emptyBullet{};
    BulletAssembly invalidBullet(emptyBullet);
    failures += Expect(!invalidBullet.IsValid() && !invalidBullet.GetInvalidReason().empty()
                           && !invalidBullet.Launch(),
        "bullet assembly rejects an empty package");

    return failures == 0 ? 0 : 1;
}
