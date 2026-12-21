#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "modules/HammerModule.hpp"

namespace gunforge
{

// ---------------------------------------------------------------------------
// Bolt group behavior package: the bolt body plus its matching firing pin.
//
// Two isolated Jolt solves are combined into one package:
//   1. bolt cycle:  closed -> opening -> open -> closing -> closed
//   2. pin strike:  closed bolt + hammer impulse -> pin hits primer stop ->
//                   spring/damper returns pin to its rest position
//
// The package stores frame-wise collision proxies, the pin spring track and
// lifecycle events. A later assembly replays it without stepping rigid bodies.
// ---------------------------------------------------------------------------

struct BoltGroupDesign
{
    float closedX = -0.15f;
    float openX = -0.75f;

    float boltHalfX = 0.225f;
    float boltHalfY = 0.25f;
    float boltHalfZ = 0.25f;
    float boltMass = 0.8f;

    // External collision proxy for the charging handle / bolt handle knob.
    float handleLocalY = 0.48f;
    float handleHalfX = 0.11f;
    float handleHalfY = 0.07f;
    float handleHalfZ = 0.11f;

    float boltCycleSpeed = 4.0f; // world units/s, used for both bolt directions

    // Firing pin in the bolt's frame. A forward offset of 0 is retracted; the
    // forward stop is reached at pinOffset == pinTravel.
    float pinRestLocalX = 0.20f;
    float pinHalfX = 0.14f;
    float pinHalfY = 0.035f;
    float pinHalfZ = 0.035f;
    float pinMass = 0.05f;
    float pinTravel = 0.08f;

    // Nominal hammer blow: pin launch speed = hammerImpulse / pinMass.
    float hammerImpulse = 0.25f;
    // Return spring force = -k * pinOffset - c * pinVelocity (in pin-local X).
    float pinSpringStiffness = 30.0f;
    float pinSpringDamping = 1.6f;

    int sampleRate = 480;
};

enum class BoltCyclePhase
{
    Opening,
    Closing,
};

const char* ToString(BoltCyclePhase phase);

enum class PinStrikePhase
{
    Driving,
    Returning,
};

const char* ToString(PinStrikePhase phase);

enum class BoltGroupEventType
{
    Opened,
    Closed,
    PrimerStruck,
    PinReturned,
};

const char* ToString(BoltGroupEventType type);

constexpr int kBoltGroupCollisionBoxCount = 3;

enum class BoltProxyIndex
{
    Body = 0,
    Handle = 1,
    PinAtRest = 2,
};

struct BoltCycleFrame
{
    float timeSeconds = 0.0f;
    BoltCyclePhase phase = BoltCyclePhase::Opening;
    float phaseProgress = 0.0f;
    float boltX = 0.0f;
    float boltVelocityX = 0.0f;
    std::array<CollisionBox, kBoltGroupCollisionBoxCount> collisionBoxes{};
};

struct PinStrikeFrame
{
    float timeSeconds = 0.0f;
    PinStrikePhase phase = PinStrikePhase::Driving;
    float phaseProgress = 0.0f;
    float pinOffset = 0.0f;   // forward displacement relative to the bolt
    float pinVelocity = 0.0f; // forward positive
    CollisionBox pinCollisionBox{};
};

struct BoltGroupEvent
{
    float timeSeconds = 0.0f; // time on the event's own track
    BoltGroupEventType type = BoltGroupEventType::Opened;
    float velocity = 0.0f;    // bolt velocity for Opened/Closed, pin velocity otherwise
};

struct BoltGroupBehaviorPackage
{
    static constexpr const char* kFormat = "gunforge.bolt-group-behavior";
    static constexpr int kVersion = 1;

    BoltGroupDesign design{};
    std::uint32_t designHash = 0;
    float fixedDeltaSeconds = 0.0f;
    float boltTrackDurationSeconds = 0.0f;
    float pinTrackDurationSeconds = 0.0f;
    float primerImpactVelocity = 0.0f;

    std::vector<BoltCycleFrame> boltFrames;
    std::vector<PinStrikeFrame> pinFrames;
    std::vector<BoltGroupEvent> events;

    [[nodiscard]] const BoltGroupEvent* FindEvent(BoltGroupEventType type) const;
};

// World-space collision proxies for the bolt track: bolt body, handle, and the
// firing pin riding at its retracted position relative to the bolt.
[[nodiscard]] std::array<CollisionBox, kBoltGroupCollisionBoxCount>
ComputeBoltCycleCollisionBoxes(const BoltGroupDesign& design, float boltX);

// World-space firing-pin proxy for the pin-strike track (bolt is closed).
[[nodiscard]] CollisionBox ComputePinStrikeCollisionBox(
    const BoltGroupDesign& design,
    float pinOffset);

[[nodiscard]] std::optional<BoltGroupBehaviorPackage>
BakeBoltGroupBehavior(const BoltGroupDesign& design, std::string* errorMessage = nullptr);

[[nodiscard]] std::string SerializeBoltGroupBehaviorJson(const BoltGroupBehaviorPackage& package);

bool SaveBoltGroupBehaviorJson(
    const BoltGroupBehaviorPackage& package,
    const std::filesystem::path& path,
    std::string* errorMessage = nullptr);

} // namespace gunforge
