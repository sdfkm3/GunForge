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

// Trigger behavior package. A dynamic lever on a Jolt hinge is pulled by a
// fingertip servo through an adjustable break point, held, then returned by
// its spring/servo. The package exposes the exact Break event so the assembly
// can use it as the sear-release moment instead of treating the raw key as
// the trigger.
struct TriggerDesign
{
    float pivotX = -0.85f;
    float pivotY = 0.66f;
    float length = 0.4f;
    float halfHeight = 0.04f;
    float halfDepth = 0.06f;
    float mass = 0.15f;

    // Absolute hinge angles (radians around Z). Pulling rotates clockwise.
    float restAngle = -1.02f;
    float pulledAngle = -1.42f;
    float pullSpeed = 8.0f;   // rad/s fingertip drive while pulling
    float returnSpeed = 10.0f; // rad/s return drive
    float breakProgress = 0.35f; // 0..1 along the pull stroke
    int sampleRate = 480;
};

enum class TriggerPhase
{
    Pulling,
    Returning,
};

const char* ToString(TriggerPhase phase);

enum class TriggerEventType
{
    Break,
    Pulled,
    Reset,
};

const char* ToString(TriggerEventType type);

constexpr int kTriggerCollisionBoxCount = 2;

enum class TriggerProxyIndex
{
    Lever = 0,
    Shoe = 1,
};

struct TriggerFrame
{
    float timeSeconds = 0.0f;
    TriggerPhase phase = TriggerPhase::Pulling;
    float phaseProgress = 0.0f;
    float angle = 0.0f;
    float angularVelocity = 0.0f;
    std::array<CollisionBox, kTriggerCollisionBoxCount> collisionBoxes{};
};

struct TriggerEvent
{
    float timeSeconds = 0.0f;
    TriggerEventType type = TriggerEventType::Break;
    float angularVelocity = 0.0f;
};

struct TriggerBehaviorPackage
{
    static constexpr const char* kFormat = "gunforge.trigger-behavior";
    static constexpr int kVersion = 1;

    TriggerDesign design{};
    std::uint32_t designHash = 0;
    float fixedDeltaSeconds = 0.0f;
    float durationSeconds = 0.0f;
    float pullDurationSeconds = 0.0f;
    float returnDurationSeconds = 0.0f;
    float breakAngle = 0.0f;

    std::vector<TriggerFrame> frames;
    std::vector<TriggerEvent> events;

    [[nodiscard]] const TriggerEvent* FindEvent(TriggerEventType type) const;
};

[[nodiscard]] std::array<CollisionBox, kTriggerCollisionBoxCount>
ComputeTriggerCollisionBoxes(const TriggerDesign& design, float angle);

[[nodiscard]] std::optional<TriggerBehaviorPackage>
BakeTriggerBehavior(const TriggerDesign& design, std::string* errorMessage = nullptr);

[[nodiscard]] std::string SerializeTriggerBehaviorJson(const TriggerBehaviorPackage& package);

bool SaveTriggerBehaviorJson(
    const TriggerBehaviorPackage& package,
    const std::filesystem::path& path,
    std::string* errorMessage = nullptr);

} // namespace gunforge
