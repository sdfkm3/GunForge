#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "modules/HammerModule.hpp"

namespace gunforge
{

// Bullet / projectile behavior package. The bullet is a dynamic Jolt box on a
// world-X slider. A short propellant force accelerates it through the bore,
// then it coasts downrange through the muzzle to an end-of-interest point.
struct BulletDesign
{
    float startX = 0.25f;
    float muzzleX = 3.0f;
    float endX = 6.0f;

    float halfX = 0.085f;
    float halfY = 0.055f;
    float halfZ = 0.055f;
    float mass = 0.02f;

    float propulsionForce = 16.0f;    // N, applied at the bullet base
    float propulsionDuration = 0.04f; // s
    float dragCoefficient = 0.05f;    // N*s / world unit
    int sampleRate = 480;
};

enum class BulletPhase
{
    Accelerating,
    Coasting,
    Downrange,
};

const char* ToString(BulletPhase phase);

enum class BulletEventType
{
    Ignited,
    MuzzleExit,
    DownrangeEnd,
};

const char* ToString(BulletEventType type);

struct BulletFrame
{
    float timeSeconds = 0.0f;
    BulletPhase phase = BulletPhase::Accelerating;
    float phaseProgress = 0.0f;
    float bulletX = 0.0f;
    float bulletVelocityX = 0.0f;
    CollisionBox collisionBox{};
};

struct BulletEvent
{
    float timeSeconds = 0.0f;
    BulletEventType type = BulletEventType::Ignited;
    float velocityX = 0.0f;
};

struct BulletBehaviorPackage
{
    static constexpr const char* kFormat = "gunforge.bullet-behavior";
    static constexpr int kVersion = 1;

    BulletDesign design{};
    std::uint32_t designHash = 0;
    float fixedDeltaSeconds = 0.0f;
    float durationSeconds = 0.0f;
    float muzzleExitSeconds = 0.0f;
    float muzzleVelocityX = 0.0f;
    float downrangeEndSeconds = 0.0f;

    std::vector<BulletFrame> frames;
    std::vector<BulletEvent> events;

    [[nodiscard]] const BulletEvent* FindEvent(BulletEventType type) const;
};

[[nodiscard]] CollisionBox ComputeBulletCollisionBox(
    const BulletDesign& design,
    float bulletX);

[[nodiscard]] std::optional<BulletBehaviorPackage>
BakeBulletBehavior(const BulletDesign& design, std::string* errorMessage = nullptr);

[[nodiscard]] std::string SerializeBulletBehaviorJson(const BulletBehaviorPackage& package);

bool SaveBulletBehaviorJson(
    const BulletBehaviorPackage& package,
    const std::filesystem::path& path,
    std::string* errorMessage = nullptr);

} // namespace gunforge
