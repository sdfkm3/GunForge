#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "modules/PaintedPartAssembly.hpp"

namespace gunforge
{

// ---------------------------------------------------------------------------
// Hammer behavior package (first modular "bake" experiment)
//
// The hammer is designed and solved on its own: a dynamic lever on a Jolt
// hinge, driven by a velocity motor while cocking and by a spring/damper
// torque after release. The result is an immutable, phase-indexed package that
// a later full-gun simulation can replay without owning the hammer's internal
// rigid body or constraints.
// ---------------------------------------------------------------------------

struct HammerDesign
{
    float pivotX = -1.35f;
    float pivotY = 1.0f;
    float length = 0.5f;
    float halfHeight = 0.05f;
    float halfDepth = 0.08f;
    float mass = 0.5f;

    float restAngle = -0.35f;
    float cockedAngle = 2.1f;

    float springStiffness = 4.0f; // N*m/rad, torque = -k*(angle-rest) - c*omega
    float springDamping = 0.45f;  // N*m*s/rad (damped, falls quickly)
    float cockingSpeed = 7.0f;    // rad/s, external cocking motor
    float holdSeconds = 0.08f;    // time spent latched at the cocked notch
    float settleSeconds = 0.50f;  // post-impact observation window
    int sampleRate = 480;         // Hz, also the baker's fixed physics rate
};

enum class HammerPhase
{
    Cocking,
    Cocked,
    Falling,
    Settling,
};

const char* ToString(HammerPhase phase);

enum class HammerEventType
{
    Cocked,
    Released,
    RestImpact,
    Settled,
};

const char* ToString(HammerEventType type);

// World-space oriented box. Rotation is only around Z; in 3D terms this is a
// box whose local axes are rotated in the XY plane and remain axis-aligned in Z.
struct CollisionBox
{
    float centerX = 0.0f;
    float centerY = 0.0f;
    float centerZ = 0.0f;
    float halfX = 0.0f;
    float halfY = 0.0f;
    float halfZ = 0.0f;
    float rotationZ = 0.0f;
};

constexpr int kHammerCollisionBoxCount = 2;

enum class HammerProxyIndex
{
    Shank = 0,
    Head = 1,
};

struct HammerFrame
{
    float timeSeconds = 0.0f;
    HammerPhase phase = HammerPhase::Cocking;
    float phaseProgress = 0.0f; // 0..1 inside the current phase
    float angle = 0.0f;         // radians, absolute around hinge Z
    float angularVelocity = 0.0f;
    std::array<CollisionBox, kHammerCollisionBoxCount> collisionBoxes{};
};

struct HammerEvent
{
    float timeSeconds = 0.0f;
    HammerEventType type = HammerEventType::Cocked;
    HammerPhase phase = HammerPhase::Cocking;
    float phaseProgress = 0.0f;
    float angularVelocity = 0.0f;
};

struct HammerBehaviorPackage
{
    static constexpr const char* kFormat = "gunforge.hammer-behavior";
    static constexpr int kVersion = 1;

    HammerDesign design{};
    std::uint32_t designHash = 0;
    float fixedDeltaSeconds = 0.0f;
    float durationSeconds = 0.0f;

    // Signed angular velocity just before the hinge's rest stop is reached.
    // For the default falling direction this value is negative.
    float impactAngularVelocity = 0.0f;

    // 0.9.2 blueprint-authored hammer artwork. Physics/events stay in the
    // existing HammerDesign/Jolt baker; preview and prototype can render the
    // actually designed shapes and boxes when usesBlueprintShape is true.
    bool usesBlueprintShape = false;
    float blueprintPivotX = 0.0f;
    float blueprintPivotY = 0.0f;
    std::vector<BlueprintShape> blueprintShapes;
    std::vector<PaintCollisionBox> blueprintBoxes;

    std::vector<HammerFrame> frames;
    std::vector<HammerEvent> events;

    [[nodiscard]] const HammerEvent* FindEvent(HammerEventType type) const;
};

// Computes the two world-space proxy boxes from a lever design and its angle:
// 0 = lever shank, 1 = hammer head. These are the same boxes stored per frame,
// so the playback layer can also interpolate them for arbitrary sample times.
[[nodiscard]] std::array<CollisionBox, kHammerCollisionBoxCount>
ComputeHammerCollisionBoxes(const HammerDesign& design, float angle);

// Runs the hammer's isolated full-physics cycle. Returns nullopt and fills
// errorMessage when the design is invalid or the simulated cycle gets stuck.
[[nodiscard]] std::optional<HammerBehaviorPackage>
BakeHammerBehavior(const HammerDesign& design, std::string* errorMessage = nullptr);

// Blueprint-authored hammer: derive pivot/head lever/mass/rest angle from the
// drawn assembly and bake through the full Jolt hammer cycle. The returned
// package carries the authored artwork for preview/prototype rendering.
[[nodiscard]] std::optional<HammerBehaviorPackage> BakeBlueprintHammerBehaviorFromAssembly(
    const PaintedPartAssembly& source, int hammerPartId, float springStiffness,
    float springDamping, float cockingSweepRadians, float holdSeconds,
    float settleSeconds, HammerDesign* outDesign = nullptr,
    std::string* errorMessage = nullptr);

// Human-readable, deterministic JSON suitable for inspecting the behavior
// package outside C++ (frames, collision boxes, events, solver metadata).
[[nodiscard]] std::string SerializeHammerBehaviorJson(const HammerBehaviorPackage& package);

bool SaveHammerBehaviorJson(
    const HammerBehaviorPackage& package,
    const std::filesystem::path& path,
    std::string* errorMessage = nullptr);

} // namespace gunforge
