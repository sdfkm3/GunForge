#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "modules/HammerModule.hpp"
#include "modules/PaintedPartAssembly.hpp"

namespace gunforge
{

class PaintedPartAssembly;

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

    // Optional 0.8.2 blueprint artwork: the trigger package preview/runtime
    // draws the authored blueprint shapes and turns the authored collision
    // boxes around blueprintPivot by (currentAngle - design.restAngle).
    bool usesBlueprintShape = false;
    float blueprintPivotX = 0.0f;
    float blueprintPivotY = 0.0f;
    std::vector<BlueprintShape> blueprintShapes;
    std::vector<PaintCollisionBox> blueprintBoxes;
    // Closed line-art loops (such as the exact XY silhouette projected from a
    // 3D solid) can also provide a filled 2D model in the prototype. Triangles
    // index blueprintFillPolygon; both are empty for legacy packages.
    std::vector<std::pair<float, float>> blueprintFillPolygon;
    std::vector<std::array<int, 3>> blueprintFillTriangles;

    std::vector<TriggerFrame> frames;
    std::vector<TriggerEvent> events;

    [[nodiscard]] const TriggerEvent* FindEvent(TriggerEventType type) const;
};

// Optional visualization trace for a blueprint trigger bake attempt. It records
// which preflight conditions passed and, once the isolated Jolt simulation
// starts, the complete angle-vs-time sweep even when the bake fails.
struct TriggerBakeSample
{
    float timeSeconds = 0.0f;
    float angle = 0.0f;
    float progress = 0.0f;
    bool returning = false;
};

struct TriggerBakeDiagnostics
{
    bool triggerPartFound = false;
    bool hasCollisionBoxes = false;
    bool triggerMovable = false;
    bool hasFrameHinge = false;
    bool hasReturnSpring = false;
    bool pressEndpointValid = false;
    bool restPoseValid = false;
    bool profileValid = false;
    bool readyToSimulate = false;
    bool simulated = false;
    bool crossedBreak = false;
    bool reachedPulled = false;
    bool returnedToRest = false;
    bool succeeded = false;

    int triggerPartId = 0;
    int pivotEndpointId = 0;
    int pressEndpointId = 0;
    float pivotX = 0.0f;
    float pivotY = 0.0f;
    float pressX = 0.0f;
    float pressY = 0.0f;
    float leverLength = 0.0f;
    float restAngle = 0.0f;
    float pulledAngle = 0.0f;
    float breakAngle = 0.0f;
    float deepestAngle = 0.0f;
    float finalAngle = 0.0f;
    float pullDurationSeconds = 0.0f;
    float returnDurationSeconds = 0.0f;
    std::vector<TriggerBakeSample> samples;
};

[[nodiscard]] std::array<CollisionBox, kTriggerCollisionBoxCount>
ComputeTriggerCollisionBoxes(const TriggerDesign& design, float angle);

[[nodiscard]] std::optional<TriggerBehaviorPackage>
BakeTriggerBehavior(const TriggerDesign& design, std::string* errorMessage = nullptr);

// Blueprint-designed trigger: a drawn trigger plate hinged to the frame and
// returned by a real painted axial spring. The package is baked from a
// 480 Hz PaintedPartAssembly run (finger force pulls the hinge, then releases;
// Break/Pulled/Reset are sampled from the resulting rigid-body motion).
[[nodiscard]] TriggerDesign MakeBlueprintTriggerDesign();
[[nodiscard]] std::optional<TriggerBehaviorPackage>
BakeBlueprintTriggerBehavior(const TriggerDesign& profile, std::string* errorMessage = nullptr);

// Direct studio path: bake a trigger package from the currently authored
// blueprint assembly. triggerPartId must have a frame hinge, a return spring
// (spring connected to another/fixed part) and at least two endpoints. The
// press point is pressEndpointId, or 0 to pick the endpoint farthest from the
// hinge. The design profile is derived from the actual pivot, press distance,
// mass and initial angle of the drawn part.
[[nodiscard]] std::optional<TriggerBehaviorPackage>
BakeBlueprintTriggerBehaviorFromAssembly(const PaintedPartAssembly& source,
    int triggerPartId, int pressEndpointId, float pullMagnitudeRadians,
    float breakProgress, float fingerForceNewtons, TriggerDesign* outDesign = nullptr,
    std::string* errorMessage = nullptr,
    TriggerBakeDiagnostics* outDiagnostics = nullptr);

[[nodiscard]] std::string SerializeTriggerBehaviorJson(const TriggerBehaviorPackage& package);

bool SaveTriggerBehaviorJson(
    const TriggerBehaviorPackage& package,
    const std::filesystem::path& path,
    std::string* errorMessage = nullptr);

} // namespace gunforge
