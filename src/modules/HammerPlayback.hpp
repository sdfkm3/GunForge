#pragma once

#include <array>
#include <optional>

#include "modules/HammerModule.hpp"

namespace gunforge
{

// Interpolated sampled-data playback of a behavior package. This layer does
// not step any rigid bodies: it only reads the baked angle/velocity track and
// regenerates the phase-dependent proxy boxes.
struct HammerPlaybackPose
{
    float timeSeconds = 0.0f;
    float angle = 0.0f;
    float angularVelocity = 0.0f;
    std::array<CollisionBox, kHammerCollisionBoxCount> collisionBoxes{};
    std::vector<CollisionBox> blueprintBoxes;
};

[[nodiscard]] std::optional<HammerPlaybackPose>
EvaluateHammerPlayback(const HammerBehaviorPackage& package, double timeSeconds);

// 2D separating-axis overlap test for XY-rotated boxes plus a Z interval check.
[[nodiscard]] bool CollisionBoxesOverlap(const CollisionBox& a, const CollisionBox& b);

// A sample external "firing pin" block used by the demo and tests to show how
// an assembler can consume the hammer's exported head proxy. It is placed near
// the default hammer's rest position; a different design should supply its own
// interface box from the neighbouring module.
[[nodiscard]] const CollisionBox& DefaultHammerFiringPinProbe();
// Builds the same thin, rest-face-aligned firing-pin interface proxy for any
// hammer design. The full-gun assembler can use this until a real firing-pin
// module supplies its own neighbour proxy.
[[nodiscard]] CollisionBox MakeHammerFiringPinProbe(const HammerDesign& design);

// Scans the non-physics playback after startTimeSeconds and returns the first
// time at which the exported hammer head proxy overlaps externalBox.
// The returned time is refined by binary search between playback samples.
[[nodiscard]] std::optional<float> PredictHammerStrikeFromProxy(
    const HammerBehaviorPackage& package,
    const CollisionBox& externalBox,
    float startTimeSeconds);

} // namespace gunforge
