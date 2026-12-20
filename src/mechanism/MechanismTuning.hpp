#pragma once

namespace gunforge
{

// Runtime-tunable mechanism dimensions, editable from the workbench UI.
// Rendering, dragging, snapping and the firing-cycle mapping all read
// from this single source so sliders update the whole model live.
struct MechanismTuning
{
    // Bolt travel (world units along X)
    float boltForwardX = -0.15f;
    float boltRearX = -0.75f;
    // Position thresholds inside the travel
    float boltForwardThreshold = -0.30f;
    float boltUnlockedThreshold = -0.60f;
    float boltSnapRange = 0.06f;

    // Hammer swing (radians around the pivot, 0 = pointing at +X)
    float hammerRestAngle = -0.35f;
    float hammerCockedAngle = 2.1f;
    float hammerCockThreshold = 1.8f;
};

} // namespace gunforge
