#pragma once

#include <memory>
#include <optional>
#include <string>

#include "modules/HammerModule.hpp"
#include "modules/TriggerModule.hpp"

namespace gunforge
{

struct Blueprint3DBakeEvents
{
    std::optional<TriggerBehaviorPackage> triggerPackage;
    std::optional<HammerBehaviorPackage> hammerPackage;
    bool applyTriggerToPrototype = false;
    bool applyHammerToPrototype = false;
    std::string message;
    bool success = false;
};

// The 3D solid blueprint workspace hosted inside PackageStudio. It owns the
// editable orthographic sketch, the live BlueprintSolid3D mesh and the orbit
// preview. All geometry comes from BuildExtrudedBlueprintMesh().
class Blueprint3DWorkbench
{
public:
    Blueprint3DWorkbench();
    ~Blueprint3DWorkbench();

    Blueprint3DWorkbench(const Blueprint3DWorkbench&) = delete;
    Blueprint3DWorkbench& operator=(const Blueprint3DWorkbench&) = delete;

    void Initialize();
    void Shutdown();

    // Resets the editable solid to the default three-prong receiver cradle.
    void ResetDefault();

    // Left-hand parameter panel. Safe to call before DrawWorkspace().
    bool DrawParams();

    // Draws the 3D preview, both fixed orthographic sketch editors and the
    // live mesh read-out into the remaining right-hand region.
    void DrawWorkspace(float availableHeight);

    // Used by the in-process --capture release smoke run to demonstrate a
    // visible contour edit. Goes through the same snapping/rebuild path as a
    // pointer edit.
    void ApplyCaptureScenario(const std::string& scenario);

    // Behavior packages baked from the XY-projected assembly are consumed by
    // PackageStudio after drawing the panel.
    [[nodiscard]] Blueprint3DBakeEvents TakeBakeEvents();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gunforge
