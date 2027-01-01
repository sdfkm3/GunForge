#pragma once

#include <memory>
#include <string>

namespace gunforge
{

struct HammerBehaviorPackage;
struct BoltGroupBehaviorPackage;
struct TriggerBehaviorPackage;
struct BulletBehaviorPackage;

enum class PackageStudioCommand
{
    None,
    BackToPrototype,
    ApplyHammerPackage,
    ApplyBoltGroupPackage,
    ApplyTriggerPackage,
    ApplyBulletPackage,
};

// Full-screen "Behavior Package Studio": edit module parameters, bake a
// package with the isolated solvers, scrub/play its 2D collision-proxy
// preview, inspect events, and export JSON.
class PackageStudio
{
public:
    PackageStudio();
    ~PackageStudio();

    bool Initialize();
    void Shutdown();
    // Called when the studio is entered. Bakes a default sample on first use.
    void Open();
    // Opens the true 3D solid workspace without touching the legacy 2D
    // blueprint page or its PaintedPartAssembly document.
    void OpenBlueprint3D();
    void RunBlueprint3DCaptureScenario(const std::string& scenario);

    PackageStudioCommand Draw();
    [[nodiscard]] const HammerBehaviorPackage* GetHammerPackage() const;
    [[nodiscard]] const BoltGroupBehaviorPackage* GetBoltGroupPackage() const;
    [[nodiscard]] const TriggerBehaviorPackage* GetTriggerPackage() const;
    [[nodiscard]] const BulletBehaviorPackage* GetBulletPackage() const;
    void ShowApplyFeedback(const std::string& message, bool success);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gunforge
