#pragma once

#include <memory>
#include <optional>
#include <string>

#include "raylib.h"

#include "mechanism/FiringCycle.hpp"
#include "mechanism/MechanismTuning.hpp"
#include "modules/BoltGroupAssembly.hpp"
#include "modules/BoltModule.hpp"
#include "modules/BulletAssembly.hpp"
#include "modules/BulletModule.hpp"
#include "modules/HammerAssembly.hpp"
#include "modules/HammerModule.hpp"
#include "modules/RealtimeFireMechanism.hpp"
#include "modules/TriggerAssembly.hpp"
#include "modules/TriggerModule.hpp"
#include "physics/PhysicsWorld.hpp"
#include "workbench/PackageStudio.hpp"
#include "workbench/Workbench.hpp"

namespace gunforge
{

struct AppSettings
{
    int windowWidth = 1280;
    int windowHeight = 720;
    const char* windowTitle = "GunForge - 枪械机构原型";
    bool enableVsync = true;
    // In-process release smoke verification: open the 3D blueprint workspace,
    // optionally apply a visible edit and save a real framebuffer screenshot.
    bool startInBlueprint3DStudio = false;
    std::string captureScreenshotPath;
    int captureAfterFrames = 10;
    std::string captureScenario;
};

class Application
{
public:
    bool Initialize(const AppSettings& settings);
    int Run();
    void Shutdown();

private:
    struct PrototypeToggles
    {
        bool roundChambered = false;
        bool boltLocked = false;
        bool hammerCocked = false;
        bool boltUnlocked = false;
        bool caseExtracted = false;
        bool caseEjected = false;
    };

    struct EjectedCaseFx
    {
        bool active = false;
        float age = 0.0f;
        float lifetime = 1.2f;
        Vector3 position{};
        Vector3 velocity{};
        float spinDegrees = 0.0f;
        float spinSpeedDegrees = 0.0f;
        bool spent = true;
    };

    MechanismStepInput BuildMechanismInput();
    void RefreshInputFromMechanism(MechanismStepInput& input);
    void UpdatePhysicalReadbacks();
    void ApplyTuningToPhysics();
    void HandleMechanismResult(const MechanismStepResult& result);
    void UpdateEjectedCase(float frameDelta);
    void SpawnEjectedCase(bool spent);
    [[nodiscard]] bool IsBakedHammerActive() const;
    bool ActivateBakedHammer();
    bool ApplyHammerPackageToPrototype(const HammerBehaviorPackage& package);
    void UseLiveHammer();
    void ResetBakedHammer();
    bool CockBakedHammer();
    bool ReleaseBakedHammer(bool allowFiring);
    void AdvanceBakedHammer(float deltaSeconds);
    void HandleBakedHammerToggle();
    [[nodiscard]] bool IsBakedBoltActive() const;
    bool ActivateBakedBoltGroup();
    bool ApplyBoltGroupPackageToPrototype(const BoltGroupBehaviorPackage& package);
    void UseLiveBolt();
    void ResetBakedBoltGroup();
    bool OpenBakedBolt();
    bool CloseBakedBolt();
    void AdvanceBakedBoltGroup(float deltaSeconds);
    [[nodiscard]] BoltModuleView BuildBoltModuleView() const;
    [[nodiscard]] bool IsBakedTriggerActive() const;
    bool ActivateBakedTrigger();
    bool ApplyTriggerPackageToPrototype(const TriggerBehaviorPackage& package);
    void UseLiveTrigger();
    void ResetBakedTrigger();
    bool PullBakedTrigger();
    bool ReleaseBakedTrigger();
    void AdvanceBakedTrigger(float deltaSeconds);
    [[nodiscard]] TriggerModuleView BuildTriggerModuleView() const;
    [[nodiscard]] bool IsBakedBulletActive() const;
    bool ActivateBakedBullet();
    bool ApplyBulletPackageToPrototype(const BulletBehaviorPackage& package);
    void UseLiveBullet();
    bool LaunchBakedBullet();
    void ResetBakedBullet();
    void AdvanceBakedBullet(float deltaSeconds);
    [[nodiscard]] BulletModuleView BuildBulletModuleView() const;
    [[nodiscard]] bool IsRealtimeFireActive() const;
    bool ActivateRealtimeFireGroup();
    bool SwitchRealtimeFireGroup(bool linkExperiment);
    void DeactivateRealtimeFireGroup();
    bool CockRealtimeHammer();
    bool PullRealtimeTrigger();
    bool ReleaseRealtimeTrigger();
    void ResetRealtimeFireGroup();
    void AdvanceRealtimeFireGroup(float deltaSeconds);
    void HandleRealtimeHammerToggle();
    [[nodiscard]] RealtimeFireView BuildRealtimeFireView() const;
    void HandleWorkbenchCommand(WorkbenchCommand command);
    [[nodiscard]] HammerModuleView BuildHammerModuleView() const;
    void HandleBoltMouseDrag();
    void HandleHammerMouseDrag();
    void UpdateCameraOrbit();
    [[nodiscard]] bool IsMouseOverBolt() const;
    [[nodiscard]] bool IsMouseOverHammer() const;
    [[nodiscard]] float GetBoltPlanePixelsPerWorldUnit() const;
    [[nodiscard]] Vector2 GetHammerTipWorld() const;

    AppSettings settings_{};
    bool initialized_ = false;

    PhysicsWorld physicsWorld_;
    FiringCycle firingCycle_;
    Workbench workbench_;
    PackageStudio packageStudio_;
    bool studioOpen_ = false;
    MechanismStepResult lastResult_{};

    PrototypeToggles toggles_{};
    MechanismTuning tuning_{};
    Camera3D camera_{};
    unsigned int boltBodyHandle_ = 0;
    bool boltPhysicsActive_ = false;
    float boltServoTargetX_ = 0.0f;
    float boltServoMaxSpeed_ = 0.0f;
    bool boltServoActive_ = false;
    unsigned int hammerBodyHandle_ = 0;
    bool hammerPhysicsActive_ = false;
    Font chineseFont_{};
    bool chineseFontLoaded_ = false;
    float cameraYaw_ = 0.708f;
    float cameraPitch_ = 0.31f;
    float cameraDistance_ = 9.7f;
    bool orbiting_ = false;
    float boltPositionX_ = -0.15f;
    bool boltDragging_ = false;
    float previousMouseX_ = 0.0f;
    float hammerAngle_ = -0.35f;
    float hammerReferenceAngle_ = -0.35f;
    float hammerTargetAngle_ = -0.35f;
    bool hammerDragging_ = false;
    bool hammerFalling_ = false;
    bool bakedHammerActive_ = false;
    HammerBehaviorPackage hammerPackage_{};
    std::optional<HammerAssembly> hammerAssembly_;
    std::string hammerModuleNotice_;
    bool bakedShotPending_ = false;
    bool bakedPrimerPulse_ = false;
    bool bakedBoltActive_ = false;
    BoltGroupBehaviorPackage boltPackage_{};
    std::optional<BoltGroupAssembly> boltAssembly_;
    std::string boltModuleNotice_;
    bool bakedTriggerActive_ = false;
    TriggerBehaviorPackage triggerPackage_{};
    std::optional<TriggerAssembly> triggerAssembly_;
    std::string triggerModuleNotice_;
    bool triggerBreakPulse_ = false;
    bool triggerKeyPulled_ = false;
    bool bakedBulletActive_ = false;
    BulletBehaviorPackage bulletPackage_{};
    std::optional<BulletAssembly> bulletAssembly_;
    std::string bulletModuleNotice_;
    std::unique_ptr<RealtimeFireMechanism> realtimeFire_;
    bool realtimeFireActive_ = false;
    bool realtimeLinkExperiment_ = false;
    std::size_t realtimeEventCursor_ = 0;
    std::string realtimeFireNotice_;
    bool spentCaseInChamber_ = false;
    EjectedCaseFx ejectedCase_{};
    float firedFlash_ = 0.0f;
    float cycleFlash_ = 0.0f;
    bool lastFireWasLive_ = false;
    float physicsAccumulator_ = 0.0f;
};

} // namespace gunforge
