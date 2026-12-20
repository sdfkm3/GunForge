#pragma once

#include "raylib.h"

#include "mechanism/FiringCycle.hpp"
#include "mechanism/MechanismTuning.hpp"
#include "physics/PhysicsWorld.hpp"
#include "workbench/Workbench.hpp"

namespace gunforge
{

struct AppSettings
{
    int windowWidth = 1280;
    int windowHeight = 720;
    const char* windowTitle = "GunForge - 枪械机构原型";
    bool enableVsync = true;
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

    MechanismStepInput BuildMechanismInput();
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
    MechanismStepResult lastResult_{};

    PrototypeToggles toggles_{};
    MechanismTuning tuning_{};
    Camera3D camera_{};
    unsigned int boltBodyHandle_ = 0;
    bool boltPhysicsActive_ = false;
    float boltServoTargetX_ = 0.0f;
    bool boltServoActive_ = false;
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
    bool hammerDragging_ = false;
    bool hammerFalling_ = false;
    float physicsAccumulator_ = 0.0f;
};

} // namespace gunforge
