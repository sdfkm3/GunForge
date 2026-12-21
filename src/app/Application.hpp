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
    bool spentCaseInChamber_ = false;
    EjectedCaseFx ejectedCase_{};
    float firedFlash_ = 0.0f;
    float cycleFlash_ = 0.0f;
    bool lastFireWasLive_ = false;
    float physicsAccumulator_ = 0.0f;
};

} // namespace gunforge
