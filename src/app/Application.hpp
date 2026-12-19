#pragma once

#include "mechanism/FiringCycle.hpp"
#include "physics/PhysicsWorld.hpp"
#include "workbench/Workbench.hpp"

namespace gunforge
{

struct AppSettings
{
    int windowWidth = 1280;
    int windowHeight = 720;
    const char* windowTitle = "GunForge - Mechanism Prototype";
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
        bool boltForward = false;
        bool boltLocked = false;
        bool hammerCocked = false;
        bool boltUnlocked = false;
        bool caseExtracted = false;
        bool caseEjected = false;
    };

    MechanismStepInput BuildMechanismInput();

    AppSettings settings_{};
    bool initialized_ = false;

    PhysicsWorld physicsWorld_;
    FiringCycle firingCycle_;
    Workbench workbench_;
    MechanismStepResult lastResult_{};

    PrototypeToggles toggles_{};
    float physicsAccumulator_ = 0.0f;
};

} // namespace gunforge
