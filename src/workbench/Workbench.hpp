#pragma once

#include <string>

#include "mechanism/MechanismTuning.hpp"

namespace gunforge
{

enum class WorkbenchCommand
{
    None,
    UseLiveHammer,
    UseBakedHammer,
    ResetHammerModule,
    CockHammerModule,
    ReleaseHammerModule,
    RebakeModules,
    UseLiveBolt,
    UseBakedBolt,
    ResetBoltModule,
    OpenBoltModule,
    CloseBoltModule,
    OpenPackageStudio,
    PullTriggerModule,
    ReleaseTriggerModule,
    ResetTriggerModule,
    UseLiveTrigger,
    UseBakedTrigger,
    LaunchBulletModule,
    ResetBulletModule,
    UseLiveBullet,
    UseBakedBullet,
};

struct HammerModuleView
{
    bool bakedActive = false;
    bool available = false;
    std::string stateName;
    std::string lastEventName;
    std::string notice;
    float hostTimeSeconds = 0.0f;
    float cycleTimeSeconds = 0.0f;
    float plannedStrikeSeconds = -1.0f;
    unsigned int eventCount = 0;
};

struct BoltModuleView
{
    bool bakedActive = false;
    bool available = false;
    std::string stateName;
    std::string lastEventName;
    std::string notice;
    float boltX = 0.0f;
    float pinOffset = 0.0f;
    float hostTimeSeconds = 0.0f;
    unsigned int eventCount = 0;
    bool canOpen = false;
    bool canClose = false;
};

struct TriggerModuleView
{
    bool bakedActive = false;
    bool available = false;
    std::string stateName;
    std::string lastEventName;
    std::string notice;
    float hostTimeSeconds = 0.0f;
    float cycleTimeSeconds = 0.0f;
    unsigned int eventCount = 0;
    bool canPull = false;
    bool canRelease = false;
};

struct BulletModuleView
{
    bool bakedActive = false;
    bool available = false;
    std::string stateName;
    std::string lastEventName;
    std::string notice;
    float bulletX = 0.0f;
    float bulletVelocityX = 0.0f;
    float hostTimeSeconds = 0.0f;
    unsigned int eventCount = 0;
    bool canLaunch = false;
};

class Workbench
{
public:
    bool Initialize();
    WorkbenchCommand Draw(const std::string& stateName,
                          unsigned int completedCycles,
                          float timeInState,
                          MechanismTuning& tuning,
                          const HammerModuleView& hammerView,
                          const BoltModuleView& boltView,
                          const TriggerModuleView& triggerView,
                          const BulletModuleView& bulletView);
    void Shutdown();

private:
    bool initialized_ = false;
    bool firstDraw_ = true;
};

} // namespace gunforge
