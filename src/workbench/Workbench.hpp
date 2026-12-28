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
    UseRealtimeFireGroup,
    UseRealtimeFireLinkGroup,
    UseBakedFireGroup,
    RealtimeCockHammer,
    RealtimePullTrigger,
    RealtimeReleaseTrigger,
    RealtimeReset,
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

struct RealtimeFireView
{
    bool active = false;
    bool available = false;
    std::string hammerState;
    std::string triggerState;
    std::string pinState;
    std::string lastEventName;
    std::string notice;
    float timeSeconds = 0.0f;
    float hammerAngle = 0.0f;
    float triggerAngle = 0.0f;
    float searAngle = 0.0f;
    float pinOffset = 0.0f;
    float triggerPinX = 0.0f;
    float triggerPinY = 0.0f;
    float searPinX = 0.0f;
    float searPinY = 0.0f;
    float linkDistance = 0.0f;
    float linkRestLength = 0.0f;
    float triggerPivotX = -0.85f;
    float triggerPivotY = 0.66f;
    float triggerLength = 0.40f;
    float searPivotX = -1.85f;
    float searPivotY = 0.70f;
    float searLength = 0.70f;
    float hammerPivotX = -1.35f;
    float hammerPivotY = 1.00f;
    float hammerLength = 0.50f;
    bool linkExperiment = false;
    bool linkGeometryValid = false;
    unsigned int eventCount = 0;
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
                          const BulletModuleView& bulletView,
                          const RealtimeFireView& realtimeFireView);
    void Shutdown();

private:
    bool initialized_ = false;
    bool firstDraw_ = true;
};

} // namespace gunforge
