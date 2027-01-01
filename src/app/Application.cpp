#include "app/Application.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <utility>
#include <vector>

#include "raylib.h"
#include "rlgl.h"
#include "modules/HammerPlayback.hpp"
#include "render/MechanismColors.hpp"

namespace gunforge
{

namespace
{
constexpr float kFixedDeltaSeconds = 1.0f / 240.0f;
constexpr int kMaxPhysicsStepsPerFrame = 20;

constexpr float kBoltDragHalfWidthPixels = 42.0f;
constexpr float kBoltDragHalfHeightPixels = 42.0f;
constexpr float kBoltKnobHalfWidthPixels = 28.0f;
constexpr float kBoltKnobHalfHeightPixels = 28.0f;

// Hammer lever (pivot at receiver rear, rotates in the XY plane)
constexpr float kHammerPivotX = -1.35f;
constexpr float kHammerPivotY = 1.0f;
constexpr float kHammerLength = 0.5f;
constexpr float kHammerReturnSpeed = 6.0f;
constexpr float kHammerFallSpeed = 25.0f;
constexpr float kHammerDriveSpeed = 16.0f;
constexpr float kHammerLimitMargin = 0.06f;
constexpr float kHammerFinishTolerance = 0.03f;
constexpr float kHammerHalfGrabPixels = 30.0f;
constexpr float kBoltSnapSpeed = 4.0f;
constexpr float kBoltDragSpeed = 2.5f;
constexpr float kBoltLockedDragSpeed = 0.35f;
constexpr float kBoltServoDoneTolerance = 0.0025f;
constexpr float kChamberCenterX = 0.25f;
// Virtual grab point outside the receiver: the hammer tip sits inside
// the action at rest, so dragging is offered at this fixed marker too
constexpr float kHammerGrabProxyX = -1.75f;
constexpr float kHammerGrabProxyY = 1.0f;
constexpr float kHammerProxyHalfGrabPixels = 34.0f;
constexpr HammerDesign kDefaultHammerDesign{};
constexpr BoltGroupDesign kDefaultBoltGroupDesign{};
constexpr TriggerDesign kDefaultTriggerDesign{};

Color GetStateColor(const FiringCycleState state)
{
    switch (state)
    {
    case FiringCycleState::Empty:
        return GRAY;
    case FiringCycleState::Feeding:
        return ORANGE;
    case FiringCycleState::Chambering:
        return GOLD;
    case FiringCycleState::Locked:
        return SKYBLUE;
    case FiringCycleState::Cocked:
        return GREEN;
    case FiringCycleState::Firing:
        return RED;
    case FiringCycleState::Unlocking:
        return PURPLE;
    case FiringCycleState::Extracting:
        return VIOLET;
    case FiringCycleState::Ejecting:
        return BROWN;
    }

    return WHITE;
}

[[nodiscard]] bool IsStableCycleState(const FiringCycleState state)
{
    return state == FiringCycleState::Empty
        || state == FiringCycleState::Locked
        || state == FiringCycleState::Cocked;
}

[[nodiscard]] std::string FormatPackageHash(const std::uint32_t hash)
{
    char buffer[16]{};
    std::snprintf(buffer, sizeof(buffer), "0x%08X", hash);
    return buffer;
}

// Loads Noto Sans SC restricted to the codepoints the HUD actually uses,
// so the atlas stays small. Falls back to an unloaded (zero) Font.
Font LoadChineseHudFont()
{
    const char* texts[] = {
        "GunForge 机构原型",
        "状态：",
        "完成循环：",
        "击发：实弹",
        "击发：空击",
        "循环 +1",
        "击锤：行为包装配（碰撞盒）",
        "击锤：实时 Jolt 铰链",
        "击锤：实时物理 · 扳机与撞针共享 Jolt 世界",
        "枪机：行为包装配（含撞针）",
        "枪机：实时 Jolt 滑块",
        "扳机：行为包实时按键实时物理 | 子弹：行为包实时闪光",
        "四连杆实验 · 阻铁 扳机 击锤 连杆",
        "未知",
        "空仓",
        "进弹",
        "推弹入膛",
        "已闭锁",
        "已待击",
        "击发中",
        "开锁",
        "抽壳",
        "抛壳",
        "右键 环绕 | 滚轮 缩放 | 左键 拖枪机(实时模式) | B 枪机换端"
        " | R 装弹 | 按住 T 扣扳机 | H 击锤切换 | X 抽壳 | E 抛壳 | U 强制开锁",
        "完成一次击发循环",
        "实弹",
        "空击",
        "击发",
        "装填：",
        "无弹",
        "膛内有弹",
        "待发",
        "调试键：X 仅抽壳阶段有效 · E 仅抛壳阶段有效",
    };

    std::vector<int> codepoints;
    for (int c = 32; c < 127; ++c)
    {
        codepoints.push_back(c);
    }
    for (const char* text : texts)
    {
        int count = 0;
        int* loaded = LoadCodepoints(text, &count);
        codepoints.insert(codepoints.end(), loaded, loaded + count);
        UnloadCodepoints(loaded);
    }
    std::sort(codepoints.begin(), codepoints.end());
    codepoints.erase(std::unique(codepoints.begin(), codepoints.end()),
                     codepoints.end());

    const char* candidates[] = {
        "assets/fonts/NotoSansSC-Regular.ttf",
        "../assets/fonts/NotoSansSC-Regular.ttf",
        "../../assets/fonts/NotoSansSC-Regular.ttf",
    };
    for (const char* path : candidates)
    {
        if (FileExists(path))
        {
            return LoadFontEx(path, 24, codepoints.data(),
                              static_cast<int>(codepoints.size()));
        }
    }

    return Font{};
}

void DrawCollisionBoxWireframe(const CollisionBox& box, const Color color)
{
    rlPushMatrix();
    rlTranslatef(box.centerX, box.centerY, box.centerZ);
    rlRotatef(box.rotationZ * RAD2DEG, 0.0f, 0.0f, 1.0f);
    DrawCubeWires(
        {0.0f, 0.0f, 0.0f},
        box.halfX * 2.0f,
        box.halfY * 2.0f,
        box.halfZ * 2.0f,
        color);
    rlPopMatrix();
}
}

bool Application::Initialize(const AppSettings& settings)
{
    settings_ = settings;

    SetTraceLogLevel(LOG_ALL);
    InitWindow(settings_.windowWidth, settings_.windowHeight, settings_.windowTitle);
    // Esc is handled by the shell: it closes the studio overlay or exits the
    // prototype. Raylib's default exit key would otherwise close the window
    // while the user is only trying to leave the studio.
    SetExitKey(KEY_NULL);

    chineseFont_ = LoadChineseHudFont();
    chineseFontLoaded_ = chineseFont_.texture.id != 0;
    if (!chineseFontLoaded_)
    {
        TraceLog(LOG_WARNING, "Chinese HUD font not found, falling back to default font");
    }

    camera_ = Camera3D{};
    camera_.position = {6.0f, 4.0f, 7.0f};
    camera_.target = {0.0f, 1.0f, 0.0f};
    camera_.up = {0.0f, 1.0f, 0.0f};
    camera_.fovy = 45.0f;
    camera_.projection = CAMERA_PERSPECTIVE;

    if (settings_.enableVsync)
    {
        SetTargetFPS(60);
    }

    boltPositionX_ = tuning_.boltForwardX;
    hammerAngle_ = tuning_.hammerRestAngle;
    hammerReferenceAngle_ = tuning_.hammerRestAngle;
    hammerTargetAngle_ = tuning_.hammerRestAngle;

    PhysicsWorld::Settings physicsSettings{};
    physicsSettings.fixedStepsPerSecond = 240;
    if (!physicsWorld_.Initialize(physicsSettings))
    {
        CloseWindow();
        return false;
    }

    // Bolt -> dynamic box on a Jolt slider. The kinematic fallback keeps the
    // prototype usable if a platform refuses to create the body.
    unsigned int boltHandle = 0;
    if (physicsWorld_.CreateBoltBody(
            boltPositionX_,
            tuning_.boltRearX,
            tuning_.boltForwardX,
            0.25f,
            0.25f,
            0.8f,
            boltHandle))
    {
        boltBodyHandle_ = boltHandle;
        boltPhysicsActive_ = true;
    }

    // Hammer -> dynamic lever on a Jolt hinge around Z. The initial angle is
    // the hinge's absolute reference angle, so tuning can still move the rest
    // and cocked poses at runtime.
    unsigned int hammerHandle = 0;
    if (physicsWorld_.CreateHammerBody(
            kHammerPivotX,
            kHammerPivotY,
            kHammerLength,
            0.05f,
            0.08f,
            0.5f,
            hammerReferenceAngle_,
            hammerReferenceAngle_ - 0.25f,
            hammerReferenceAngle_ + 2.85f,
            hammerHandle))
    {
        hammerBodyHandle_ = hammerHandle;
        hammerPhysicsActive_ = true;
    }
    else
    {
        TraceLog(LOG_WARNING, "Hammer physics unavailable, using kinematic fallback");
    }
    ApplyTuningToPhysics();

    if (!workbench_.Initialize())
    {
        physicsWorld_.Shutdown();
        CloseWindow();
        return false;
    }
    if (!packageStudio_.Initialize())
    {
        workbench_.Shutdown();
        physicsWorld_.Shutdown();
        CloseWindow();
        return false;
    }

    firingCycle_.Reset();
    initialized_ = true;

    // The modular hammer experiment is the default experience: the main gun
    // still owns the bolt and cycle state machine, but its hammer is now
    // driven by the baked behavior package + external firing-pin contact.
    if (!ActivateBakedHammer())
    {
        TraceLog(LOG_WARNING, "Baked hammer unavailable, staying on live Jolt hammer: %s",
                 hammerModuleNotice_.c_str());
    }
    if (!ActivateBakedBoltGroup())
    {
        TraceLog(LOG_WARNING, "Baked bolt group unavailable, staying on live Jolt bolt: %s",
                 boltModuleNotice_.c_str());
    }
    if (!ActivateBakedTrigger())
    {
        TraceLog(LOG_WARNING, "Baked trigger unavailable, staying on live trigger input: %s",
                 triggerModuleNotice_.c_str());
    }
    if (!ActivateBakedBullet())
    {
        TraceLog(LOG_WARNING, "Baked bullet unavailable, staying on legacy muzzle flash: %s",
            bulletModuleNotice_.c_str());
    }
    if (settings_.startInBlueprint3DStudio)
    {
        studioOpen_ = true;
        packageStudio_.Open();
        packageStudio_.OpenBlueprint3D();
    }
    return true;
}

int Application::Run()
{
    if (!initialized_)
    {
        return 1;
    }

    int captureFrame = 0;
    const bool captureMode = !settings_.captureScreenshotPath.empty();
    bool captureAfterStudioApply = false;
    int captureAfterApplyFrame = 0;
    int triggerFireStage = 0;
    int triggerFireStageFrames = 0;
    bool captureTriggerFireReady = false;
    while (!WindowShouldClose())
    {
        const float frameDelta = GetFrameTime();
        if (studioOpen_)
        {
            if (captureMode && captureFrame < 8
                && settings_.captureScenario.rfind("pointer-", 0) == 0)
            {
                // Scripted pointer verification uses the real pointer/button
                // path; keep the capture window focused so Raylib feeds the
                // moved cursor position into ImGui.
                SetWindowFocused();
            }
            if (captureMode && captureFrame == 3 && !settings_.captureScenario.empty())
            {
                packageStudio_.RunBlueprint3DCaptureScenario(settings_.captureScenario);
            }
            BeginDrawing();
            ClearBackground({18, 20, 24, 255});
            const PackageStudioCommand studioCommand = packageStudio_.Draw();
            const bool takeCapture = captureMode
                && captureFrame + 1 >= settings_.captureAfterFrames;
            if (takeCapture)
            {
                TakeScreenshot(settings_.captureScreenshotPath.c_str());
            }
            EndDrawing();
            if (captureMode)
            {
                ++captureFrame;
                if (takeCapture)
                {
                    return 0;
                }
            }
            if (studioCommand == PackageStudioCommand::BackToPrototype)
            {
                studioOpen_ = false;
            }
            else if (studioCommand == PackageStudioCommand::ApplyHammerPackage)
            {
                const HammerBehaviorPackage* package = packageStudio_.GetHammerPackage();
                if (package == nullptr)
                {
                    packageStudio_.ShowApplyFeedback("没有可应用的击锤行为包。", false);
                }
                else if (ApplyHammerPackageToPrototype(*package))
                {
                    studioOpen_ = false;
                }
            }
            else if (studioCommand == PackageStudioCommand::ApplyBoltGroupPackage)
            {
                const BoltGroupBehaviorPackage* package =
                    packageStudio_.GetBoltGroupPackage();
                if (package == nullptr)
                {
                    packageStudio_.ShowApplyFeedback("没有可应用的枪机与撞针行为包。", false);
                }
                else if (ApplyBoltGroupPackageToPrototype(*package))
                {
                    studioOpen_ = false;
                }
            }
            else if (studioCommand == PackageStudioCommand::ApplyTriggerPackage)
            {
                const TriggerBehaviorPackage* package =
                    packageStudio_.GetTriggerPackage();
                if (package == nullptr)
                {
                    packageStudio_.ShowApplyFeedback("没有可应用的扳机行为包。", false);
                }
                else if (ApplyTriggerPackageToPrototype(*package))
                {
                    studioOpen_ = false;
                    if (captureMode && (settings_.captureScenario == "trigger-apply"
                            || settings_.captureScenario == "trigger-fire"
                            || settings_.captureScenario == "trigger-install"))
                    {
                        captureAfterStudioApply = true;
                    }
                }
            }
            else if (studioCommand == PackageStudioCommand::ApplyBulletPackage)
            {
                const BulletBehaviorPackage* package =
                    packageStudio_.GetBulletPackage();
                if (package == nullptr)
                {
                    packageStudio_.ShowApplyFeedback("没有可应用的子弹行为包。", false);
                }
                else if (ApplyBulletPackageToPrototype(*package))
                {
                    studioOpen_ = false;
                }
            }
            continue;
        }
        if (captureAfterStudioApply && settings_.captureScenario == "trigger-fire")
        {
            if (triggerFireStage == 0)
            {
                // Stage a live round, close/lock the bolt and cock the baked
                // hammer; wait for the physical hammer to reach its Cocked
                // latch before pulling the freshly installed 3D trigger.
                toggles_.roundChambered = true;
                toggles_.boltLocked = true;
                HandleWorkbenchCommand(WorkbenchCommand::CockHammerModule);
                triggerFireStage = 1;
                triggerFireStageFrames = 0;
            }
            else if (triggerFireStage == 1)
            {
                ++triggerFireStageFrames;
                if (hammerAssembly_
                    && hammerAssembly_->GetState() == HammerAssemblyState::Cocked
                    && firingCycle_.GetState() == FiringCycleState::Cocked)
                {
                    if (PullBakedTrigger())
                    {
                        AdvanceBakedTrigger(20.0f);
                        AdvanceBakedTrigger(20.0f);
                    }
                    triggerFireStage = 2;
                    triggerFireStageFrames = 0;
                }
                else if (triggerFireStageFrames > 600)
                {
                    captureTriggerFireReady = true;
                }
            }
            else if (triggerFireStage == 2 && !captureTriggerFireReady)
            {
                ++triggerFireStageFrames;
                captureTriggerFireReady = firedFlash_ > 0.10f
                    || lastResult_.state == FiringCycleState::Firing
                    || lastResult_.state == FiringCycleState::Unlocking
                    || triggerFireStageFrames > 300;
            }
        }
        else if (captureAfterStudioApply && settings_.captureScenario == "trigger-apply"
            && captureAfterApplyFrame == 0)
        {
            // Release smoke verification for the 3D->behavior-package->prototype
            // path: exercise the newly installed TriggerAssembly through a real
            // pull and both of its baked stages (Break, then Pulled/Held).
            if (PullBakedTrigger())
            {
                AdvanceBakedTrigger(20.0f);
                AdvanceBakedTrigger(20.0f);
            }
        }
        if (IsKeyPressed(KEY_F2))
        {
            studioOpen_ = true;
            packageStudio_.Open();
            continue;
        }
        if (IsKeyPressed(KEY_ESCAPE))
        {
            break;
        }
        firedFlash_ = std::max(0.0f, firedFlash_ - frameDelta);
        cycleFlash_ = std::max(0.0f, cycleFlash_ - frameDelta);
        UpdateEjectedCase(frameDelta);
        UpdateCameraOrbit();
        MechanismStepInput input = BuildMechanismInput();
        physicsAccumulator_ += frameDelta;

        int steps = 0;
        while (physicsAccumulator_ >= kFixedDeltaSeconds && steps < kMaxPhysicsStepsPerFrame)
        {
            if (!IsBakedBoltActive() && boltPhysicsActive_)
            {
                if (boltServoActive_)
                {
                    physicsWorld_.SetBodyServoTarget(
                        boltBodyHandle_, boltServoTargetX_, boltServoMaxSpeed_);
                }
                else
                {
                    physicsWorld_.StopBody(boltBodyHandle_);
                }
            }

            if (IsRealtimeFireActive())
            {
                // Shared realtime Jolt world: trigger, hammer and firing pin
                // are integrated and coupled inside this one call. No baked
                // hammer frame track is advanced in this mode.
                AdvanceRealtimeFireGroup(kFixedDeltaSeconds);
            }
            else if (bakedHammerActive_)
            {
                // Baked hammer: advance the cached module timeline, not the
                // Jolt hinge. A firing-pin proxy contact later in this step
                // is what feeds the logical hammer-strike pulse to the cycle.
                AdvanceBakedHammer(kFixedDeltaSeconds);
            }
            else
            {
                const float hammerSpeed = hammerFalling_
                    ? kHammerFallSpeed
                    : (hammerTargetAngle_ == tuning_.hammerRestAngle && !hammerDragging_
                           ? kHammerReturnSpeed
                           : kHammerDriveSpeed);
                if (hammerPhysicsActive_)
                {
                    physicsWorld_.SetHammerServoTarget(
                        hammerBodyHandle_, hammerTargetAngle_, hammerSpeed);
                }
                else
                {
                    const float maxDelta = hammerSpeed * kFixedDeltaSeconds;
                    hammerAngle_ += std::clamp(
                        hammerTargetAngle_ - hammerAngle_, -maxDelta, maxDelta);
                }
            }

            // Bolt-group timeline advances after the hammer so a hammer strike
            // in this step can launch the pin before the same step's refresh.
            AdvanceBakedBoltGroup(kFixedDeltaSeconds);
            // Trigger.Break may schedule hammer release in this very step;
            // RefreshInputFromMechanism then sees the resulting shot pending.
            if (!IsRealtimeFireActive())
            {
                AdvanceBakedTrigger(kFixedDeltaSeconds);
            }
            AdvanceBakedBullet(kFixedDeltaSeconds);

            RefreshInputFromMechanism(input);
            lastResult_ = firingCycle_.Update(input, kFixedDeltaSeconds);
            physicsWorld_.Step(kFixedDeltaSeconds);

            if (!IsBakedBoltActive() && boltPhysicsActive_ && boltServoActive_ && !boltDragging_
                && std::abs(physicsWorld_.GetBodyPositionX(boltBodyHandle_)
                            - boltServoTargetX_) <= kBoltServoDoneTolerance)
            {
                boltServoActive_ = false;
                physicsWorld_.StopBody(boltBodyHandle_);
            }

            RefreshInputFromMechanism(input);
            HandleMechanismResult(lastResult_);
            physicsAccumulator_ -= kFixedDeltaSeconds;
            ++steps;
        }

        if (steps == kMaxPhysicsStepsPerFrame)
        {
            physicsAccumulator_ = 0.0f;
        }

        UpdatePhysicalReadbacks();

        BeginDrawing();
        ClearBackground({18, 20, 24, 255});

        BeginMode3D(camera_);
        DrawGrid(20, 1.0f);

        // Test bench
        DrawCube({0.0f, 0.15f, 0.0f}, 5.0f, 0.3f, 3.0f, {42, 45, 52, 255});
        DrawCubeWires({0.0f, 0.15f, 0.0f}, 5.0f, 0.3f, 3.0f, DARKGRAY);

        // Barrel (receiver is drawn last: a transparent shell must not
        // depth-cull the internals behind its front wall)
        DrawCube({2.1f, 1.0f, 0.0f}, 1.8f, 0.24f, 0.24f, {90, 96, 106, 255});

        // Firing pin rides inside the bolt. In the baked bolt-group mode its
        // forward offset comes from the pin-strike track; in live mode the old
        // FiringCycle-driven visual fallback is kept.
        const bool hammerStriking = lastResult_.state == FiringCycleState::Firing;
        const bool realtimeFire = IsRealtimeFireActive() && realtimeFire_;
        const bool bakedBolt = IsBakedBoltActive();
        const BoltGroupDesign& boltRenderDesign =
            bakedBolt && boltAssembly_ ? boltPackage_.design : kDefaultBoltGroupDesign;
        const float boltClosedX = bakedBolt && boltAssembly_
            ? boltPackage_.design.closedX
            : tuning_.boltForwardX;
        const float boltOpenX = bakedBolt && boltAssembly_
            ? boltPackage_.design.openX
            : tuning_.boltRearX;
        bool pinInFlight = false;
        float pinForwardOffset = 0.0f;
        if (realtimeFire)
        {
            pinForwardOffset = realtimeFire_->GetPinOffset();
            pinInFlight = realtimeFire_->GetPinState() != RealtimePinState::Rest;
        }
        else if (bakedBolt && boltAssembly_)
        {
            pinForwardOffset = boltAssembly_->GetPinOffset();
            const BoltGroupState pinState = boltAssembly_->GetState();
            pinInFlight = pinState == BoltGroupState::PinDriving
                || pinState == BoltGroupState::PinReturning;
        }
        else
        {
            const float pinStrikeProgress =
                hammerStriking
                    ? std::max(0.0f, 1.0f - lastResult_.timeInState / 0.05f)
                    : 0.0f;
            pinForwardOffset = 0.12f * pinStrikeProgress;
            pinInFlight = hammerStriking;
        }
        const Vector3 pinCenter{
            boltPositionX_ + boltRenderDesign.pinRestLocalX + pinForwardOffset,
            1.0f,
            0.0f,
        };
        DrawCube(pinCenter,
                 boltRenderDesign.pinHalfX * 2.0f,
                 boltRenderDesign.pinHalfY * 2.0f,
                 boltRenderDesign.pinHalfZ * 2.0f,
                 pinInFlight ? RED : kColorFiringPin);

        // Bolt travel rail: always-on motion range indicator
        const Color railColor{kColorBolt.r, kColorBolt.g, kColorBolt.b, 110};
        DrawLine3D({boltOpenX, 1.0f, 0.35f}, {boltClosedX, 1.0f, 0.35f}, railColor);
        DrawLine3D({boltOpenX, 0.9f, 0.35f}, {boltOpenX, 1.1f, 0.35f}, railColor);
        DrawLine3D({boltClosedX, 0.9f, 0.35f}, {boltClosedX, 1.1f, 0.35f}, railColor);

        // Bolt body (inside receiver) + refined sub-parts
        const bool boltHovered = !bakedBolt && IsMouseOverBolt();
        const Color boltColor = kColorBolt;
        DrawCube({boltPositionX_, 1.0f, 0.0f},
                 boltRenderDesign.boltHalfX * 2.0f,
                 boltRenderDesign.boltHalfY * 2.0f,
                 boltRenderDesign.boltHalfZ * 2.0f, boltColor);
        DrawCubeWires({boltPositionX_, 1.0f, 0.0f},
                      boltRenderDesign.boltHalfX * 2.0f,
                      boltRenderDesign.boltHalfY * 2.0f,
                      boltRenderDesign.boltHalfZ * 2.0f,
                      boltHovered ? YELLOW : BLACK);

        // Locking lugs on the bolt face (engage the receiver raceway)
        const float lugX = boltPositionX_ + boltRenderDesign.boltHalfX * 0.71f;
        const float lugY = 1.0f + boltRenderDesign.boltHalfY + 0.02f;
        const float lugZ = boltRenderDesign.boltHalfZ * 0.60f;
        const float lugWidth = boltRenderDesign.boltHalfX * 0.53f;
        const float lugDepth = boltRenderDesign.boltHalfZ * 0.48f;
        DrawCube({lugX, lugY, lugZ}, lugWidth, 0.08f, lugDepth, boltColor);
        DrawCube({lugX, lugY, -lugZ}, lugWidth, 0.08f, lugDepth, boltColor);

        // Cocking piece riding at the bolt tail
        DrawCube({boltPositionX_ - boltRenderDesign.boltHalfX * 1.244f, 1.0f, 0.0f},
                 0.08f,
                 boltRenderDesign.boltHalfY * 1.2f,
                 boltRenderDesign.boltHalfZ * 1.2f, boltColor);

        // Bolt handle: rotates as the bolt moves (rotation = unlock angle)
        const float boltSpan = std::max(0.001f, boltClosedX - boltOpenX);
        const float boltProgress = std::clamp(
            (boltClosedX - boltPositionX_) / boltSpan,
            0.0f,
            1.0f);
        const float handleAngle = boltProgress * 1.3f;
        const Vector3 handleRoot{
            boltPositionX_ - boltRenderDesign.boltHalfX * 0.22f,
            1.0f + boltRenderDesign.boltHalfY * 0.20f,
            boltRenderDesign.boltHalfZ * 1.04f,
        };
        const Vector3 handleTip{
            handleRoot.x,
            handleRoot.y - 0.28f * std::cos(handleAngle),
            handleRoot.z + 0.28f * std::sin(handleAngle),
        };
        DrawLine3D(handleRoot, handleTip, boltHovered ? GOLD : boltColor);
        DrawSphere(handleTip, 0.07f, boltHovered ? GOLD : boltColor);

        // Charging handle stem + knob (grabbable)
        const float knobY = 1.0f + boltRenderDesign.handleLocalY;
        DrawCube({boltPositionX_, 1.0f + boltRenderDesign.handleLocalY * 0.65f, 0.0f},
                 boltRenderDesign.handleHalfX * 1.1f,
                 boltRenderDesign.handleLocalY * 0.42f,
                 boltRenderDesign.handleHalfZ * 1.1f, kColorBolt);
        DrawCube({boltPositionX_, knobY, 0.0f},
                 boltRenderDesign.handleHalfX * 2.0f,
                 boltRenderDesign.handleHalfY * 2.0f,
                 boltRenderDesign.handleHalfZ * 2.0f,
                 boltHovered ? GOLD : kColorBolt);
        DrawCubeWires({boltPositionX_, knobY, 0.0f},
                      boltRenderDesign.handleHalfX * 2.0f,
                      boltRenderDesign.handleHalfY * 2.0f,
                      boltRenderDesign.handleHalfZ * 2.0f,
                      boltHovered ? YELLOW : DARKGRAY);
        if (boltHovered)
        {
            DrawCubeWires({boltPositionX_, knobY, 0.0f},
                          boltRenderDesign.handleHalfX * 2.0f + 0.08f,
                          boltRenderDesign.handleHalfY * 2.0f + 0.08f,
                          boltRenderDesign.handleHalfZ * 2.0f + 0.08f, GOLD);
        }

        // Hammer lever: pivot at rear of receiver, thumb piece at the tip
        const bool bakedHammer = IsBakedHammerActive() && !realtimeFire;
        const HammerDesign& hammerRenderDesign = realtimeFire
            ? realtimeFire_->GetDesign().hammer
            : (bakedHammer && hammerAssembly_ ? hammerPackage_.design : kDefaultHammerDesign);
        const float hammerRestAngle = (bakedHammer || realtimeFire)
            ? hammerRenderDesign.restAngle
            : tuning_.hammerRestAngle;
        const float hammerCockedAngle = (bakedHammer || realtimeFire)
            ? hammerRenderDesign.cockedAngle
            : tuning_.hammerCockedAngle;
        const float hammerGrabX =
            hammerRenderDesign.pivotX - hammerRenderDesign.length * 0.8f;
        const float hammerGrabY = hammerRenderDesign.pivotY;
        const Vector2 hammerTip = GetHammerTipWorld();
        const Vector3 hammerPivot{
            hammerRenderDesign.pivotX, hammerRenderDesign.pivotY, 0.0f};
        const Vector3 hammerTip3{hammerTip.x, hammerTip.y, 0.0f};
        const bool hammerCocked = toggles_.hammerCocked;
        const Color hammerColor = kColorHammer;
        const bool hammerHovered =
            !bakedHammer && !realtimeFire && IsMouseOverHammer();

        // Hammer swing sector: always-on motion range indicator
        const Color sectorColor{kColorHammer.r, kColorHammer.g, kColorHammer.b, 110};
        constexpr int kSectorSegments = 24;
        for (int i = 0; i < kSectorSegments; ++i)
        {
            const float a0 = hammerRestAngle
                + (hammerCockedAngle - hammerRestAngle) * i / kSectorSegments;
            const float a1 = hammerRestAngle
                + (hammerCockedAngle - hammerRestAngle) * (i + 1) / kSectorSegments;
            DrawLine3D(
                {hammerRenderDesign.pivotX + hammerRenderDesign.length * std::cos(a0),
                 hammerRenderDesign.pivotY + hammerRenderDesign.length * std::sin(a0), 0.0f},
                {hammerRenderDesign.pivotX + hammerRenderDesign.length * std::cos(a1),
                 hammerRenderDesign.pivotY + hammerRenderDesign.length * std::sin(a1), 0.0f},
                sectorColor);
        }

        DrawSphere(hammerPivot, 0.07f, DARKGRAY);
        DrawLine3D(hammerPivot, hammerTip3, hammerColor);
        DrawSphere(hammerTip3, 0.1f, hammerHovered ? GOLD : hammerColor);
        if (hammerHovered)
        {
            DrawSphere(hammerTip3, 0.14f, Color{255, 215, 0, 90});
        }

        // External grab marker for the hammer (resting tip is inside the action)
        DrawSphere({hammerGrabX, hammerGrabY, 0.0f}, 0.09f,
                   hammerHovered ? GOLD : Color{180, 150, 60, 255});
        DrawLine3D(hammerPivot, {hammerGrabX, hammerGrabY, 0.0f},
                   Color{120, 105, 60, 255});

        // Baked hammer module: overlay the exported proxy boxes and the
        // neighbouring firing-pin proxy. These are not debug-only shapes: the
        // assembly runtime actually tests the head box against this pin box.
        if (bakedHammer && hammerAssembly_)
        {
            const HammerPlaybackPose& pose = hammerAssembly_->GetPose();
            const CollisionBox& pin = hammerAssembly_->GetFiringPinBox();
            const bool struckHighlight =
                hammerAssembly_->GetState() == HammerAssemblyState::Struck;
            bool pinContact = false;
            if (hammerPackage_.usesBlueprintShape)
            {
                for (const CollisionBox& box : pose.blueprintBoxes)
                {
                    pinContact = pinContact || CollisionBoxesOverlap(box, pin);
                    DrawCollisionBoxWireframe(box, struckHighlight ? RED : (pinContact ? ORANGE : GOLD));
                }
                const float delta = pose.angle - hammerPackage_.design.restAngle;
                const float cosine = std::cos(delta), sine = std::sin(delta);
                auto blueprintPoint = [&](const float x, const float y) {
                    const float dx = x - hammerPackage_.blueprintPivotX;
                    const float dy = y - hammerPackage_.blueprintPivotY;
                    return Vector3{hammerPackage_.blueprintPivotX + cosine * dx - sine * dy,
                        hammerPackage_.blueprintPivotY + sine * dx + cosine * dy, 0.065f};
                };
                for (const BlueprintShape& shape : hammerPackage_.blueprintShapes)
                {
                    const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                    if (shape.type == BlueprintShapeType::Line)
                        DrawLine3D(blueprintPoint(shape.startX, shape.startY), blueprintPoint(shape.endX, shape.endY), GOLD);
                    else if (shape.type == BlueprintShapeType::Rectangle)
                    {
                        const Vector3 a = blueprintPoint(shape.startX, shape.startY);
                        const Vector3 b = blueprintPoint(shape.endX, shape.startY);
                        const Vector3 c = blueprintPoint(shape.endX, shape.endY);
                        const Vector3 d = blueprintPoint(shape.startX, shape.endY);
                        DrawLine3D(a, b, GOLD); DrawLine3D(b, c, GOLD); DrawLine3D(c, d, GOLD); DrawLine3D(d, a, GOLD);
                    }
                    else
                    {
                        const float start = shape.type == BlueprintShapeType::Circle
                            ? 0.0f : std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                        const float sweep = shape.type == BlueprintShapeType::Circle ? 6.2831853f : shape.sweepAngle;
                        const int segments = std::clamp(static_cast<int>(std::ceil(std::abs(sweep) / 0.16f)), 8, 48);
                        Vector3 previous = blueprintPoint(shape.startX + radius * std::cos(start),
                            shape.startY + radius * std::sin(start));
                        for (int i = 1; i <= segments; ++i)
                        {
                            const float a = start + sweep * static_cast<float>(i) / static_cast<float>(segments);
                            const Vector3 current = blueprintPoint(shape.startX + radius * std::cos(a),
                                shape.startY + radius * std::sin(a));
                            DrawLine3D(previous, current, GOLD); previous = current;
                        }
                    }
                }
            }
            else
            {
                pinContact = CollisionBoxesOverlap(
                    pose.collisionBoxes[static_cast<std::size_t>(HammerProxyIndex::Head)], pin);
                DrawCollisionBoxWireframe(pose.collisionBoxes[static_cast<std::size_t>(HammerProxyIndex::Shank)], {90, 170, 255, 190});
                DrawCollisionBoxWireframe(pose.collisionBoxes[static_cast<std::size_t>(HammerProxyIndex::Head)],
                    struckHighlight ? RED : (pinContact ? ORANGE : GOLD));
            }
            DrawCollisionBoxWireframe(
                pin,
                struckHighlight ? RED : (pinContact ? ORANGE : Color{255, 140, 60, 255}));
        }

        if (realtimeFire)
        {
            const HammerDesign& liveHammer = realtimeFire_->GetDesign().hammer;
            const auto liveBoxes = ComputeHammerCollisionBoxes(
                liveHammer, realtimeFire_->GetHammerAngle());
            const CollisionBox livePinProbe = MakeHammerFiringPinProbe(liveHammer);
            const bool pinContact = CollisionBoxesOverlap(
                liveBoxes[static_cast<std::size_t>(HammerProxyIndex::Head)], livePinProbe);
            const bool struckHighlight =
                realtimeFire_->GetHammerState() == RealtimeHammerState::Struck;
            const bool fallingHighlight =
                realtimeFire_->GetHammerState() == RealtimeHammerState::Falling;
            DrawCollisionBoxWireframe(
                liveBoxes[static_cast<std::size_t>(HammerProxyIndex::Shank)],
                {90, 220, 170, 200});
            DrawCollisionBoxWireframe(
                liveBoxes[static_cast<std::size_t>(HammerProxyIndex::Head)],
                struckHighlight ? RED : (pinContact || fallingHighlight ? ORANGE : GOLD));
            DrawCollisionBoxWireframe(
                livePinProbe,
                struckHighlight ? RED : (pinContact ? ORANGE : Color{255, 140, 60, 255}));
        }

        if (bakedBolt && boltAssembly_)
        {
            const BoltGroupPose& pose = boltAssembly_->GetPose();
            const BoltGroupState boltState = boltAssembly_->GetState();
            if (!realtimeFire)
            {
                pinInFlight = boltState == BoltGroupState::PinDriving
                    || boltState == BoltGroupState::PinReturning;
            }
            DrawCollisionBoxWireframe(
                pose.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::Body)],
                {90, 170, 255, 190});
            DrawCollisionBoxWireframe(
                pose.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::Handle)],
                {120, 200, 255, 180});
            if (realtimeFire)
            {
                const CollisionBox livePinBox{
                    boltPositionX_ + boltRenderDesign.pinRestLocalX + pinForwardOffset,
                    1.0f,
                    0.0f,
                    boltRenderDesign.pinHalfX,
                    boltRenderDesign.pinHalfY,
                    boltRenderDesign.pinHalfZ,
                    0.0f,
                };
                DrawCollisionBoxWireframe(livePinBox, pinInFlight ? RED : GOLD);
            }
            else
            {
                DrawCollisionBoxWireframe(
                    pose.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::PinAtRest)],
                    pinInFlight ? RED : GOLD);
            }
        }

        if (IsBakedBulletActive() && bulletAssembly_)
        {
            const BulletAssemblyState bulletState = bulletAssembly_->GetState();
            if (bulletState == BulletAssemblyState::BoreTravel
                || bulletState == BulletAssemblyState::Downrange)
            {
                const BulletPose& bulletPose = bulletAssembly_->GetPose();
                const BulletDesign& bulletDesign = bulletPackage_.design;
                const Vector3 bulletCenter{bulletPose.bulletX, 1.0f, 0.0f};
                DrawCube(
                    bulletCenter,
                    bulletDesign.halfX * 2.0f,
                    bulletDesign.halfY * 2.0f,
                    bulletDesign.halfZ * 2.0f,
                    kColorRound);
                DrawSphere(
                    {bulletPose.bulletX + bulletDesign.halfX * 0.55f, 1.0f, 0.0f},
                    bulletDesign.halfY,
                    kColorRound);
                DrawCollisionBoxWireframe(
                    bulletPose.collisionBox,
                    bulletState == BulletAssemblyState::Downrange ? GOLD : ORANGE);
            }
        }

        // Extractor claw on the bolt face follows the bolt
        const Vector3 extractorCenter{
            boltPositionX_ + boltRenderDesign.boltHalfX * 0.933f,
            1.0f + boltRenderDesign.boltHalfY * 0.68f,
            0.0f,
        };
        DrawCube(extractorCenter,
                 boltRenderDesign.boltHalfX * 0.44f,
                 boltRenderDesign.boltHalfY * 0.32f,
                 boltRenderDesign.boltHalfZ * 0.48f,
                 kColorExtractor);
        DrawCubeWires(extractorCenter,
                      boltRenderDesign.boltHalfX * 0.44f,
                      boltRenderDesign.boltHalfY * 0.32f,
                      boltRenderDesign.boltHalfZ * 0.48f,
                      DARKGRAY);

        // Ejector: fixed stud opposite the extractor, kicks the case on eject
        const bool ejecting = lastResult_.state == FiringCycleState::Ejecting;
        DrawCube({0.7f, 1.17f, -0.16f}, 0.08f, 0.08f, 0.1f,
                 ejecting ? YELLOW : kColorEjector);

        // Sear: rises to hold a cocked hammer, drops out of the way on trigger
        const bool bakedTrigger =
            IsBakedTriggerActive() && triggerAssembly_ && !realtimeFire;
        const bool triggerPulled = realtimeFire
            ? realtimeFire_->GetTriggerState() != RealtimeTriggerState::Idle
            : (bakedTrigger
            ? triggerAssembly_->GetState() != TriggerAssemblyState::Idle
            : IsKeyDown(KEY_T));
        const float searLift = (hammerCocked && !triggerPulled) ? 0.06f : -0.04f;
        DrawCube({-1.12f, 0.72f + searLift, 0.0f}, 0.12f, 0.12f, 0.14f,
                 kColorSear);

        // Trigger lever pivots under the receiver when pulled. With the baked
        // trigger package its hinge angle comes from TriggerAssembly, so
        // Break, bottom-out and return are visible frame-by-frame.
        const TriggerDesign& triggerRenderDesign = realtimeFire
            ? realtimeFire_->GetDesign().trigger
            : (bakedTrigger ? triggerPackage_.design : kDefaultTriggerDesign);
        float triggerAngle = triggerRenderDesign.restAngle;
        if (realtimeFire)
        {
            triggerAngle = realtimeFire_->GetTriggerAngle();
            const auto liveTriggerBoxes =
                ComputeTriggerCollisionBoxes(triggerRenderDesign, triggerAngle);
            DrawCollisionBoxWireframe(
                liveTriggerBoxes[static_cast<std::size_t>(TriggerProxyIndex::Lever)],
                {120, 190, 255, 180});
            DrawCollisionBoxWireframe(
                liveTriggerBoxes[static_cast<std::size_t>(TriggerProxyIndex::Shoe)],
                triggerPulled ? GOLD : Color{240, 196, 95, 200});
        }
        else if (bakedTrigger)
        {
            triggerAngle = triggerAssembly_->GetPose().angle;
            if (triggerPackage_.usesBlueprintShape)
            {
                const TriggerPose& pose = triggerAssembly_->GetPose();
                const float delta = pose.angle - triggerPackage_.design.restAngle;
                const float cosine = std::cos(delta);
                const float sine = std::sin(delta);
                auto blueprintPoint = [&](const float x, const float y) {
                    const float dx = x - triggerPackage_.blueprintPivotX;
                    const float dy = y - triggerPackage_.blueprintPivotY;
                    return Vector3{
                        triggerPackage_.blueprintPivotX + cosine * dx - sine * dy,
                        triggerPackage_.blueprintPivotY + sine * dx + cosine * dy,
                        0.065f};
                };
                // Exact XY silhouette from a 3D-authored solid: fill it first
                // (slightly behind the outline / collision proxies) so the
                // installed trigger reads as a real object in the prototype.
                if (!triggerPackage_.blueprintFillPolygon.empty()
                    && !triggerPackage_.blueprintFillTriangles.empty())
                {
                    const auto fillPoint = [&](const std::pair<float, float>& point) {
                        const float px = point.first;
                        const float py = point.second;
                        const float dx = px - triggerPackage_.blueprintPivotX;
                        const float dy = py - triggerPackage_.blueprintPivotY;
                        return Vector3{
                            triggerPackage_.blueprintPivotX + cosine * dx - sine * dy,
                            triggerPackage_.blueprintPivotY + sine * dx + cosine * dy,
                            0.045f};
                    };
                    const Color fillColor = triggerPulled
                        ? Color{150, 105, 42, 255} : Color{108, 81, 45, 255};
                    const std::size_t polygonCount = triggerPackage_.blueprintFillPolygon.size();
                    for (const std::array<int, 3>& triangle
                        : triggerPackage_.blueprintFillTriangles)
                    {
                        const int a = triangle[0], b = triangle[1], c = triangle[2];
                        if (a < 0 || b < 0 || c < 0
                            || static_cast<std::size_t>(a) >= polygonCount
                            || static_cast<std::size_t>(b) >= polygonCount
                            || static_cast<std::size_t>(c) >= polygonCount)
                        {
                            continue;
                        }
                        const Vector3 pa = fillPoint(triggerPackage_.blueprintFillPolygon[
                            static_cast<std::size_t>(a)]);
                        const Vector3 pb = fillPoint(triggerPackage_.blueprintFillPolygon[
                            static_cast<std::size_t>(b)]);
                        const Vector3 pc = fillPoint(triggerPackage_.blueprintFillPolygon[
                            static_cast<std::size_t>(c)]);
                        DrawTriangle3D(pa, pb, pc, fillColor);
                        DrawTriangle3D(pa, pc, pb, fillColor);
                    }
                }
                for (std::size_t i = 0; i < pose.blueprintBoxes.size(); ++i)
                {
                    DrawCollisionBoxWireframe(pose.blueprintBoxes[i],
                        i == 0 ? Color{120, 190, 255, 210}
                               : (triggerPulled ? GOLD : Color{240, 196, 95, 210}));
                }
                const Color blueprintColor = triggerPulled ? GOLD : Color{255, 222, 133, 255};
                for (const BlueprintShape& shape : triggerPackage_.blueprintShapes)
                {
                    const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                    if (shape.type == BlueprintShapeType::Line)
                    {
                        DrawLine3D(blueprintPoint(shape.startX, shape.startY),
                            blueprintPoint(shape.endX, shape.endY), blueprintColor);
                    }
                    else if (shape.type == BlueprintShapeType::Rectangle)
                    {
                        const Vector3 a = blueprintPoint(shape.startX, shape.startY);
                        const Vector3 b = blueprintPoint(shape.endX, shape.startY);
                        const Vector3 c = blueprintPoint(shape.endX, shape.endY);
                        const Vector3 d = blueprintPoint(shape.startX, shape.endY);
                        DrawLine3D(a, b, blueprintColor);
                        DrawLine3D(b, c, blueprintColor);
                        DrawLine3D(c, d, blueprintColor);
                        DrawLine3D(d, a, blueprintColor);
                    }
                    else
                    {
                        const float startAngle = shape.type == BlueprintShapeType::Circle
                            ? 0.0f : std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                        const float sweep = shape.type == BlueprintShapeType::Circle
                            ? 6.2831853f : shape.sweepAngle;
                        const int segments = std::clamp(
                            static_cast<int>(std::ceil(std::abs(sweep) / 0.16f)), 8, 48);
                        Vector3 previous = blueprintPoint(
                            shape.startX + radius * std::cos(startAngle),
                            shape.startY + radius * std::sin(startAngle));
                        for (int i = 1; i <= segments; ++i)
                        {
                            const float a = startAngle + sweep * static_cast<float>(i)
                                / static_cast<float>(segments);
                            const Vector3 current = blueprintPoint(
                                shape.startX + radius * std::cos(a),
                                shape.startY + radius * std::sin(a));
                            DrawLine3D(previous, current, blueprintColor);
                            previous = current;
                        }
                    }
                }
            }
            else
            {
                DrawCollisionBoxWireframe(
                    triggerAssembly_->GetPose().collisionBoxes[
                        static_cast<std::size_t>(TriggerProxyIndex::Lever)],
                    {120, 190, 255, 180});
                DrawCollisionBoxWireframe(
                    triggerAssembly_->GetPose().collisionBoxes[
                        static_cast<std::size_t>(TriggerProxyIndex::Shoe)],
                    triggerPulled ? GOLD : Color{240, 196, 95, 200});
            }
        }
        else if (triggerPulled)
        {
            triggerAngle = triggerRenderDesign.pulledAngle;
        }
        const float triggerPivotX = triggerRenderDesign.pivotX;
        const float triggerPivotY = triggerRenderDesign.pivotY;
        const Vector3 triggerTip{
            triggerPivotX + triggerRenderDesign.length * std::cos(triggerAngle),
            triggerPivotY + triggerRenderDesign.length * std::sin(triggerAngle),
            0.0f,
        };
        if (!(bakedTrigger && triggerPackage_.usesBlueprintShape))
        {
            DrawSphere({triggerPivotX, triggerPivotY, 0.0f}, 0.05f, DARKGRAY);
            DrawLine3D({triggerPivotX, triggerPivotY, 0.0f}, triggerTip,
                       triggerPulled ? GOLD : kColorTrigger);
            DrawSphere(triggerTip, 0.06f, triggerPulled ? GOLD : kColorTrigger);
        }
        else
        {
            DrawSphere({triggerPivotX, triggerPivotY, 0.0f}, 0.05f, DARKGRAY);
        }

        if (realtimeFire && realtimeLinkExperiment_ && realtimeFire_)
        {
            // Live mechanical mapping: the sear arm, the two DistanceConstraint
            // anchor pins and the rigid link rod are placed from the Jolt body
            // angles/positions read back this frame. Nothing here is baked.
            const RealtimeMechanismDesign& liveDesign = realtimeFire_->GetDesign();
            const float liveSearAngle = realtimeFire_->GetSearAngle();
            const Vector3 searPivot{liveDesign.searPivotX, liveDesign.searPivotY, 0.0f};
            const Vector3 searTip{
                searPivot.x + liveDesign.searLength * std::cos(liveSearAngle),
                searPivot.y + liveDesign.searLength * std::sin(liveSearAngle),
                0.0f,
            };
            DrawCylinderEx(searPivot, searTip, 0.030f, 0.026f, 10, Color{235, 148, 66, 255});
            DrawSphere(searPivot, 0.050f, Color{130, 78, 34, 255});
            DrawSphere(searPivot, 0.026f, ORANGE);

            const Vector3 pinA{
                liveDesign.trigger.pivotX
                    + liveDesign.triggerSearLinkRadius * std::cos(realtimeFire_->GetTriggerAngle()),
                liveDesign.trigger.pivotY
                    + liveDesign.triggerSearLinkRadius * std::sin(realtimeFire_->GetTriggerAngle()),
                0.0f,
            };
            const Vector3 pinB{
                liveDesign.searPivotX
                    + liveDesign.searLinkRadius * std::cos(liveSearAngle),
                liveDesign.searPivotY
                    + liveDesign.searLinkRadius * std::sin(liveSearAngle),
                0.0f,
            };
            DrawCylinderEx(pinA, pinB, 0.018f, 0.018f, 8, Color{95, 245, 165, 255});
            DrawSphere(pinA, 0.048f, Color{242, 193, 78, 255});
            DrawSphere(pinB, 0.048f, Color{95, 245, 165, 255});
            DrawSphere(pinA, 0.025f, Color{70, 55, 20, 255});
            DrawSphere(pinB, 0.025f, Color{25, 75, 50, 255});
        }

        const auto drawCartridge = [](const Vector3 center, const bool live)
        {
            const Color bodyColor = live ? kColorRound : kColorCase;
            DrawCube(center, 0.24f, 0.23f, 0.23f, bodyColor);
            DrawCubeWires(center, 0.24f, 0.23f, 0.23f, DARKBROWN);
            if (live)
            {
                // A rounded bullet nose makes a live round distinguishable
                // from the spent brass that remains after firing.
                DrawSphere(
                    {center.x + 0.145f, center.y, center.z},
                    0.09f,
                    kColorRound);
            }
            else
            {
                // Darker rim at the case head.
                DrawCube(
                    {center.x - 0.125f, center.y, center.z},
                    0.025f,
                    0.19f,
                    0.19f,
                    Color{126, 92, 42, 255});
            }
        };

        const bool liveInAction = toggles_.roundChambered || spentCaseInChamber_;
        if (toggles_.caseExtracted && liveInAction)
        {
            // The extractor claw holds the case against the bolt face while
            // the bolt is being pulled back.
            drawCartridge(
                {boltPositionX_ + boltRenderDesign.boltHalfX + 0.085f,
                 1.0f + boltRenderDesign.boltHalfY * 0.88f,
                 0.04f},
                toggles_.roundChambered);
        }
        else if (liveInAction)
        {
            drawCartridge({kChamberCenterX, 1.0f, 0.0f}, toggles_.roundChambered);
        }

        if (ejectedCase_.active)
        {
            const Color caseColor = ejectedCase_.spent ? kColorCase : kColorRound;
            rlPushMatrix();
            rlTranslatef(ejectedCase_.position.x, ejectedCase_.position.y, ejectedCase_.position.z);
            rlRotatef(ejectedCase_.spinDegrees, 0.35f, 0.55f, 1.0f);
            DrawCube({0.0f, 0.0f, 0.0f}, 0.23f, 0.12f, 0.12f, caseColor);
            DrawCubeWires({0.0f, 0.0f, 0.0f}, 0.23f, 0.12f, 0.12f, DARKBROWN);
            rlPopMatrix();
        }

        if (lastResult_.state == FiringCycleState::Firing)
        {
            DrawSphere({3.2f, 1.0f, 0.0f}, 0.08f, YELLOW);
            DrawLine3D({3.0f, 1.0f, 0.0f}, {4.0f, 1.0f, 0.0f}, RED);
        }

        // Transparent receiver shell, drawn last so internals stay visible
        DrawCube({0.0f, 1.0f, 0.0f}, 2.4f, 0.7f, 0.7f, {70, 76, 86, 70});
        DrawCubeWires({0.0f, 1.0f, 0.0f}, 2.4f, 0.7f, 0.7f, {110, 116, 126, 160});

        EndMode3D();

        const Font hudFont = chineseFontLoaded_ ? chineseFont_ : GetFontDefault();

        // Left HUD card: the workbench docks on the right, so these never
        // cover each other on the default 1280x720 viewport.
        DrawRectangleRounded({14.0f, 14.0f, 360.0f, 164.0f}, 0.16f, 8, {14, 16, 22, 220});
        DrawTextEx(hudFont, "GunForge 机构原型", {28, 24}, 20, 1, RAYWHITE);
        DrawTextEx(hudFont, TextFormat("状态：%s", ToString(lastResult_.state)),
                   {28, 52}, 18, 1, GetStateColor(lastResult_.state));
        DrawTextEx(hudFont,
                   TextFormat("完成循环：%u", firingCycle_.GetCompletedCycleCount()),
                   {28, 78}, 18, 1, RAYWHITE);

        if (firedFlash_ > 0.0f)
        {
            DrawTextEx(hudFont, lastFireWasLive_ ? "击发：实弹" : "击发：空击",
                       {188, 52}, 18, 1, lastFireWasLive_ ? RED : ORANGE);
        }
        if (cycleFlash_ > 0.0f)
        {
            DrawTextEx(hudFont, "循环 +1", {188, 78}, 18, 1, GREEN);
        }
        DrawTextEx(
            hudFont,
            IsRealtimeFireActive()
                ? "击锤：实时物理 · 扳机与撞针共享 Jolt 世界"
                : (bakedHammerActive_ ? "击锤：行为包装配（碰撞盒）"
                                      : "击锤：实时 Jolt 铰链"),
            {28, 104}, 16, 1,
            IsRealtimeFireActive() ? LIME : (bakedHammerActive_ ? GOLD : SKYBLUE));
        DrawTextEx(hudFont,
                   IsBakedBoltActive() ? "枪机：行为包装配（含撞针）"
                                       : "枪机：实时 Jolt 滑块",
                   {28, 125}, 16, 1, IsBakedBoltActive() ? GOLD : SKYBLUE);
        DrawTextEx(
            hudFont,
            TextFormat(
                "扳机：%s | 子弹：%s",
                IsRealtimeFireActive() ? "实时物理"
                                       : (IsBakedTriggerActive() ? "行为包" : "实时按键"),
                IsBakedBulletActive() ? "行为包" : "实时闪光"),
            {28, 146},
            16,
            1,
            ((IsBakedTriggerActive() || IsRealtimeFireActive()) && IsBakedBulletActive())
                ? (IsRealtimeFireActive() ? LIME : GOLD)
                : SKYBLUE);

        DrawTextEx(hudFont,
                   "右键 环绕 | 滚轮 缩放 | 左键 拖枪机(实时模式) | B 枪机换端"
                   " | R 装弹 | 按住 T 扣扳机 | H 击锤切换 | X 抽壳 | E 抛壳 | U 强制开锁",
                   {18, static_cast<float>(GetScreenHeight()) - 24.0f},
                   14, 1, LIGHTGRAY);

        if (IsRealtimeFireActive() && realtimeLinkExperiment_ && realtimeFire_)
        {
            // Billboard labels for the live four-bar parts. These are
            // screen-space tags on top of the 3D geometry, not substitute
            // bodies: the orange sear/link/pins underneath come from Jolt.
            const RealtimeMechanismDesign& liveDesign = realtimeFire_->GetDesign();
            const float tagHammerAngle = realtimeFire_->GetHammerAngle();
            const float tagTriggerAngle = realtimeFire_->GetTriggerAngle();
            const float tagSearAngle = realtimeFire_->GetSearAngle();
            const auto labelAt = [&](const float wx, const float wy, const char* text,
                                     const Color color, const Vector2 offset)
            {
                const Vector2 screen = GetWorldToScreen({wx, wy, 0.0f}, camera_);
                const Vector2 textSize = MeasureTextEx(hudFont, text, 17, 1);
                const Vector2 at{screen.x + offset.x, screen.y + offset.y};
                DrawRectangleRounded({at.x - 4, at.y - 2, textSize.x + 8, textSize.y + 4},
                                     0.3f, 4, Color{10, 14, 20, 210});
                DrawTextEx(hudFont, text, at, 17, 1, color);
            };

            const float hammerMidX = liveDesign.hammer.pivotX
                + std::cos(tagHammerAngle) * liveDesign.hammer.length * 0.58f;
            const float hammerMidY = liveDesign.hammer.pivotY
                + std::sin(tagHammerAngle) * liveDesign.hammer.length * 0.58f;
            labelAt(hammerMidX, hammerMidY, "击锤", Color{170, 185, 200, 255}, {8, -20});

            const float triggerMidX = liveDesign.trigger.pivotX
                + std::cos(tagTriggerAngle) * liveDesign.trigger.length * 0.55f;
            const float triggerMidY = liveDesign.trigger.pivotY
                + std::sin(tagTriggerAngle) * liveDesign.trigger.length * 0.55f;
            labelAt(triggerMidX, triggerMidY, "扳机", Color{110, 190, 245, 255}, {12, 4});

            const float searMidX = liveDesign.searPivotX
                + std::cos(tagSearAngle) * liveDesign.searLength * 0.52f;
            const float searMidY = liveDesign.searPivotY
                + std::sin(tagSearAngle) * liveDesign.searLength * 0.52f;
            labelAt(searMidX, searMidY, "阻铁", Color{255, 170, 72, 255}, {8, -22});

            const float triggerPinX = liveDesign.trigger.pivotX
                + liveDesign.triggerSearLinkRadius * std::cos(tagTriggerAngle);
            const float triggerPinY = liveDesign.trigger.pivotY
                + liveDesign.triggerSearLinkRadius * std::sin(tagTriggerAngle);
            const float searPinX = liveDesign.searPivotX
                + liveDesign.searLinkRadius * std::cos(tagSearAngle);
            const float searPinY = liveDesign.searPivotY
                + liveDesign.searLinkRadius * std::sin(tagSearAngle);
            labelAt((triggerPinX + searPinX) * 0.5f, (triggerPinY + searPinY) * 0.5f,
                    "连杆", Color{105, 245, 172, 255}, {6, -24});
        }

        const WorkbenchCommand workbenchCommand = workbench_.Draw(
            ToString(lastResult_.state),
            firingCycle_.GetCompletedCycleCount(),
            lastResult_.timeInState,
            tuning_,
            BuildHammerModuleView(),
            BuildBoltModuleView(),
            BuildTriggerModuleView(),
            BuildBulletModuleView(),
            BuildRealtimeFireView());
        if (workbenchCommand != WorkbenchCommand::None)
        {
            HandleWorkbenchCommand(workbenchCommand);
        }

        bool takeAfterApplyCapture = false;
        if (captureAfterStudioApply)
        {
            ++captureAfterApplyFrame;
            takeAfterApplyCapture = settings_.captureScenario == "trigger-fire"
                ? captureTriggerFireReady : captureAfterApplyFrame >= 6;
            if (takeAfterApplyCapture)
            {
                TakeScreenshot(settings_.captureScreenshotPath.c_str());
            }
        }
        EndDrawing();
        if (takeAfterApplyCapture)
        {
            return 0;
        }
    }

    return 0;
}

void Application::Shutdown()
{
    if (!initialized_)
    {
        return;
    }

    workbench_.Shutdown();
    packageStudio_.Shutdown();
    if (chineseFontLoaded_)
    {
        UnloadFont(chineseFont_);
        chineseFontLoaded_ = false;
    }
    physicsWorld_.Shutdown();
    CloseWindow();
    initialized_ = false;
}

void Application::UpdateCameraOrbit()
{
    const Vector3 target = camera_.target;

    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
    {
        orbiting_ = true;
        const Vector2 delta = GetMouseDelta();
        cameraYaw_ -= delta.x * 0.01f;
        cameraPitch_ += delta.y * 0.01f;
        cameraPitch_ = std::clamp(cameraPitch_, -1.45f, 1.45f);
    }
    else
    {
        orbiting_ = false;
    }

    const float wheel = GetMouseWheelMove();
    if (wheel != 0.0f)
    {
        cameraDistance_ = std::clamp(
            cameraDistance_ - wheel * 0.8f,
            2.0f,
            30.0f);
    }

    const float cosPitch = std::cos(cameraPitch_);
    camera_.position = {
        target.x + cameraDistance_ * cosPitch * std::sin(cameraYaw_),
        target.y + cameraDistance_ * std::sin(cameraPitch_),
        target.z + cameraDistance_ * cosPitch * std::cos(cameraYaw_),
    };
}

void Application::UpdatePhysicalReadbacks()
{
    if (IsBakedBoltActive())
    {
        boltPositionX_ = boltAssembly_->GetPose().boltX;
    }
    else if (boltPhysicsActive_)
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        if (physicsWorld_.GetBodyPosition(boltBodyHandle_, x, y, z))
        {
            boltPositionX_ = x;
        }
    }
    else
    {
        boltPositionX_ = std::clamp(
            boltPositionX_, tuning_.boltRearX, tuning_.boltForwardX);
    }

    if (IsRealtimeFireActive())
    {
        hammerAngle_ = realtimeFire_->GetHammerAngle();
    }
    else if (IsBakedHammerActive())
    {
        hammerAngle_ = hammerAssembly_->GetPose().angle;
    }
    else if (hammerPhysicsActive_)
    {
        hammerAngle_ = physicsWorld_.GetBodyAngleZ(hammerBodyHandle_);
    }
    else
    {
        hammerAngle_ = std::clamp(
            hammerAngle_, tuning_.hammerRestAngle, tuning_.hammerCockedAngle);
    }
}

void Application::ApplyTuningToPhysics()
{
    if (boltPhysicsActive_)
    {
        physicsWorld_.SetBoltLimits(
            boltBodyHandle_, tuning_.boltRearX, tuning_.boltForwardX);
    }

    if (hammerPhysicsActive_)
    {
        // Keep the hinge's zero/reference angle reachable. The upper bound is
        // also kept just inside Jolt's +/-pi limit even if the user pulls the
        // editor sliders to their extremes.
        const float minAngle = std::min(
            hammerReferenceAngle_,
            tuning_.hammerRestAngle - kHammerLimitMargin);
        const float maxAngle = std::min(
            hammerReferenceAngle_ + 3.13f,
            tuning_.hammerCockedAngle + kHammerLimitMargin);
        physicsWorld_.SetHammerLimits(hammerBodyHandle_, minAngle, maxAngle);
    }
}

void Application::RefreshInputFromMechanism(MechanismStepInput& input)
{
    UpdatePhysicalReadbacks();
    const bool triggerBreakPulse = triggerBreakPulse_;
    triggerBreakPulse_ = false;
    if (IsRealtimeFireActive())
    {
        // Same contact-driven cycle adapter as the baked hammer path, but the
        // logical hammer state comes from the shared realtime Jolt world.
        // The realtime trigger supplies Break internally; its PrimerStruck
        // event is the only firing pulse that reaches the cycle machine.
        bool logicalCocked = false;
        if (bakedPrimerPulse_)
        {
            input.triggerPressed = true;
            logicalCocked = true;
            bakedPrimerPulse_ = false;
            bakedShotPending_ = false;
        }
        else if (bakedShotPending_)
        {
            input.triggerPressed = false;
            logicalCocked = true;
        }
        else
        {
            logicalCocked =
                realtimeFire_->GetHammerState() == RealtimeHammerState::Cocked;
            input.triggerPressed = false;
        }
        toggles_.hammerCocked = logicalCocked;
    }
    else if (IsBakedHammerActive())
    {
        // A trigger-caused shot keeps the cycle machine logically cocked and
        // suppresses its trigger until the firing pin reaches the primer stop.
        // That event arrives as a one-step pulse, even though the hammer
        // module itself is already held at Struck.
        bool logicalCocked = false;
        if (bakedPrimerPulse_)
        {
            input.triggerPressed = true;
            logicalCocked = true;
            bakedPrimerPulse_ = false;
            bakedShotPending_ = false;
        }
        else if (bakedShotPending_)
        {
            input.triggerPressed = false;
            logicalCocked = true;
        }
        else
        {
            logicalCocked = hammerAssembly_->GetState() == HammerAssemblyState::Cocked;
            // With a baked trigger, the trigger module itself is the physical
            // latch. The cycle machine must only see the priming pulse; feeding
            // the raw key here would fire before the trigger reaches Break.
            input.triggerPressed = IsBakedTriggerActive() ? false : IsKeyDown(KEY_T);
        }
        toggles_.hammerCocked = logicalCocked;
    }
    else
    {
        toggles_.hammerCocked = hammerAngle_ >= tuning_.hammerCockThreshold;
        if (hammerFalling_
            && hammerAngle_ <= tuning_.hammerRestAngle + kHammerFinishTolerance)
        {
            hammerFalling_ = false;
        }
        if (IsBakedTriggerActive())
        {
            input.triggerPressed = triggerBreakPulse;
        }
        else
        {
            input.triggerPressed = IsKeyDown(KEY_T);
        }
    }

    input.roundChambered = toggles_.roundChambered;
    input.boltForward = boltPositionX_ >= tuning_.boltForwardThreshold;
    // Closing the bolt automatically engages the lock, with or without a
    // round. Leaving the forward threshold drops the lock out of engagement.
    if (input.boltForward)
    {
        toggles_.boltLocked = true;
    }
    input.boltLocked = toggles_.boltLocked && input.boltForward;
    if (!input.boltForward)
    {
        toggles_.boltLocked = false;
    }
    input.hammerCocked = toggles_.hammerCocked;
    input.boltUnlocked =
        boltPositionX_ <= tuning_.boltUnlockedThreshold || toggles_.boltUnlocked;
    input.caseExtracted = toggles_.caseExtracted;
    input.caseEjected = toggles_.caseEjected;
}

void Application::HandleMechanismResult(const MechanismStepResult& result)
{
    if (result.firedThisStep)
    {
        hammerFalling_ = true;
        hammerTargetAngle_ = tuning_.hammerRestAngle;
        lastFireWasLive_ = result.liveRoundFiredThisStep;
        firedFlash_ = 0.75f;
        toggles_.caseExtracted = false;
        toggles_.caseEjected = false;
        if (result.liveRoundFiredThisStep)
        {
            // The bullet leaves; its spent case stays in the chamber until
            // the extraction/ejection steps complete.
            toggles_.roundChambered = false;
            spentCaseInChamber_ = true;
            if (IsBakedBulletActive() && bulletAssembly_)
            {
                // The primer pulse has fired the chambered round. Start the
                // baked projectile track from its chamber position.
                bulletAssembly_->Reset();
                bulletAssembly_->Launch();
            }
        }
        else
        {
            spentCaseInChamber_ = false;
        }

        // Mixed mode: live Jolt hammer + baked bolt group. The round has
        // already fired via the trigger state machine; play the pin track as
        // the matching firing-pin response without emitting a second shot.
        if (!IsRealtimeFireActive() && !IsBakedHammerActive()
            && IsBakedBoltActive() && boltAssembly_
            && boltAssembly_->GetState() == BoltGroupState::Closed)
        {
            boltAssembly_->StrikeFiringPin();
        }
    }

    if (result.caseEjectedThisStep)
    {
        SpawnEjectedCase(spentCaseInChamber_);
        spentCaseInChamber_ = false;
        // This also covers an UNFIRED live round pulled out by opening the
        // bolt: without this clear the projectile would reappear next step.
        toggles_.roundChambered = false;
        toggles_.caseExtracted = false;
        toggles_.caseEjected = false;
    }

    if (result.cycleCompletedThisStep)
    {
        cycleFlash_ = 0.9f;
    }
}

void Application::SpawnEjectedCase(const bool spent)
{
    EjectedCaseFx fx{};
    fx.active = true;
    fx.age = 0.0f;
    fx.lifetime = 1.25f;
    fx.position = {0.08f, 1.32f, 0.20f};
    fx.velocity = {2.7f, 2.35f, 1.75f};
    fx.spinDegrees = spent ? 12.0f : -18.0f;
    fx.spinSpeedDegrees = spent ? 760.0f : -620.0f;
    fx.spent = spent;
    ejectedCase_ = fx;
}

void Application::UpdateEjectedCase(const float frameDelta)
{
    if (!ejectedCase_.active)
    {
        return;
    }

    ejectedCase_.age += frameDelta;
    ejectedCase_.velocity.y -= 8.5f * frameDelta;
    ejectedCase_.position.x += ejectedCase_.velocity.x * frameDelta;
    ejectedCase_.position.y += ejectedCase_.velocity.y * frameDelta;
    ejectedCase_.position.z += ejectedCase_.velocity.z * frameDelta;
    ejectedCase_.spinDegrees += ejectedCase_.spinSpeedDegrees * frameDelta;

    if (ejectedCase_.age >= ejectedCase_.lifetime || ejectedCase_.position.y < 0.08f)
    {
        ejectedCase_.active = false;
    }
}

bool Application::IsBakedHammerActive() const
{
    return bakedHammerActive_ && hammerAssembly_.has_value();
}

bool Application::ActivateBakedHammer()
{
    // The baked module currently shares the geometry/mass defaults with the
    // live Jolt hammer; only the two tunable angles are taken from the UI.
    HammerDesign design{};
    design.pivotX = kHammerPivotX;
    design.pivotY = kHammerPivotY;
    design.length = kHammerLength;
    design.halfHeight = 0.05f;
    design.halfDepth = 0.08f;
    design.mass = 0.5f;
    design.restAngle = tuning_.hammerRestAngle;
    design.cockedAngle = tuning_.hammerCockedAngle;

    std::string bakeError;
    const auto baked = BakeHammerBehavior(design, &bakeError);
    if (!baked)
    {
        hammerModuleNotice_ = "Hammer bake failed: " + bakeError;
        return false;
    }

    // Keep the previous working package/mode if the replacement is rejected.
    hammerAssembly_.reset();
    hammerPackage_ = *baked;
    const CollisionBox firingPinBox = MakeHammerFiringPinProbe(hammerPackage_.design);
    hammerAssembly_.emplace(hammerPackage_, firingPinBox);
    if (!hammerAssembly_->IsValid())
    {
        hammerModuleNotice_ =
            "Hammer assembly rejected the package: " + hammerAssembly_->GetInvalidReason();
        hammerAssembly_.reset();
        bakedHammerActive_ = false;
        return false;
    }

    bakedHammerActive_ = true;
    hammerModuleNotice_.clear();
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    hammerFalling_ = false;
    hammerDragging_ = false;
    hammerTargetAngle_ = hammerPackage_.design.restAngle;
    if (hammerPhysicsActive_)
    {
        physicsWorld_.StopBody(hammerBodyHandle_);
    }
    UpdatePhysicalReadbacks();
    toggles_.hammerCocked = false;
    return true;
}

bool Application::ApplyHammerPackageToPrototype(const HammerBehaviorPackage& package)
{
    if (!IsStableCycleState(firingCycle_.GetState()))
    {
        packageStudio_.ShowApplyFeedback(
            "当前循环尚未结束，请先回到原型完成循环，再应用工坊行为包。", false);
        return false;
    }

    HammerBehaviorPackage candidate = package;
    const CollisionBox firingPinBox = MakeHammerFiringPinProbe(candidate.design);
    {
        HammerAssembly validation(candidate, firingPinBox);
        if (!validation.IsValid())
        {
            packageStudio_.ShowApplyFeedback(
                "击锤装配器拒绝了该行为包：" + validation.GetInvalidReason(), false);
            return false;
        }
    }

    // Applying a hammer package returns the hammer to baked playback. The
    // realtime trio cannot be mixed with a baked hammer, so leave it cleanly.
    if (IsRealtimeFireActive())
    {
        DeactivateRealtimeFireGroup();
    }

    hammerPackage_ = std::move(candidate);
    hammerAssembly_.reset();
    hammerAssembly_.emplace(hammerPackage_, firingPinBox);
    bakedHammerActive_ = true;
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    hammerFalling_ = false;
    hammerDragging_ = false;
    hammerTargetAngle_ = hammerPackage_.design.restAngle;
    tuning_.hammerRestAngle = hammerPackage_.design.restAngle;
    tuning_.hammerCockedAngle = hammerPackage_.design.cockedAngle;
    tuning_.hammerCockThreshold = tuning_.hammerRestAngle
        + (tuning_.hammerCockedAngle - tuning_.hammerRestAngle) * 0.878f;
    if (hammerPhysicsActive_)
    {
        physicsWorld_.StopBody(hammerBodyHandle_);
    }
    hammerModuleNotice_ = "已应用工坊包 · " + FormatPackageHash(hammerPackage_.designHash);
    UpdatePhysicalReadbacks();
    toggles_.hammerCocked = false;
    return true;
}

void Application::UseLiveHammer()
{
    bakedHammerActive_ = false;
    hammerAssembly_.reset();
    hammerModuleNotice_.clear();
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    hammerDragging_ = false;
    hammerFalling_ = false;
    hammerTargetAngle_ = tuning_.hammerRestAngle;

    if (hammerPhysicsActive_)
    {
        physicsWorld_.SetHammerServoTarget(
            hammerBodyHandle_, hammerTargetAngle_, kHammerDriveSpeed);
    }
    else
    {
        hammerAngle_ = tuning_.hammerRestAngle;
    }
    UpdatePhysicalReadbacks();
}

void Application::ResetBakedHammer()
{
    if (!IsBakedHammerActive())
    {
        return;
    }
    hammerAssembly_->Reset();
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    UpdatePhysicalReadbacks();
    toggles_.hammerCocked = false;
}

bool Application::CockBakedHammer()
{
    if (!IsBakedHammerActive())
    {
        return false;
    }

    const HammerAssemblyState state = hammerAssembly_->GetState();
    if (state == HammerAssemblyState::Cocked
        || state == HammerAssemblyState::Cocking
        || state == HammerAssemblyState::Falling)
    {
        return false;
    }

    hammerAssembly_->Reset();
    if (!hammerAssembly_->Cock())
    {
        return false;
    }
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    UpdatePhysicalReadbacks();
    return true;
}

bool Application::ReleaseBakedHammer(const bool allowFiring)
{
    if (!IsBakedHammerActive()
        || hammerAssembly_->GetState() != HammerAssemblyState::Cocked)
    {
        return false;
    }

    const bool firesRound =
        allowFiring && firingCycle_.GetState() == FiringCycleState::Cocked;
    if (!hammerAssembly_->Release())
    {
        return false;
    }
    bakedShotPending_ = firesRound;
    bakedPrimerPulse_ = false;
    return true;
}

void Application::AdvanceBakedHammer(const float deltaSeconds)
{
    if (!IsBakedHammerActive())
    {
        return;
    }

    const HammerAssemblyState before = hammerAssembly_->GetState();
    hammerAssembly_->Advance(deltaSeconds);
    const HammerAssemblyState after = hammerAssembly_->GetState();
    if (before == HammerAssemblyState::Falling && after == HammerAssemblyState::Struck)
    {
        if (bakedShotPending_)
        {
            if (IsBakedBoltActive())
            {
                // Hammer -> firing pin -> primer -> cycle. Keep the cycle in
                // its waiting Cocked state; the primer event arrives later.
                if (!boltAssembly_ || !boltAssembly_->StrikeFiringPin())
                {
                    bakedShotPending_ = false;
                }
            }
            else
            {
                // Live Jolt bolt mode has no baked firing-pin stage: deliver
                // the shot pulse directly from the hammer/firing-pin contact.
                bakedPrimerPulse_ = true;
            }
        }
    }
    else if (after == HammerAssemblyState::MissedNoContact)
    {
        bakedShotPending_ = false;
        bakedPrimerPulse_ = false;
    }
}

void Application::HandleBakedHammerToggle()
{
    if (!IsBakedHammerActive())
    {
        return;
    }

    switch (hammerAssembly_->GetState())
    {
    case HammerAssemblyState::Rest:
    case HammerAssemblyState::Struck:
    case HammerAssemblyState::MissedNoContact:
        CockBakedHammer();
        break;
    case HammerAssemblyState::Cocked:
        // Debug toggle uncocks without pulling the trigger, matching H in the
        // live Jolt mode.
        ReleaseBakedHammer(false);
        break;
    case HammerAssemblyState::Cocking:
    case HammerAssemblyState::Falling:
        break;
    }
}

void Application::HandleWorkbenchCommand(const WorkbenchCommand command)
{
    const FiringCycleState cycleState = firingCycle_.GetState();
    const bool boltModeSwitchAllowed =
        cycleState == FiringCycleState::Empty
        || cycleState == FiringCycleState::Locked
        || cycleState == FiringCycleState::Cocked;

    switch (command)
    {
    case WorkbenchCommand::UseLiveHammer:
        UseLiveHammer();
        break;
    case WorkbenchCommand::UseBakedHammer:
        ActivateBakedHammer();
        break;
    case WorkbenchCommand::ResetHammerModule:
        ResetBakedHammer();
        break;
    case WorkbenchCommand::CockHammerModule:
        CockBakedHammer();
        break;
    case WorkbenchCommand::ReleaseHammerModule:
        ReleaseBakedHammer(true);
        break;
    case WorkbenchCommand::RebakeModules:
        if (bakedHammerActive_ && !IsRealtimeFireActive())
        {
            ActivateBakedHammer();
        }
        if (bakedBoltActive_ && boltModeSwitchAllowed)
        {
            ActivateBakedBoltGroup();
        }
        if (bakedTriggerActive_ && boltModeSwitchAllowed && !IsRealtimeFireActive())
        {
            ActivateBakedTrigger();
        }
        if (bakedBulletActive_)
        {
            ActivateBakedBullet();
        }
        break;
    case WorkbenchCommand::UseLiveBolt:
        if (!boltModeSwitchAllowed)
        {
            boltModuleNotice_ = "请先完成当前循环，再切换枪机驱动模式";
            break;
        }
        UseLiveBolt();
        break;
    case WorkbenchCommand::UseBakedBolt:
        if (!boltModeSwitchAllowed)
        {
            boltModuleNotice_ = "请先完成当前循环，再切换枪机驱动模式";
            break;
        }
        ActivateBakedBoltGroup();
        break;
    case WorkbenchCommand::ResetBoltModule:
        if (!boltModeSwitchAllowed)
        {
            boltModuleNotice_ = "请先完成当前循环，再重置枪机模块";
            break;
        }
        boltModuleNotice_.clear();
        ResetBakedBoltGroup();
        break;
    case WorkbenchCommand::OpenBoltModule:
        OpenBakedBolt();
        break;
    case WorkbenchCommand::CloseBoltModule:
        CloseBakedBolt();
        break;
    case WorkbenchCommand::OpenPackageStudio:
        studioOpen_ = true;
        packageStudio_.Open();
        break;
    case WorkbenchCommand::UseLiveTrigger:
        if (!boltModeSwitchAllowed)
        {
            triggerModuleNotice_ = "请先完成当前循环，再切换扳机驱动模式";
            break;
        }
        UseLiveTrigger();
        break;
    case WorkbenchCommand::UseBakedTrigger:
        if (!boltModeSwitchAllowed)
        {
            triggerModuleNotice_ = "请先完成当前循环，再切换扳机驱动模式";
            break;
        }
        ActivateBakedTrigger();
        break;
    case WorkbenchCommand::ResetTriggerModule:
        ResetBakedTrigger();
        break;
    case WorkbenchCommand::PullTriggerModule:
        PullBakedTrigger();
        break;
    case WorkbenchCommand::ReleaseTriggerModule:
        ReleaseBakedTrigger();
        break;
    case WorkbenchCommand::UseLiveBullet:
        UseLiveBullet();
        break;
    case WorkbenchCommand::UseBakedBullet:
        ActivateBakedBullet();
        break;
    case WorkbenchCommand::ResetBulletModule:
        ResetBakedBullet();
        break;
    case WorkbenchCommand::LaunchBulletModule:
        LaunchBakedBullet();
        break;
    case WorkbenchCommand::UseRealtimeFireGroup:
        SwitchRealtimeFireGroup(false);
        break;
    case WorkbenchCommand::UseRealtimeFireLinkGroup:
        SwitchRealtimeFireGroup(true);
        break;
    case WorkbenchCommand::UseBakedFireGroup:
        DeactivateRealtimeFireGroup();
        break;
    case WorkbenchCommand::RealtimeCockHammer:
        CockRealtimeHammer();
        break;
    case WorkbenchCommand::RealtimePullTrigger:
        PullRealtimeTrigger();
        break;
    case WorkbenchCommand::RealtimeReleaseTrigger:
        ReleaseRealtimeTrigger();
        break;
    case WorkbenchCommand::RealtimeReset:
        if (!boltModeSwitchAllowed)
        {
            realtimeFireNotice_ = "请先完成当前循环，再重置实时物理击发组。";
            break;
        }
        ResetRealtimeFireGroup();
        break;
    case WorkbenchCommand::None:
        break;
    }
}

HammerModuleView Application::BuildHammerModuleView() const
{
    HammerModuleView view{};
    view.bakedActive = IsBakedHammerActive();
    view.available = view.bakedActive;
    view.notice = hammerModuleNotice_;
    if (view.bakedActive)
    {
        view.stateName = ToString(hammerAssembly_->GetState());
        view.eventCount = static_cast<unsigned int>(hammerAssembly_->GetEvents().size());
        view.lastEventName = hammerAssembly_->GetEvents().empty()
            ? "无"
            : ToString(hammerAssembly_->GetEvents().back().type);
        view.hostTimeSeconds = static_cast<float>(hammerAssembly_->GetHostTimeSeconds());
        view.cycleTimeSeconds = static_cast<float>(hammerAssembly_->GetCycleTimeSeconds());
        if (hammerAssembly_->GetPlannedStrikeCycleTime())
        {
            view.plannedStrikeSeconds =
                static_cast<float>(*hammerAssembly_->GetPlannedStrikeCycleTime());
        }
    }
    return view;
}

bool Application::IsBakedBoltActive() const
{
    return bakedBoltActive_ && boltAssembly_.has_value();
}

bool Application::ActivateBakedBoltGroup()
{
    BoltGroupDesign design{};
    design.closedX = tuning_.boltForwardX;
    design.openX = tuning_.boltRearX;

    std::string bakeError;
    const auto baked = BakeBoltGroupBehavior(design, &bakeError);
    if (!baked)
    {
        boltModuleNotice_ = "Bolt-group bake failed: " + bakeError;
        return false;
    }

    boltAssembly_.reset();
    boltPackage_ = *baked;
    boltAssembly_.emplace(boltPackage_);
    if (!boltAssembly_->IsValid())
    {
        boltModuleNotice_ =
            "Bolt-group assembly rejected the package: " + boltAssembly_->GetInvalidReason();
        boltAssembly_.reset();
        bakedBoltActive_ = false;
        return false;
    }

    bakedBoltActive_ = true;
    boltModuleNotice_.clear();
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    boltDragging_ = false;
    boltServoActive_ = false;
    if (boltPhysicsActive_)
    {
        physicsWorld_.StopBody(boltBodyHandle_);
    }
    UpdatePhysicalReadbacks();
    return true;
}

bool Application::ApplyBoltGroupPackageToPrototype(const BoltGroupBehaviorPackage& package)
{
    if (!IsStableCycleState(firingCycle_.GetState()))
    {
        packageStudio_.ShowApplyFeedback(
            "当前循环尚未结束，请先回到原型完成循环，再应用工坊行为包。", false);
        return false;
    }

    BoltGroupBehaviorPackage candidate = package;
    {
        BoltGroupAssembly validation(candidate);
        if (!validation.IsValid())
        {
            packageStudio_.ShowApplyFeedback(
                "枪机组装配器拒绝了该行为包：" + validation.GetInvalidReason(), false);
            return false;
        }
    }

    boltPackage_ = std::move(candidate);
    boltAssembly_.reset();
    boltAssembly_.emplace(boltPackage_);
    bakedBoltActive_ = true;
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    boltDragging_ = false;
    boltServoActive_ = false;

    const float travel = boltPackage_.design.closedX - boltPackage_.design.openX;
    tuning_.boltForwardX = boltPackage_.design.closedX;
    tuning_.boltRearX = boltPackage_.design.openX;
    tuning_.boltForwardThreshold = tuning_.boltForwardX - travel * 0.25f;
    tuning_.boltUnlockedThreshold = tuning_.boltForwardX - travel * 0.75f;
    if (boltPhysicsActive_)
    {
        physicsWorld_.StopBody(boltBodyHandle_);
    }
    boltModuleNotice_ = "已应用工坊包 · " + FormatPackageHash(boltPackage_.designHash);
    UpdatePhysicalReadbacks();
    return true;
}

void Application::UseLiveBolt()
{
    if (!IsBakedBoltActive())
    {
        return;
    }

    const float handoffX = boltAssembly_->GetPose().boltX;
    bakedBoltActive_ = false;
    boltAssembly_.reset();
    boltPackage_ = BoltGroupBehaviorPackage{};
    boltModuleNotice_.clear();
    boltDragging_ = false;
    boltServoActive_ = false;
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    boltPositionX_ = handoffX;
    if (boltPhysicsActive_)
    {
        physicsWorld_.SetBodyPositionX(boltBodyHandle_, handoffX);
    }
    UpdatePhysicalReadbacks();
}

void Application::ResetBakedBoltGroup()
{
    if (!IsBakedBoltActive())
    {
        return;
    }
    boltAssembly_->Reset();
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    UpdatePhysicalReadbacks();
}

bool Application::OpenBakedBolt()
{
    return IsBakedBoltActive() && boltAssembly_->OpenBolt();
}

bool Application::CloseBakedBolt()
{
    return IsBakedBoltActive() && boltAssembly_->CloseBolt();
}

void Application::AdvanceBakedBoltGroup(const float deltaSeconds)
{
    if (!IsBakedBoltActive())
    {
        return;
    }

    const BoltGroupState before = boltAssembly_->GetState();
    boltAssembly_->Advance(deltaSeconds);
    const BoltGroupState after = boltAssembly_->GetState();
    if (before == BoltGroupState::PinDriving && after == BoltGroupState::PinReturning
        && bakedShotPending_)
    {
        // Pin reached the primer stop. Next RefreshInputFromMechanism() emits
        // the single-cycle firing pulse that advances FiringCycle.
        bakedPrimerPulse_ = true;
    }
}

BoltModuleView Application::BuildBoltModuleView() const
{
    BoltModuleView view{};
    view.bakedActive = IsBakedBoltActive();
    view.available = view.bakedActive;
    view.notice = boltModuleNotice_;
    if (view.bakedActive)
    {
        const BoltGroupPose& pose = boltAssembly_->GetPose();
        view.stateName = ToString(boltAssembly_->GetState());
        view.eventCount = static_cast<unsigned int>(boltAssembly_->GetEvents().size());
        view.lastEventName = boltAssembly_->GetEvents().empty()
            ? "无"
            : ToString(boltAssembly_->GetEvents().back().type);
        view.boltX = pose.boltX;
        view.pinOffset = pose.pinOffset;
        view.hostTimeSeconds = static_cast<float>(boltAssembly_->GetHostTimeSeconds());
        view.canOpen = boltAssembly_->GetState() == BoltGroupState::Closed;
        view.canClose = boltAssembly_->GetState() == BoltGroupState::Open;
    }
    return view;
}

bool Application::IsBakedTriggerActive() const
{
    return bakedTriggerActive_ && triggerAssembly_.has_value();
}

bool Application::ActivateBakedTrigger()
{
    std::string bakeError;
    // Prototype trigger is the physics-baked blueprint trigger: a drawn plate
    // hinged to the frame, pulled by fingertip force and returned by its
    // painted axial spring in the isolated PaintedPartAssembly solver.
    const auto baked = BakeBlueprintTriggerBehavior(MakeBlueprintTriggerDesign(), &bakeError);
    if (!baked)
    {
        triggerModuleNotice_ = "Trigger bake failed: " + bakeError;
        return false;
    }
    {
        TriggerAssembly validation(*baked);
        if (!validation.IsValid())
        {
            triggerModuleNotice_ =
                "Trigger assembly rejected the package: " + validation.GetInvalidReason();
            return false;
        }
    }
    triggerAssembly_.reset();
    triggerPackage_ = *baked;
    triggerAssembly_.emplace(triggerPackage_);
    bakedTriggerActive_ = true;
    triggerModuleNotice_.clear();
    triggerBreakPulse_ = false;
    triggerKeyPulled_ = false;
    return true;
}

bool Application::ApplyTriggerPackageToPrototype(const TriggerBehaviorPackage& package)
{
    if (!IsStableCycleState(firingCycle_.GetState()))
    {
        packageStudio_.ShowApplyFeedback(
            "当前循环尚未结束，请先回到原型完成循环，再应用工坊行为包。", false);
        return false;
    }
    TriggerBehaviorPackage candidate = package;
    {
        TriggerAssembly validation(candidate);
        if (!validation.IsValid())
        {
            packageStudio_.ShowApplyFeedback(
                "扳机装配器拒绝了该行为包：" + validation.GetInvalidReason(), false);
            return false;
        }
    }
    if (IsRealtimeFireActive())
    {
        DeactivateRealtimeFireGroup();
    }
    triggerPackage_ = std::move(candidate);
    triggerAssembly_.reset();
    triggerAssembly_.emplace(triggerPackage_);
    bakedTriggerActive_ = true;
    triggerBreakPulse_ = false;
    triggerKeyPulled_ = false;
    triggerModuleNotice_ = "已应用工坊包 · " + FormatPackageHash(triggerPackage_.designHash);
    return true;
}

void Application::UseLiveTrigger()
{
    bakedTriggerActive_ = false;
    triggerAssembly_.reset();
    triggerPackage_ = TriggerBehaviorPackage{};
    triggerModuleNotice_.clear();
    triggerBreakPulse_ = false;
    triggerKeyPulled_ = false;
}

void Application::ResetBakedTrigger()
{
    if (!IsBakedTriggerActive())
    {
        return;
    }
    triggerAssembly_->Reset();
    triggerBreakPulse_ = false;
    triggerKeyPulled_ = false;
}

bool Application::PullBakedTrigger()
{
    if (!IsBakedTriggerActive())
    {
        return false;
    }
    triggerKeyPulled_ = false;
    return triggerAssembly_->Pull();
}

bool Application::ReleaseBakedTrigger()
{
    if (!IsBakedTriggerActive())
    {
        return false;
    }
    triggerKeyPulled_ = false;
    return triggerAssembly_->Release();
}

void Application::AdvanceBakedTrigger(const float deltaSeconds)
{
    if (!IsBakedTriggerActive())
    {
        return;
    }
    const std::size_t eventCountBefore = triggerAssembly_->GetEvents().size();
    triggerAssembly_->Advance(deltaSeconds);
    const auto& events = triggerAssembly_->GetEvents();
    for (std::size_t i = eventCountBefore; i < events.size(); ++i)
    {
        if (events[i].type != TriggerEventType::Break)
        {
            continue;
        }
        triggerBreakPulse_ = true;
        if (IsBakedHammerActive() && hammerAssembly_
            && hammerAssembly_->GetState() == HammerAssemblyState::Cocked
            && firingCycle_.GetState() == FiringCycleState::Cocked)
        {
            // Trigger.Break is the sear-release moment. Everything after it
            // (hammer fall, firing pin, primer pulse) stays unchanged.
            ReleaseBakedHammer(true);
        }
    }
}

TriggerModuleView Application::BuildTriggerModuleView() const
{
    TriggerModuleView view{};
    view.bakedActive = IsBakedTriggerActive();
    view.available = view.bakedActive;
    view.notice = triggerModuleNotice_;
    if (view.bakedActive)
    {
        view.stateName = ToString(triggerAssembly_->GetState());
        view.eventCount = static_cast<unsigned int>(triggerAssembly_->GetEvents().size());
        view.lastEventName = triggerAssembly_->GetEvents().empty()
            ? "无"
            : ToString(triggerAssembly_->GetEvents().back().type);
        view.hostTimeSeconds = static_cast<float>(triggerAssembly_->GetHostTimeSeconds());
        view.cycleTimeSeconds = triggerPackage_.durationSeconds;
        view.canPull = triggerAssembly_->GetState() == TriggerAssemblyState::Idle;
        view.canRelease = triggerAssembly_->GetState() == TriggerAssemblyState::Held;
    }
    return view;
}

bool Application::IsBakedBulletActive() const
{
    return bakedBulletActive_ && bulletAssembly_.has_value();
}

bool Application::ActivateBakedBullet()
{
    std::string bakeError;
    const auto baked = BakeBulletBehavior(BulletDesign{}, &bakeError);
    if (!baked)
    {
        bulletModuleNotice_ = "Bullet bake failed: " + bakeError;
        return false;
    }
    {
        BulletAssembly validation(*baked);
        if (!validation.IsValid())
        {
            bulletModuleNotice_ =
                "Bullet assembly rejected the package: " + validation.GetInvalidReason();
            return false;
        }
    }
    bulletAssembly_.reset();
    bulletPackage_ = *baked;
    bulletAssembly_.emplace(bulletPackage_);
    bakedBulletActive_ = true;
    bulletModuleNotice_.clear();
    return true;
}

bool Application::ApplyBulletPackageToPrototype(const BulletBehaviorPackage& package)
{
    if (!IsStableCycleState(firingCycle_.GetState()))
    {
        packageStudio_.ShowApplyFeedback(
            "当前循环尚未结束，请先回到原型完成循环，再应用工坊行为包。", false);
        return false;
    }
    BulletBehaviorPackage candidate = package;
    {
        BulletAssembly validation(candidate);
        if (!validation.IsValid())
        {
            packageStudio_.ShowApplyFeedback(
                "子弹装配器拒绝了该行为包：" + validation.GetInvalidReason(), false);
            return false;
        }
    }
    bulletPackage_ = std::move(candidate);
    bulletAssembly_.reset();
    bulletAssembly_.emplace(bulletPackage_);
    bakedBulletActive_ = true;
    bulletModuleNotice_ = "已应用工坊包 · " + FormatPackageHash(bulletPackage_.designHash);
    return true;
}

void Application::UseLiveBullet()
{
    bakedBulletActive_ = false;
    bulletAssembly_.reset();
    bulletPackage_ = BulletBehaviorPackage{};
    bulletModuleNotice_.clear();
}

bool Application::LaunchBakedBullet()
{
    if (!IsBakedBulletActive())
    {
        return false;
    }
    if (bulletAssembly_->GetState() == BulletAssemblyState::Exited)
    {
        bulletAssembly_->Reset();
    }
    return bulletAssembly_->Launch();
}

void Application::ResetBakedBullet()
{
    if (IsBakedBulletActive())
    {
        bulletAssembly_->Reset();
    }
}

void Application::AdvanceBakedBullet(const float deltaSeconds)
{
    if (IsBakedBulletActive())
    {
        bulletAssembly_->Advance(deltaSeconds);
    }
}

BulletModuleView Application::BuildBulletModuleView() const
{
    BulletModuleView view{};
    view.bakedActive = IsBakedBulletActive();
    view.available = view.bakedActive;
    view.notice = bulletModuleNotice_;
    if (view.bakedActive)
    {
        const BulletPose& pose = bulletAssembly_->GetPose();
        view.stateName = ToString(bulletAssembly_->GetState());
        view.eventCount = static_cast<unsigned int>(bulletAssembly_->GetEvents().size());
        view.lastEventName = bulletAssembly_->GetEvents().empty()
            ? "无"
            : ToString(bulletAssembly_->GetEvents().back().type);
        view.bulletX = pose.bulletX;
        view.bulletVelocityX = pose.bulletVelocityX;
        view.hostTimeSeconds = static_cast<float>(bulletAssembly_->GetHostTimeSeconds());
        view.canLaunch = bulletAssembly_->GetState() == BulletAssemblyState::Idle
            || bulletAssembly_->GetState() == BulletAssemblyState::Exited;
    }
    return view;
}

bool Application::IsRealtimeFireActive() const
{
    return realtimeFireActive_ && realtimeFire_ != nullptr;
}

bool Application::ActivateRealtimeFireGroup()
{
    if (!IsStableCycleState(firingCycle_.GetState()))
    {
        realtimeFireNotice_ = "请先完成当前循环，再切换到实时物理击发组。";
        return false;
    }
    if (IsRealtimeFireActive())
    {
        return true;
    }

    // Main-app realtime mode uses the explicit contact pairing. The optional
    // link experiment adds the real trigger->sear DistanceConstraint; it is
    // selected explicitly from the workbench and never silently enabled.
    RealtimeMechanismDesign design = MakeContactFireMechanismDesign();
    design.useSearLinkConstraint = realtimeLinkExperiment_;
    auto mechanism = std::make_unique<RealtimeFireMechanism>(design);
    std::string error;
    if (!mechanism->Initialize(&error))
    {
        realtimeFireNotice_ = "实时物理初始化失败：" + error;
        return false;
    }

    realtimeFire_ = std::move(mechanism);
    realtimeFireActive_ = true;
    realtimeEventCursor_ = 0;
    realtimeFireNotice_.clear();
    triggerKeyPulled_ = false;
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    triggerBreakPulse_ = false;
    // The bolt's baked pin track is not used while the realtime group owns
    // the firing pin. Reset the bolt group so its pose is closed and its pin
    // proxy is at rest before we switch the visible pin to the live value.
    ResetBakedBoltGroup();
    UpdatePhysicalReadbacks();
    return true;
}

bool Application::SwitchRealtimeFireGroup(const bool linkExperiment)
{
    if (IsRealtimeFireActive() && realtimeLinkExperiment_ == linkExperiment)
    {
        return true;
    }
    if (!IsStableCycleState(firingCycle_.GetState()))
    {
        realtimeFireNotice_ = linkExperiment
            ? "请先完成当前循环，再切换到四连杆实验。"
            : "请先完成当前循环，再切换到稳定实时击发组。";
        return false;
    }
    if (IsRealtimeFireActive())
    {
        DeactivateRealtimeFireGroup();
    }
    realtimeLinkExperiment_ = linkExperiment;
    if (!ActivateRealtimeFireGroup())
    {
        realtimeLinkExperiment_ = false;
        return false;
    }
    return true;
}

void Application::DeactivateRealtimeFireGroup()
{
    if (!IsRealtimeFireActive())
    {
        return;
    }
    realtimeFireActive_ = false;
    realtimeLinkExperiment_ = false;
    realtimeFire_.reset();
    realtimeEventCursor_ = 0;
    realtimeFireNotice_.clear();
    triggerKeyPulled_ = false;
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    triggerBreakPulse_ = false;
    // Hidden baked assemblies may have held a stale Cocked/Held state from
    // before the experiment. Start both clean when returning to baked mode.
    ResetBakedHammer();
    ResetBakedTrigger();
    UpdatePhysicalReadbacks();
}

bool Application::CockRealtimeHammer()
{
    return IsRealtimeFireActive() && realtimeFire_->CockHammer();
}

bool Application::PullRealtimeTrigger()
{
    if (!IsRealtimeFireActive())
    {
        return false;
    }
    triggerKeyPulled_ = false;
    return realtimeFire_->PullTrigger();
}

bool Application::ReleaseRealtimeTrigger()
{
    if (!IsRealtimeFireActive())
    {
        return false;
    }
    triggerKeyPulled_ = false;
    return realtimeFire_->ReleaseTrigger();
}

void Application::ResetRealtimeFireGroup()
{
    if (!IsRealtimeFireActive())
    {
        return;
    }
    realtimeFire_->Reset();
    realtimeEventCursor_ = 0;
    triggerKeyPulled_ = false;
    bakedShotPending_ = false;
    bakedPrimerPulse_ = false;
    triggerBreakPulse_ = false;
    UpdatePhysicalReadbacks();
}

void Application::AdvanceRealtimeFireGroup(const float deltaSeconds)
{
    if (!IsRealtimeFireActive())
    {
        return;
    }
    realtimeFire_->Advance(deltaSeconds);
    const auto& events = realtimeFire_->GetEvents();
    for (; realtimeEventCursor_ < events.size(); ++realtimeEventCursor_)
    {
        const RealtimeMechanismEvent& event = events[realtimeEventCursor_];
        if (event.type == RealtimeMechanismEventType::TriggerBreak)
        {
            if (firingCycle_.GetState() == FiringCycleState::Cocked)
            {
                bakedShotPending_ = true;
                bakedPrimerPulse_ = false;
            }
        }
        else if (event.type == RealtimeMechanismEventType::PrimerStruck
                 && bakedShotPending_)
        {
            bakedPrimerPulse_ = true;
        }
    }
}

void Application::HandleRealtimeHammerToggle()
{
    if (!IsRealtimeFireActive())
    {
        return;
    }
    switch (realtimeFire_->GetHammerState())
    {
    case RealtimeHammerState::Rest:
    case RealtimeHammerState::Struck:
        realtimeFire_->CockHammer();
        break;
    case RealtimeHammerState::Cocked:
        realtimeFire_->ReleaseHammer();
        break;
    case RealtimeHammerState::Cocking:
    case RealtimeHammerState::Falling:
        break;
    }
}

RealtimeFireView Application::BuildRealtimeFireView() const
{
    RealtimeFireView view{};
    view.active = IsRealtimeFireActive();
    view.available = view.active;
    view.notice = realtimeFireNotice_;
    view.linkExperiment = realtimeLinkExperiment_;
    if (view.active)
    {
        view.hammerState = ToString(realtimeFire_->GetHammerState());
        view.triggerState = ToString(realtimeFire_->GetTriggerState());
        view.pinState = ToString(realtimeFire_->GetPinState());
        view.lastEventName = realtimeFire_->GetEvents().empty()
            ? "无"
            : ToString(realtimeFire_->GetEvents().back().type);
        view.timeSeconds = static_cast<float>(realtimeFire_->GetTimeSeconds());
        view.hammerAngle = realtimeFire_->GetHammerAngle();
        view.triggerAngle = realtimeFire_->GetTriggerAngle();
        view.searAngle = realtimeFire_->GetSearAngle();
        view.pinOffset = realtimeFire_->GetPinOffset();
        view.eventCount = static_cast<unsigned int>(realtimeFire_->GetEvents().size());
        const RealtimeMechanismDesign& design = realtimeFire_->GetDesign();
        view.triggerPivotX = design.trigger.pivotX;
        view.triggerPivotY = design.trigger.pivotY;
        view.triggerLength = design.trigger.length;
        view.searPivotX = design.searPivotX;
        view.searPivotY = design.searPivotY;
        view.searLength = design.searLength;
        view.hammerPivotX = design.hammer.pivotX;
        view.hammerPivotY = design.hammer.pivotY;
        view.hammerLength = design.hammer.length;
        view.triggerPinX = design.trigger.pivotX
            + design.triggerSearLinkRadius * std::cos(view.triggerAngle);
        view.triggerPinY = design.trigger.pivotY
            + design.triggerSearLinkRadius * std::sin(view.triggerAngle);
        view.searPinX = design.searPivotX
            + design.searLinkRadius * std::cos(view.searAngle);
        view.searPinY = design.searPivotY
            + design.searLinkRadius * std::sin(view.searAngle);
        view.linkDistance = std::hypot(
            view.triggerPinX - view.searPinX, view.triggerPinY - view.searPinY);
        const float restTriggerPinX = design.trigger.pivotX
            + design.triggerSearLinkRadius * std::cos(design.trigger.restAngle);
        const float restTriggerPinY = design.trigger.pivotY
            + design.triggerSearLinkRadius * std::sin(design.trigger.restAngle);
        const float restSearPinX = design.searPivotX
            + design.searLinkRadius * std::cos(design.searRestAngle);
        const float restSearPinY = design.searPivotY
            + design.searLinkRadius * std::sin(design.searRestAngle);
        view.linkRestLength = std::hypot(
            restTriggerPinX - restSearPinX, restTriggerPinY - restSearPinY);
        view.linkGeometryValid =
            realtimeLinkExperiment_ && design.useSearLinkConstraint;
    }
    return view;
}

MechanismStepInput Application::BuildMechanismInput()
{
    UpdatePhysicalReadbacks();
    ApplyTuningToPhysics();
    // Limit edits may have rebuilt or tightened a constraint; read the new
    // physical pose before handling pointer input and keys.
    UpdatePhysicalReadbacks();
    hammerTargetAngle_ = std::clamp(
        hammerTargetAngle_, tuning_.hammerRestAngle, tuning_.hammerCockedAngle);

    HandleBoltMouseDrag();
    HandleHammerMouseDrag();

    if (IsKeyPressed(KEY_R))
    {
        // One press loads one round, only into an empty chamber of an action
        // that is not already in the middle of a firing cycle.
        const FiringCycleState state = firingCycle_.GetState();
        const bool canLoad = state == FiringCycleState::Empty
            || state == FiringCycleState::Locked
            || state == FiringCycleState::Cocked;
        if (canLoad && !toggles_.roundChambered && !spentCaseInChamber_)
        {
            toggles_.roundChambered = true;
        }
    }
    if (IsKeyPressed(KEY_B))
    {
        if (IsBakedBoltActive())
        {
            const BoltGroupState boltState = boltAssembly_->GetState();
            if (boltState == BoltGroupState::Closed)
            {
                OpenBakedBolt();
            }
            else if (boltState == BoltGroupState::Open)
            {
                CloseBakedBolt();
            }
        }
        else
        {
            const bool moveRear =
                boltPositionX_ > (tuning_.boltForwardX + tuning_.boltRearX) * 0.5f;
            boltServoTargetX_ = moveRear ? tuning_.boltRearX : tuning_.boltForwardX;
            boltServoActive_ = boltPhysicsActive_;
            boltServoMaxSpeed_ = kBoltSnapSpeed;
            if (!boltPhysicsActive_)
            {
                boltPositionX_ = boltServoTargetX_;
            }
        }
    }
    if (IsKeyPressed(KEY_H))
    {
        if (IsRealtimeFireActive())
        {
            HandleRealtimeHammerToggle();
        }
        else if (IsBakedHammerActive())
        {
            HandleBakedHammerToggle();
        }
        else
        {
            // Snap the hammer to the opposite end as a debug shortcut. The
            // dynamic hinge body is still driven through its angular servo.
            hammerTargetAngle_ = hammerAngle_ >= tuning_.hammerCockThreshold
                ? tuning_.hammerRestAngle
                : tuning_.hammerCockedAngle;
            hammerFalling_ = false;
        }
    }
    if (IsRealtimeFireActive() && realtimeFire_)
    {
        if (IsKeyDown(KEY_T))
        {
            if (realtimeFire_->GetTriggerState() == RealtimeTriggerState::Idle
                && realtimeFire_->PullTrigger())
            {
                triggerKeyPulled_ = true;
            }
        }
        else if (triggerKeyPulled_
                 && (realtimeFire_->GetTriggerState() == RealtimeTriggerState::Pulling
                     || realtimeFire_->GetTriggerState() == RealtimeTriggerState::Held))
        {
            triggerKeyPulled_ = false;
            realtimeFire_->ReleaseTrigger();
        }
    }
    else if (IsBakedTriggerActive() && triggerAssembly_)
    {
        if (IsKeyDown(KEY_T))
        {
            if (triggerAssembly_->GetState() == TriggerAssemblyState::Idle
                && triggerAssembly_->Pull())
            {
                triggerKeyPulled_ = true;
            }
        }
        else if (triggerKeyPulled_
                 && triggerAssembly_->GetState() == TriggerAssemblyState::Held)
        {
            triggerKeyPulled_ = false;
            triggerAssembly_->Release();
        }
    }
    // Live-trigger fallback keeps the old direct sear-release path. With a
    // baked trigger, AdvanceBakedTrigger() emits Break and that event releases
    // the hammer instead of the raw key becoming a shot command.
    if (!IsRealtimeFireActive() && !IsBakedTriggerActive()
        && IsBakedHammerActive() && hammerAssembly_
        && hammerAssembly_->GetState() == HammerAssemblyState::Cocked
        && firingCycle_.GetState() == FiringCycleState::Cocked
        && IsKeyDown(KEY_T))
    {
        ReleaseBakedHammer(true);
    }
    if (IsKeyPressed(KEY_U))
    {
        toggles_.boltUnlocked = !toggles_.boltUnlocked;
    }

    const FiringCycleState state = firingCycle_.GetState();
    if (IsKeyPressed(KEY_X) && state == FiringCycleState::Extracting)
    {
        // One press pulls the case out of the chamber.
        toggles_.caseExtracted = true;
    }
    if (IsKeyPressed(KEY_E) && state == FiringCycleState::Ejecting)
    {
        // One press flings the extracted case out of the action.
        toggles_.caseEjected = true;
        toggles_.caseExtracted = false;
    }

    MechanismStepInput input{};
    RefreshInputFromMechanism(input);
    return input;
}

bool Application::IsMouseOverBolt() const
{
    const Vector2 mousePosition = GetMousePosition();

    const Vector2 boltScreenPosition = GetWorldToScreen(
        {boltPositionX_, 1.0f, 0.0f},
        camera_);
    const bool overBoltBody =
        std::abs(mousePosition.x - boltScreenPosition.x) <= kBoltDragHalfWidthPixels
        && std::abs(mousePosition.y - boltScreenPosition.y) <= kBoltDragHalfHeightPixels;

    // Charging handle knob is the primary grab target
    const Vector2 knobScreenPosition = GetWorldToScreen(
        {boltPositionX_, 1.48f, 0.0f},
        camera_);
    const bool overKnob =
        std::abs(mousePosition.x - knobScreenPosition.x) <= kBoltKnobHalfWidthPixels
        && std::abs(mousePosition.y - knobScreenPosition.y) <= kBoltKnobHalfHeightPixels;

    return overBoltBody || overKnob;
}

Vector2 Application::GetHammerTipWorld() const
{
    const HammerDesign* design = &kDefaultHammerDesign;
    if (IsRealtimeFireActive())
    {
        design = &realtimeFire_->GetDesign().hammer;
    }
    else if (IsBakedHammerActive())
    {
        design = &hammerPackage_.design;
    }
    return {
        design->pivotX + design->length * std::cos(hammerAngle_),
        design->pivotY + design->length * std::sin(hammerAngle_),
    };
}

bool Application::IsMouseOverHammer() const
{
    const Vector2 hammerTip = GetHammerTipWorld();
    const Vector2 tipScreenPosition = GetWorldToScreen(
        {hammerTip.x, hammerTip.y, 0.0f},
        camera_);
    const Vector2 mousePosition = GetMousePosition();

    // Virtual grab proxy outside the receiver: the resting hammer tip is
    // hidden inside the action, so this fixed marker is the grab spot
    const Vector2 proxyScreenPosition = GetWorldToScreen(
        {kHammerGrabProxyX, kHammerGrabProxyY, 0.0f},
        camera_);
    const bool overGrabProxy =
        std::abs(mousePosition.x - proxyScreenPosition.x) <= kHammerProxyHalfGrabPixels
        && std::abs(mousePosition.y - proxyScreenPosition.y) <= kHammerProxyHalfGrabPixels;

    const bool overHammerTip =
        std::abs(mousePosition.x - tipScreenPosition.x) <= kHammerHalfGrabPixels
        && std::abs(mousePosition.y - tipScreenPosition.y) <= kHammerHalfGrabPixels;

    return overHammerTip || overGrabProxy;
}

void Application::HandleHammerMouseDrag()
{
    if (IsBakedHammerActive())
    {
        hammerDragging_ = false;
        return;
    }

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)
        && IsMouseOverHammer()
        && !boltDragging_)
    {
        hammerDragging_ = true;
        hammerFalling_ = false;
        hammerTargetAngle_ = hammerAngle_;
    }

    if (!hammerDragging_)
    {
        return;
    }

    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT))
    {
        hammerDragging_ = false;
        // Released before the sear notch: drive back to rest. Released after
        // it: drive onto the cocked notch and hold there.
        hammerTargetAngle_ = hammerTargetAngle_ >= tuning_.hammerCockThreshold
            ? tuning_.hammerCockedAngle
            : tuning_.hammerRestAngle;
        return;
    }

    // Pulling the thumb piece downward/rearward cocks the hammer
    const float deltaPixels = static_cast<float>(GetMouseDelta().y);
    hammerTargetAngle_ += deltaPixels * 0.012f;
    hammerTargetAngle_ = std::clamp(
        hammerTargetAngle_, tuning_.hammerRestAngle, tuning_.hammerCockedAngle);

    // Snap to the cocked notch when past the threshold
    if (hammerTargetAngle_ >= tuning_.hammerCockThreshold)
    {
        hammerTargetAngle_ = tuning_.hammerCockedAngle;
    }
}

float Application::GetBoltPlanePixelsPerWorldUnit() const
{
    constexpr float kWorldProbeOffset = 0.1f;

    const Vector2 baseScreenPosition = GetWorldToScreen(
        {boltPositionX_, 1.0f, 0.0f},
        camera_);
    const Vector2 probeScreenPosition = GetWorldToScreen(
        {boltPositionX_ + kWorldProbeOffset, 1.0f, 0.0f},
        camera_);

    // Signed: from the far side of the gun +X projects to decreasing
    // screen x, and the drag direction must follow the view
    const float pixelsPerWorldUnit =
        (probeScreenPosition.x - baseScreenPosition.x) / kWorldProbeOffset;

    return std::abs(pixelsPerWorldUnit) > 1.0f ? pixelsPerWorldUnit : 1.0f;
}

void Application::HandleBoltMouseDrag()
{
    if (IsBakedBoltActive())
    {
        boltDragging_ = false;
        return;
    }

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && IsMouseOverBolt() && !hammerDragging_)
    {
        boltDragging_ = true;
        boltServoActive_ = boltPhysicsActive_;
        boltServoTargetX_ = boltPositionX_;
        boltServoMaxSpeed_ = kBoltDragSpeed;
        previousMouseX_ = static_cast<float>(GetMouseX());
    }

    if (!boltDragging_)
    {
        return;
    }

    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT))
    {
        boltDragging_ = false;
        boltServoActive_ = false;
        if (boltPhysicsActive_)
        {
            // Releasing the handle stops the slide where it is; it does not
            // coast to the originally queued servo target.
            physicsWorld_.StopBody(boltBodyHandle_);
        }
        return;
    }

    const float currentMouseX = static_cast<float>(GetMouseX());
    const float mouseDeltaPixels = currentMouseX - previousMouseX_;
    const float pixelsPerWorldUnit = GetBoltPlanePixelsPerWorldUnit();

    float targetX =
        boltPositionX_ + mouseDeltaPixels / pixelsPerWorldUnit;
    targetX = std::clamp(targetX, tuning_.boltRearX, tuning_.boltForwardX);

    if (std::abs(targetX - tuning_.boltForwardX) <= tuning_.boltSnapRange)
    {
        targetX = tuning_.boltForwardX;
    }
    else if (std::abs(targetX - tuning_.boltRearX) <= tuning_.boltSnapRange)
    {
        targetX = tuning_.boltRearX;
    }

    if (boltPhysicsActive_)
    {
        // A locked bolt resists being pulled open, but yields slowly;
        // once past the unlock threshold the lock drops and it runs free
        const bool heldByLock =
            toggles_.boltLocked
            && boltPositionX_ >= tuning_.boltForwardThreshold
            && targetX < boltPositionX_;
        boltServoTargetX_ = targetX;
        boltServoActive_ = true;
        boltServoMaxSpeed_ = heldByLock ? kBoltLockedDragSpeed : kBoltDragSpeed;
    }
    else
    {
        boltPositionX_ = targetX;
    }

    previousMouseX_ = currentMouseX;
}

} // namespace gunforge
