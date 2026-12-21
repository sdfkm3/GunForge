#include "app/Application.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "raylib.h"
#include "rlgl.h"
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
        "右键 环绕 | 滚轮 缩放 | 左键 拖枪机 / 扳击锤 | B 枪机换端"
        " | R 装弹 | 按住 T 扣扳机 | H 击锤换端 | X 抽壳 | E 抛壳 | U 强制开锁",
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
}

bool Application::Initialize(const AppSettings& settings)
{
    settings_ = settings;

    SetTraceLogLevel(LOG_ALL);
    InitWindow(settings_.windowWidth, settings_.windowHeight, settings_.windowTitle);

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

    firingCycle_.Reset();
    initialized_ = true;
    return true;
}

int Application::Run()
{
    if (!initialized_)
    {
        return 1;
    }

    while (!WindowShouldClose())
    {
        const float frameDelta = GetFrameTime();
        firedFlash_ = std::max(0.0f, firedFlash_ - frameDelta);
        cycleFlash_ = std::max(0.0f, cycleFlash_ - frameDelta);
        UpdateEjectedCase(frameDelta);
        UpdateCameraOrbit();
        MechanismStepInput input = BuildMechanismInput();
        physicsAccumulator_ += frameDelta;

        int steps = 0;
        while (physicsAccumulator_ >= kFixedDeltaSeconds && steps < kMaxPhysicsStepsPerFrame)
        {
            if (boltPhysicsActive_)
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

            RefreshInputFromMechanism(input);
            lastResult_ = firingCycle_.Update(input, kFixedDeltaSeconds);
            physicsWorld_.Step(kFixedDeltaSeconds);

            if (boltPhysicsActive_ && boltServoActive_ && !boltDragging_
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
        toggles_.hammerCocked = hammerAngle_ >= tuning_.hammerCockThreshold;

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

        // Firing pin rides inside the bolt and strikes forward on a release
        const bool hammerStriking = lastResult_.state == FiringCycleState::Firing;
        const float pinStrikeProgress =
            hammerStriking
                ? std::max(0.0f, 1.0f - lastResult_.timeInState / 0.05f)
                : 0.0f;
        const float pinTipOffset = 0.02f + 0.12f * pinStrikeProgress;
        const Vector3 pinCenter{
            boltPositionX_ + 0.225f + pinTipOffset * 0.5f,
            1.0f,
            0.0f,
        };
        DrawCube(pinCenter,
                 0.16f + pinTipOffset, 0.07f, 0.07f,
                 hammerStriking ? RED : kColorFiringPin);

        // Bolt travel rail: always-on motion range indicator
        const Color railColor{kColorBolt.r, kColorBolt.g, kColorBolt.b, 110};
        DrawLine3D({tuning_.boltRearX, 1.0f, 0.35f}, {tuning_.boltForwardX, 1.0f, 0.35f}, railColor);
        DrawLine3D({tuning_.boltRearX, 0.9f, 0.35f}, {tuning_.boltRearX, 1.1f, 0.35f}, railColor);
        DrawLine3D({tuning_.boltForwardX, 0.9f, 0.35f}, {tuning_.boltForwardX, 1.1f, 0.35f}, railColor);

        // Bolt body (inside receiver) + refined sub-parts
        const bool boltHovered = IsMouseOverBolt();
        const Color boltColor = kColorBolt;
        DrawCube({boltPositionX_, 1.0f, 0.0f}, 0.45f, 0.5f, 0.5f, boltColor);
        DrawCubeWires({boltPositionX_, 1.0f, 0.0f}, 0.45f, 0.5f, 0.5f,
                      boltHovered ? YELLOW : BLACK);

        // Locking lugs on the bolt face (engage the receiver raceway)
        DrawCube({boltPositionX_ + 0.16f, 1.26f, 0.15f}, 0.12f, 0.08f, 0.12f, boltColor);
        DrawCube({boltPositionX_ + 0.16f, 1.26f, -0.15f}, 0.12f, 0.08f, 0.12f, boltColor);

        // Cocking piece riding at the bolt tail
        DrawCube({boltPositionX_ - 0.28f, 1.0f, 0.0f}, 0.08f, 0.3f, 0.3f, boltColor);

        // Bolt handle: rotates as the bolt moves (rotation = unlock angle)
        const float boltProgress = std::clamp(
            (tuning_.boltForwardX - boltPositionX_) / (tuning_.boltForwardX - tuning_.boltRearX),
            0.0f,
            1.0f);
        const float handleAngle = boltProgress * 1.3f;
        const Vector3 handleRoot{boltPositionX_ - 0.05f, 1.05f, 0.26f};
        const Vector3 handleTip{
            handleRoot.x,
            handleRoot.y - 0.28f * std::cos(handleAngle),
            handleRoot.z + 0.28f * std::sin(handleAngle),
        };
        DrawLine3D(handleRoot, handleTip, boltHovered ? GOLD : boltColor);
        DrawSphere(handleTip, 0.07f, boltHovered ? GOLD : boltColor);

        // Charging handle stem + knob (grabbable)
        DrawCube({boltPositionX_, 1.3f, 0.0f}, 0.12f, 0.2f, 0.12f, kColorBolt);
        DrawCube({boltPositionX_, 1.48f, 0.0f}, 0.22f, 0.14f, 0.22f,
                 boltHovered ? GOLD : kColorBolt);
        DrawCubeWires({boltPositionX_, 1.48f, 0.0f}, 0.22f, 0.14f, 0.22f,
                      boltHovered ? YELLOW : DARKGRAY);
        if (boltHovered)
        {
            DrawCubeWires({boltPositionX_, 1.48f, 0.0f}, 0.3f, 0.22f, 0.3f, GOLD);
        }

        // Hammer lever: pivot at rear of receiver, thumb piece at the tip
        const Vector2 hammerTip = GetHammerTipWorld();
        const Vector3 hammerPivot{kHammerPivotX, kHammerPivotY, 0.0f};
        const Vector3 hammerTip3{hammerTip.x, hammerTip.y, 0.0f};
        const bool hammerCocked = toggles_.hammerCocked;
        const Color hammerColor = kColorHammer;
        const bool hammerHovered = IsMouseOverHammer();

        // Hammer swing sector: always-on motion range indicator
        const Color sectorColor{kColorHammer.r, kColorHammer.g, kColorHammer.b, 110};
        constexpr int kSectorSegments = 24;
        for (int i = 0; i < kSectorSegments; ++i)
        {
            const float a0 = tuning_.hammerRestAngle
                + (tuning_.hammerCockedAngle - tuning_.hammerRestAngle) * i / kSectorSegments;
            const float a1 = tuning_.hammerRestAngle
                + (tuning_.hammerCockedAngle - tuning_.hammerRestAngle) * (i + 1) / kSectorSegments;
            DrawLine3D(
                {kHammerPivotX + kHammerLength * std::cos(a0),
                 kHammerPivotY + kHammerLength * std::sin(a0), 0.0f},
                {kHammerPivotX + kHammerLength * std::cos(a1),
                 kHammerPivotY + kHammerLength * std::sin(a1), 0.0f},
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
        DrawSphere({kHammerGrabProxyX, kHammerGrabProxyY, 0.0f}, 0.09f,
                   hammerHovered ? GOLD : Color{180, 150, 60, 255});
        DrawLine3D(hammerPivot, {kHammerGrabProxyX, kHammerGrabProxyY, 0.0f},
                   Color{120, 105, 60, 255});

        // Extractor claw on the bolt face follows the bolt
        DrawCube({boltPositionX_ + 0.21f, 1.17f, 0.0f}, 0.1f, 0.08f, 0.12f,
                 kColorExtractor);
        DrawCubeWires({boltPositionX_ + 0.21f, 1.17f, 0.0f}, 0.1f, 0.08f, 0.12f,
                      DARKGRAY);

        // Ejector: fixed stud opposite the extractor, kicks the case on eject
        const bool ejecting = lastResult_.state == FiringCycleState::Ejecting;
        DrawCube({0.7f, 1.17f, -0.16f}, 0.08f, 0.08f, 0.1f,
                 ejecting ? YELLOW : kColorEjector);

        // Sear: rises to hold a cocked hammer, drops out of the way on trigger
        const bool triggerPulled = IsKeyDown(KEY_T);
        const float searLift = (hammerCocked && !triggerPulled) ? 0.06f : -0.04f;
        DrawCube({-1.12f, 0.72f + searLift, 0.0f}, 0.12f, 0.12f, 0.14f,
                 kColorSear);

        // Trigger lever pivots under the receiver when pulled
        const float triggerPivotX = -0.85f;
        const float triggerPivotY = 0.66f;
        const float triggerAngle = 0.55f + (triggerPulled ? -0.4f : 0.0f);
        const Vector3 triggerTip{
            triggerPivotX + 0.4f * std::sin(triggerAngle),
            triggerPivotY - 0.4f * std::cos(triggerAngle),
            0.0f,
        };
        DrawSphere({triggerPivotX, triggerPivotY, 0.0f}, 0.05f, DARKGRAY);
        DrawLine3D({triggerPivotX, triggerPivotY, 0.0f}, triggerTip,
                   triggerPulled ? GOLD : kColorTrigger);
        DrawSphere(triggerTip, 0.06f, triggerPulled ? GOLD : kColorTrigger);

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
                {boltPositionX_ + 0.31f, 1.22f, 0.04f},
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
        DrawRectangleRounded({14.0f, 14.0f, 360.0f, 94.0f}, 0.16f, 8, {14, 16, 22, 220});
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

        DrawTextEx(hudFont,
                   "右键 环绕 | 滚轮 缩放 | 左键 拖枪机 / 扳击锤 | B 枪机换端"
                   " | R 装弹 | 按住 T 扣扳机 | H 击锤换端 | X 抽壳 | E 抛壳 | U 强制开锁",
                   {18, static_cast<float>(GetScreenHeight()) - 24.0f},
                   14, 1, LIGHTGRAY);

        workbench_.Draw(ToString(lastResult_.state),
                        firingCycle_.GetCompletedCycleCount(),
                        lastResult_.timeInState,
                        tuning_);

        EndDrawing();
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
    if (boltPhysicsActive_)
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

    if (hammerPhysicsActive_)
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
    toggles_.hammerCocked = hammerAngle_ >= tuning_.hammerCockThreshold;
    if (hammerFalling_
        && hammerAngle_ <= tuning_.hammerRestAngle + kHammerFinishTolerance)
    {
        hammerFalling_ = false;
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
        }
        else
        {
            spentCaseInChamber_ = false;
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
    if (IsKeyPressed(KEY_H))
    {
        // Snap the hammer to the opposite end as a debug shortcut. The
        // dynamic hinge body is still driven through its angular servo.
        hammerTargetAngle_ = hammerAngle_ >= tuning_.hammerCockThreshold
            ? tuning_.hammerRestAngle
            : tuning_.hammerCockedAngle;
        hammerFalling_ = false;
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
    input.triggerPressed = IsKeyDown(KEY_T);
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
    return {
        kHammerPivotX + kHammerLength * std::cos(hammerAngle_),
        kHammerPivotY + kHammerLength * std::sin(hammerAngle_),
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
