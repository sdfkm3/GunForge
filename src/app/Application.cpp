#include "app/Application.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "raylib.h"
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
constexpr float kHammerHalfGrabPixels = 30.0f;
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
        "已击发",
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
        "右键：环绕视角 | 滚轮：缩放 | 左键：拖枪机 / 扳击锤"
        " | B 枪机归位 | R 装弹 | T 扣扳机 | X 抽壳 | E 抛壳",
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

    PhysicsWorld::Settings physicsSettings{};
    physicsSettings.fixedStepsPerSecond = 240;
    if (!physicsWorld_.Initialize(physicsSettings))
    {
        CloseWindow();
        return false;
    }

    // Bolt becomes a physical slider body; on failure the kinematic path
    // stays active so the prototype keeps working
    unsigned int boltHandle = 0;
    if (physicsWorld_.CreateBoltBody(
            boltPositionX_,
            -1.20f,
            0.10f,
            0.25f,
            0.25f,
            0.35f,
            boltHandle))
    {
        boltBodyHandle_ = boltHandle;
        boltPhysicsActive_ = true;
    }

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
        UpdateCameraOrbit();
        const MechanismStepInput input = BuildMechanismInput();
        physicsAccumulator_ += GetFrameTime();

        int steps = 0;
        while (physicsAccumulator_ >= kFixedDeltaSeconds && steps < kMaxPhysicsStepsPerFrame)
        {
            physicsWorld_.Step(kFixedDeltaSeconds);
            lastResult_ = firingCycle_.Update(input, kFixedDeltaSeconds);
            if (lastResult_.firedThisStep)
            {
                hammerFalling_ = true;
                // The bullet leaves; only the case remains in the chamber
                toggles_.roundChambered = false;
                toggles_.caseExtracted = false;
            }
            if (lastResult_.cycleCompletedThisStep || firingCycle_.GetState() == FiringCycleState::Empty)
            {
                // Case is gone (fired or pulled out live), chamber is clear
                toggles_.caseEjected = false;
                toggles_.caseExtracted = false;
            }
            physicsAccumulator_ -= kFixedDeltaSeconds;
            ++steps;
        }

        if (steps == kMaxPhysicsStepsPerFrame)
        {
            physicsAccumulator_ = 0.0f;
        }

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

        if (input.roundChambered && !input.caseExtracted)
        {
            DrawCube({0.95f, 1.0f, 0.0f}, 0.22f, 0.28f, 0.28f, kColorRound);
            DrawCubeWires({0.95f, 1.0f, 0.0f}, 0.22f, 0.28f, 0.28f, DARKBROWN);
        }
        else if (input.caseExtracted && !input.caseEjected)
        {
            DrawCube({0.55f, 1.35f, 0.0f}, 0.22f, 0.28f, 0.28f, kColorCase);
            DrawCubeWires({0.55f, 1.35f, 0.0f}, 0.22f, 0.28f, 0.28f, DARKBROWN);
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

        DrawTextEx(hudFont, "GunForge 机构原型", {20, 20}, 20, 1, RAYWHITE);
        DrawTextEx(hudFont, TextFormat("状态：%s", ToString(lastResult_.state)),
                   {20, 50}, 18, 1, GetStateColor(lastResult_.state));
        DrawTextEx(hudFont,
                   TextFormat("完成循环：%u", firingCycle_.GetCompletedCycleCount()),
                   {20, 75}, 18, 1, RAYWHITE);

        if (lastResult_.firedThisStep)
        {
            DrawTextEx(hudFont, "已击发", {20, 105}, 24, 1, RED);
        }

        DrawTextEx(hudFont,
                   "右键：环绕视角 | 滚轮：缩放 | 左键：拖枪机 / 扳击锤"
                   " | B 枪机归位 | R 装弹 | T 扣扳机 | X 抽壳 | E 抛壳",
                   {20, 680}, 14, 1, LIGHTGRAY);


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

MechanismStepInput Application::BuildMechanismInput()
{
    if (boltPhysicsActive_)
    {
        // The physical body owns the bolt position now
        boltPositionX_ = physicsWorld_.GetBodyPositionX(boltBodyHandle_);
    }
    else
    {
        // Slider edits may have shrunk the travel: keep the pose valid
        boltPositionX_ = std::clamp(
            boltPositionX_, tuning_.boltRearX, tuning_.boltForwardX);
    }
    hammerAngle_ = std::clamp(
        hammerAngle_, tuning_.hammerRestAngle, tuning_.hammerCockedAngle);

    HandleBoltMouseDrag();
    HandleHammerMouseDrag();

    // A fired hammer falls fast until it hits the firing pin stop
    if (hammerFalling_)
    {
        hammerAngle_ = std::max(
            tuning_.hammerRestAngle,
            hammerAngle_ - kHammerFallSpeed * GetFrameTime());
        if (hammerAngle_ <= tuning_.hammerRestAngle)
        {
            hammerFalling_ = false;
        }
    }
    toggles_.hammerCocked = hammerAngle_ >= tuning_.hammerCockThreshold;

    // Released before the sear notch: the hammer springs forward again
    if (!hammerDragging_
        && !hammerFalling_
        && hammerAngle_ > tuning_.hammerRestAngle
        && hammerAngle_ < tuning_.hammerCockThreshold)
    {
        hammerAngle_ = std::max(
            tuning_.hammerRestAngle,
            hammerAngle_ - kHammerReturnSpeed * GetFrameTime());
    }

    if (IsKeyPressed(KEY_R))
    {
        // One press feeds one round into the chamber
        toggles_.roundChambered = true;
    }
    if (IsKeyPressed(KEY_B))
    {
        const bool moveRear = boltPositionX_ > (tuning_.boltForwardX + tuning_.boltRearX) * 0.5f;
        if (boltPhysicsActive_)
        {
            // Hand the snap over to the physics servo
            boltServoTargetX_ = moveRear ? tuning_.boltRearX : tuning_.boltForwardX;
            boltServoActive_ = true;
        }
        else
        {
            boltPositionX_ = moveRear ? tuning_.boltRearX : tuning_.boltForwardX;
        }
    }
    if (IsKeyPressed(KEY_H))
    {
        // Snap the hammer to the opposite end as a debug shortcut
        hammerAngle_ = (hammerAngle_ >= tuning_.hammerCockThreshold)
            ? tuning_.hammerRestAngle
            : tuning_.hammerCockedAngle;
    }
    if (IsKeyPressed(KEY_U))
    {
        toggles_.boltUnlocked = !toggles_.boltUnlocked;
    }
    if (IsKeyPressed(KEY_X))
    {
        // One press pulls the case out of the chamber
        toggles_.caseExtracted = true;
    }
    if (IsKeyPressed(KEY_E))
    {
        // One press flings the case out of the gun
        toggles_.caseEjected = true;
        toggles_.caseExtracted = false;
    }

    MechanismStepInput input{};
    input.roundChambered = toggles_.roundChambered;
    input.boltForward = boltPositionX_ >= tuning_.boltForwardThreshold;
    // Bolt closing engages the lock automatically, round or no round;
    // pulling the bolt rear drops it out of engagement again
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
    input.triggerPressed = IsKeyDown(KEY_T);
    input.boltUnlocked =
        boltPositionX_ <= tuning_.boltUnlockedThreshold || toggles_.boltUnlocked;
    input.caseExtracted = toggles_.caseExtracted;
    input.caseEjected = toggles_.caseEjected;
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
    }

    if (!hammerDragging_)
    {
        return;
    }

    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT))
    {
        hammerDragging_ = false;
        return;
    }

    // Pulling the thumb piece downward/rearward cocks the hammer
    const float deltaPixels = static_cast<float>(GetMouseDelta().y);
    hammerAngle_ += deltaPixels * 0.012f;
    hammerAngle_ = std::clamp(hammerAngle_, tuning_.hammerRestAngle, tuning_.hammerCockedAngle);

    // Snap to the cocked notch when past the threshold
    if (hammerAngle_ >= tuning_.hammerCockThreshold)
    {
        hammerAngle_ = tuning_.hammerCockedAngle;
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
        boltServoActive_ = false;
        previousMouseX_ = static_cast<float>(GetMouseX());
    }

    if (!boltDragging_)
    {
        // Only the B-snap servo drives while idle; with gravity off and
        // no damping there is nothing to hold against
        if (boltPhysicsActive_ && boltServoActive_)
        {
            physicsWorld_.SetBodyServoTarget(
                boltBodyHandle_, boltServoTargetX_, 3.0f);
            if (std::abs(boltPositionX_ - boltServoTargetX_) <= 0.005f)
            {
                boltServoActive_ = false;
            }
        }
        return;
    }

    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT))
    {
        boltDragging_ = false;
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
        const float maxSpeed = heldByLock ? 0.35f : 2.5f;
        physicsWorld_.SetBodyServoTarget(boltBodyHandle_, targetX, maxSpeed);
    }
    else
    {
        boltPositionX_ = targetX;
    }

    previousMouseX_ = currentMouseX;
}

} // namespace gunforge
