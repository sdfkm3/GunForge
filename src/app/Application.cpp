#include "app/Application.hpp"

#include "raylib.h"

namespace gunforge
{

namespace
{
constexpr float kFixedDeltaSeconds = 1.0f / 240.0f;
constexpr int kMaxPhysicsStepsPerFrame = 20;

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
}

bool Application::Initialize(const AppSettings& settings)
{
    settings_ = settings;

    SetTraceLogLevel(LOG_ALL);
    InitWindow(settings_.windowWidth, settings_.windowHeight, settings_.windowTitle);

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

    Camera3D camera{};
    camera.position = {6.0f, 4.0f, 7.0f};
    camera.target = {0.0f, 1.0f, 0.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    while (!WindowShouldClose())
    {
        const MechanismStepInput input = BuildMechanismInput();
        physicsAccumulator_ += GetFrameTime();

        int steps = 0;
        while (physicsAccumulator_ >= kFixedDeltaSeconds && steps < kMaxPhysicsStepsPerFrame)
        {
            physicsWorld_.Step(kFixedDeltaSeconds);
            lastResult_ = firingCycle_.Update(input, kFixedDeltaSeconds);
            physicsAccumulator_ -= kFixedDeltaSeconds;
            ++steps;
        }

        if (steps == kMaxPhysicsStepsPerFrame)
        {
            physicsAccumulator_ = 0.0f;
        }

        BeginDrawing();
        ClearBackground({18, 20, 24, 255});

        BeginMode3D(camera);
        DrawGrid(20, 1.0f);

        // Test bench
        DrawCube({0.0f, 0.15f, 0.0f}, 5.0f, 0.3f, 3.0f, {42, 45, 52, 255});
        DrawCubeWires({0.0f, 0.15f, 0.0f}, 5.0f, 0.3f, 3.0f, DARKGRAY);

        // Receiver, barrel and moving bolt placeholder
        DrawCube({0.0f, 1.0f, 0.0f}, 2.4f, 0.7f, 0.7f, {70, 76, 86, 255});
        DrawCube({2.1f, 1.0f, 0.0f}, 1.8f, 0.24f, 0.24f, {90, 96, 106, 255});

        const float boltOffset = input.boltForward ? -0.15f : -0.75f;
        DrawCube({boltOffset, 1.0f, 0.0f}, 0.45f, 0.5f, 0.5f, GetStateColor(lastResult_.state));
        DrawCubeWires({boltOffset, 1.0f, 0.0f}, 0.45f, 0.5f, 0.5f, BLACK);

        if (input.roundChambered && !input.caseExtracted)
        {
            DrawCube({0.95f, 1.0f, 0.0f}, 0.22f, 0.28f, 0.28f, GOLD);
            DrawCubeWires({0.95f, 1.0f, 0.0f}, 0.22f, 0.28f, 0.28f, DARKBROWN);
        }
        else if (input.caseExtracted && !input.caseEjected)
        {
            DrawCube({0.55f, 1.35f, 0.0f}, 0.22f, 0.28f, 0.28f, ORANGE);
            DrawCubeWires({0.55f, 1.35f, 0.0f}, 0.22f, 0.28f, 0.28f, DARKBROWN);
        }

        if (lastResult_.state == FiringCycleState::Firing)
        {
            DrawSphere({3.2f, 1.0f, 0.0f}, 0.08f, YELLOW);
            DrawLine3D({3.0f, 1.0f, 0.0f}, {4.0f, 1.0f, 0.0f}, RED);
        }

        EndMode3D();

        DrawText("GunForge mechanism prototype", 20, 20, 20, RAYWHITE);
        DrawText(TextFormat("State: %s", ToString(lastResult_.state)), 20, 50, 18, GetStateColor(lastResult_.state));
        DrawText(TextFormat("Completed cycles: %u", firingCycle_.GetCompletedCycleCount()), 20, 75, 18, RAYWHITE);

        if (lastResult_.firedThisStep)
        {
            DrawText("FIRED", 20, 105, 24, RED);
        }

        DrawText("R round | B bolt | L lock | H hammer | T trigger | U unlock | X extract | E eject", 20, 680, 14, LIGHTGRAY);

        workbench_.Draw(ToString(lastResult_.state), firingCycle_.GetCompletedCycleCount(), lastResult_.timeInState);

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
    physicsWorld_.Shutdown();
    CloseWindow();
    initialized_ = false;
}

MechanismStepInput Application::BuildMechanismInput()
{
    if (IsKeyPressed(KEY_R))
    {
        toggles_.roundChambered = !toggles_.roundChambered;
    }
    if (IsKeyPressed(KEY_B))
    {
        toggles_.boltForward = !toggles_.boltForward;
    }
    if (IsKeyPressed(KEY_L))
    {
        toggles_.boltLocked = !toggles_.boltLocked;
    }
    if (IsKeyPressed(KEY_H))
    {
        toggles_.hammerCocked = !toggles_.hammerCocked;
    }
    if (IsKeyPressed(KEY_U))
    {
        toggles_.boltUnlocked = !toggles_.boltUnlocked;
    }
    if (IsKeyPressed(KEY_X))
    {
        toggles_.caseExtracted = !toggles_.caseExtracted;
    }
    if (IsKeyPressed(KEY_E))
    {
        toggles_.caseEjected = !toggles_.caseEjected;
    }

    MechanismStepInput input{};
    input.roundChambered = toggles_.roundChambered;
    input.boltForward = toggles_.boltForward;
    input.boltLocked = toggles_.boltLocked;
    input.hammerCocked = toggles_.hammerCocked;
    input.triggerPressed = IsKeyDown(KEY_T);
    input.boltUnlocked = toggles_.boltUnlocked;
    input.caseExtracted = toggles_.caseExtracted;
    input.caseEjected = toggles_.caseEjected;
    return input;
}

} // namespace gunforge
