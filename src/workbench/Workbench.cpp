#include "workbench/Workbench.hpp"

#if GUNFORGE_ENABLE_IMGUI
#include "imgui.h"
#include "rlImGui.h"
#endif

namespace gunforge
{

bool Workbench::Initialize()
{
#if GUNFORGE_ENABLE_IMGUI
    rlImGuiSetup(true);
#endif
    initialized_ = true;
    return true;
}

void Workbench::Draw(
    const std::string& stateName,
    const unsigned int completedCycles,
    const float timeInState)
{
#if GUNFORGE_ENABLE_IMGUI
    if (!initialized_)
    {
        return;
    }

    rlImGuiBegin();

    ImGui::SetNextWindowSize({380.0f, 230.0f}, ImGuiCond_FirstUseEver);
    ImGui::Begin("Mechanism Test");

    ImGui::Text("State: %s", stateName.c_str());
    ImGui::Text("Completed cycles: %u", completedCycles);
    ImGui::Text("State time: %.3f s", timeInState);
    ImGui::Separator();
    ImGui::Text("R round   B bolt forward");
    ImGui::Text("L lock    H hammer cocked");
    ImGui::Text("T trigger U unlock bolt");
    ImGui::Text("X extract E eject case");

    ImGui::End();
    rlImGuiEnd();
#else
    (void)stateName;
    (void)completedCycles;
    (void)timeInState;
#endif
}

void Workbench::Shutdown()
{
#if GUNFORGE_ENABLE_IMGUI
    if (initialized_)
    {
        rlImGuiShutdown();
    }
#endif
    initialized_ = false;
}

} // namespace gunforge
