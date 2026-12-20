#include "workbench/Workbench.hpp"

#include <algorithm>

#if GUNFORGE_ENABLE_IMGUI
#include "imgui.h"
#include "rlImGui.h"

#include "render/MechanismColors.hpp"
#endif

namespace gunforge
{

#if GUNFORGE_ENABLE_IMGUI
namespace
{

void LoadWorkbenchFonts()
{
    // Load the default font explicitly. Newer ImGui versions assert when an
    // implicit AddFontDefault() heuristic changes after display/DPI setup.
    // FontAwesome is merged into this font by rlImGui, so the destination
    // font also needs an explicit reference size.
    ImFontConfig fontConfig;
    fontConfig.SizePixels = 16.0f;
    ImGui::GetIO().Fonts->AddFontDefaultVector(&fontConfig);

    // Chinese UI: add Noto Sans SC as the default font. The runtime working
    // directory varies (VS debugger vs exe location), so probe candidates.
    ImGuiIO& io = ImGui::GetIO();
    const char* candidates[] = {
        "assets/fonts/NotoSansSC-Regular.ttf",
        "../assets/fonts/NotoSansSC-Regular.ttf",
        "../../assets/fonts/NotoSansSC-Regular.ttf",
    };
    for (const char* path : candidates)
    {
        if (ImFont* chinese = io.Fonts->AddFontFromFileTTF(
                path, 16.0f, nullptr,
                io.Fonts->GetGlyphRangesChineseSimplifiedCommon()))
        {
            io.FontDefault = chinese;
            break;
        }
    }
}

} // namespace
#endif


bool Workbench::Initialize()
{
#if GUNFORGE_ENABLE_IMGUI
    rlImGuiSetLoadFontsCallback(LoadWorkbenchFonts);
    rlImGuiSetup(true);
#endif
    initialized_ = true;
    return true;
}

void Workbench::Draw(
    const std::string& stateName,
    const unsigned int completedCycles,
    const float timeInState,
    MechanismTuning& tuning)
{
#if GUNFORGE_ENABLE_IMGUI
    if (!initialized_)
    {
        return;
    }

    rlImGuiBegin();

    ImGui::SetNextWindowSize({380.0f, 420.0f}, ImGuiCond_FirstUseEver);
    ImGui::Begin("机构测试台");

    ImGui::Text("状态：%s", stateName.c_str());
    ImGui::Text("完成循环：%u", completedCycles);
    ImGui::Text("状态计时：%.3f 秒", timeInState);
    ImGui::Separator();
    ImGui::Text("右键拖动：环绕视角");
    ImGui::Text("滚轮：缩放");
    ImGui::Text("左键拖动拉机柄：拉动枪机");
    ImGui::Text("左键向下扳动击锤");
    ImGui::Text("B：枪机在前后端吸附");
    ImGui::Text("R 装弹   T 扣扳机");
    ImGui::Text("X 抽壳   E 抛壳");

    ImGui::Separator();
    ImGui::Text("半透明轨道 / 扇形 = 运动范围");

    ImGui::Separator();
    ImGui::Text("结构参数（实时生效）：");
    ImGui::DragFloat("枪机前端位置", &tuning.boltForwardX, 0.005f, -0.60f, 0.0f, "%.2f");
    ImGui::DragFloat("枪机后端位置", &tuning.boltRearX, 0.005f, -1.20f, -0.30f, "%.2f");
    ImGui::DragFloat("到位判定阈值", &tuning.boltForwardThreshold, 0.005f, -1.20f, 0.0f, "%.2f");
    ImGui::DragFloat("开锁判定阈值", &tuning.boltUnlockedThreshold, 0.005f, -1.20f, 0.0f, "%.2f");
    ImGui::DragFloat("端点吸附范围", &tuning.boltSnapRange, 0.002f, 0.0f, 0.20f, "%.2f");
    ImGui::DragFloat("击锤静止角", &tuning.hammerRestAngle, 0.01f, -1.50f, 0.50f, "%.2f");
    ImGui::DragFloat("击锤待击角", &tuning.hammerCockedAngle, 0.01f, 0.50f, 3.10f, "%.2f");
    ImGui::DragFloat("待击卡入阈值", &tuning.hammerCockThreshold, 0.01f, -0.50f, 3.00f, "%.2f");

    // Keep the geometry self-consistent after slider edits
    tuning.boltRearX = std::min(tuning.boltRearX, tuning.boltForwardX - 0.10f);
    tuning.boltForwardThreshold = std::clamp(
        tuning.boltForwardThreshold, tuning.boltRearX, tuning.boltForwardX);
    tuning.boltUnlockedThreshold = std::clamp(
        tuning.boltUnlockedThreshold, tuning.boltRearX, tuning.boltForwardX);
    if (tuning.boltUnlockedThreshold > tuning.boltForwardThreshold)
    {
        tuning.boltUnlockedThreshold = tuning.boltForwardThreshold;
    }
    tuning.hammerCockedAngle = std::max(tuning.hammerCockedAngle,
                                        tuning.hammerRestAngle + 0.30f);
    tuning.hammerCockThreshold = std::clamp(
        tuning.hammerCockThreshold,
        tuning.hammerRestAngle + 0.10f,
        tuning.hammerCockedAngle);

    ImGui::Text("零件图例：");
    const auto legendItem = [](const char* name, const Color color)
    {
        const ImVec4 imColor{
            color.r / 255.0f,
            color.g / 255.0f,
            color.b / 255.0f,
            1.0f,
        };
        ImGui::ColorButton("##part", imColor,
                           ImGuiColorEditFlags_NoTooltip,
                           {18.0f, 14.0f});
        ImGui::SameLine();
        ImGui::Text("%s", name);
    };
    legendItem("枪机（含拉机柄）", gunforge::kColorBolt);
    legendItem("撞针", gunforge::kColorFiringPin);
    legendItem("击锤", gunforge::kColorHammer);
    legendItem("阻铁", gunforge::kColorSear);
    legendItem("扳机", gunforge::kColorTrigger);
    legendItem("抽壳钩", gunforge::kColorExtractor);
    legendItem("抛壳挺", gunforge::kColorEjector);
    legendItem("实弹", gunforge::kColorRound);
    legendItem("弹壳", gunforge::kColorCase);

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
