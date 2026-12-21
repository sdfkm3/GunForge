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
    firstDraw_ = true;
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

    const ImGuiIO& io = ImGui::GetIO();
    if (firstDraw_)
    {
        // imgui.ini may still contain the old top-left position. Anchor the
        // workbench on the right once per launch so the HUD is never covered;
        // afterwards the user is free to move the window again.
        const float windowWidth = std::clamp(io.DisplaySize.x * 0.31f, 350.0f, 410.0f);
        const float windowHeight = std::min(640.0f, std::max(380.0f, io.DisplaySize.y - 24.0f));
        ImGui::SetNextWindowPos(
            {io.DisplaySize.x - windowWidth - 16.0f, 12.0f},
            ImGuiCond_Always);
        ImGui::SetNextWindowSize({windowWidth, windowHeight}, ImGuiCond_Always);
        firstDraw_ = false;
    }

    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {8.0f, 5.0f});
    ImGui::Begin("机构测试台");

    ImGui::TextColored({0.60f, 0.78f, 0.92f, 1.0f}, "状态");
    ImGui::SameLine(64.0f);
    ImGui::Text("%s", stateName.c_str());
    ImGui::SameLine();
    ImGui::TextColored({0.62f, 0.82f, 0.64f, 1.0f}, "完成循环 %u", completedCycles);
    ImGui::Text("状态计时：%.3f 秒", timeInState);
    ImGui::Separator();

    if (ImGui::CollapsingHeader("操作说明（鼠标 / 键盘）", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::BulletText("右键环绕 · 滚轮缩放");
        ImGui::BulletText("左键拖枪机 / 向下扳击锤；B 枪机换端");
        ImGui::BulletText("R 装弹一发 · 按住 T 扣扳机 · H 击锤换端");
        ImGui::BulletText("X 抽壳 · E 抛壳（各阶段有效）· U 强制开锁");
        ImGui::TextDisabled("空仓开锁直接回空仓，不产生弹壳");
    }

    ImGui::Separator();
    if (ImGui::CollapsingHeader("结构参数（实时生效）", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushItemWidth(140.0f);
        ImGui::DragFloat("枪机前端 X", &tuning.boltForwardX, 0.005f, -0.60f, 0.0f, "%.2f");
        ImGui::DragFloat("枪机后端 X", &tuning.boltRearX, 0.005f, -1.20f, -0.30f, "%.2f");
        ImGui::DragFloat("到位阈值", &tuning.boltForwardThreshold, 0.005f, -1.20f, 0.0f, "%.2f");
        ImGui::DragFloat("开锁阈值", &tuning.boltUnlockedThreshold, 0.005f, -1.20f, 0.0f, "%.2f");
        ImGui::DragFloat("端点吸附", &tuning.boltSnapRange, 0.002f, 0.0f, 0.20f, "%.2f");
        ImGui::DragFloat("击锤静止角", &tuning.hammerRestAngle, 0.01f, -1.20f, 0.60f, "%.2f");
        ImGui::DragFloat("击锤待击角", &tuning.hammerCockedAngle, 0.01f, 0.50f, 2.65f, "%.2f");
        ImGui::DragFloat("待击卡入阈值", &tuning.hammerCockThreshold, 0.01f, -1.00f, 2.60f, "%.2f");
        ImGui::PopItemWidth();
        if (ImGui::SmallButton("还原默认参数"))
        {
            tuning = MechanismTuning{};
        }
    }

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
    tuning.hammerRestAngle = std::clamp(tuning.hammerRestAngle, -1.20f, 0.60f);
    tuning.hammerCockedAngle = std::clamp(tuning.hammerCockedAngle, 0.50f, 2.65f);
    tuning.hammerCockedAngle = std::max(tuning.hammerCockedAngle,
                                        tuning.hammerRestAngle + 0.30f);
    tuning.hammerCockThreshold = std::clamp(
        tuning.hammerCockThreshold,
        tuning.hammerRestAngle + 0.10f,
        tuning.hammerCockedAngle);

    ImGui::Separator();
    if (ImGui::CollapsingHeader("零件图例", ImGuiTreeNodeFlags_DefaultOpen))
    {
        struct LegendEntry
        {
            const char* name;
            Color color;
        };
        const LegendEntry entries[] = {
            {"枪机+拉机柄", gunforge::kColorBolt},
            {"撞针", gunforge::kColorFiringPin},
            {"击锤", gunforge::kColorHammer},
            {"阻铁", gunforge::kColorSear},
            {"扳机", gunforge::kColorTrigger},
            {"抽壳钩", gunforge::kColorExtractor},
            {"抛壳挺", gunforge::kColorEjector},
            {"实弹", gunforge::kColorRound},
            {"弹壳", gunforge::kColorCase},
        };

        int index = 0;
        for (const LegendEntry& entry : entries)
        {
            ImGui::PushID(index);
            const ImVec4 imColor{
                entry.color.r / 255.0f,
                entry.color.g / 255.0f,
                entry.color.b / 255.0f,
                1.0f,
            };
            ImGui::ColorButton("##part", imColor,
                               ImGuiColorEditFlags_NoTooltip,
                               {18.0f, 14.0f});
            ImGui::SameLine();
            ImGui::TextUnformatted(entry.name);
            ImGui::PopID();
            if ((index % 2) == 0)
            {
                ImGui::SameLine(172.0f);
            }
            ++index;
        }
    }

    ImGui::PopStyleVar();
    ImGui::End();
    rlImGuiEnd();
#else
    (void)stateName;
    (void)completedCycles;
    (void)timeInState;
    (void)tuning;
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
