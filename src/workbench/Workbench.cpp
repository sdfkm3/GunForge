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

WorkbenchCommand Workbench::Draw(
    const std::string& stateName,
    const unsigned int completedCycles,
    const float timeInState,
    MechanismTuning& tuning,
    const HammerModuleView& hammerView,
    const BoltModuleView& boltView,
    const TriggerModuleView& triggerView,
    const BulletModuleView& bulletView)
{
#if GUNFORGE_ENABLE_IMGUI
    if (!initialized_)
    {
        return WorkbenchCommand::None;
    }

    WorkbenchCommand command = WorkbenchCommand::None;
    rlImGuiBegin();

    const ImGuiIO& io = ImGui::GetIO();
    if (firstDraw_)
    {
        // imgui.ini may still contain the old top-left position. Anchor the
        // workbench on the right once per launch so the HUD is never covered;
        // afterwards the user is free to move the window again.
        const float windowWidth = std::clamp(io.DisplaySize.x * 0.31f, 350.0f, 410.0f);
        const float windowHeight = std::min(700.0f, std::max(380.0f, io.DisplaySize.y - 16.0f));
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
    if (ImGui::Button("打开行为包工坊 · 设计并烘焙模块 (F2)", {-1.0f, 30.0f}))
    {
        command = WorkbenchCommand::OpenPackageStudio;
    }
    ImGui::Separator();

    if (ImGui::CollapsingHeader("击锤模块 · 行为包装配", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushID("hammer_module");
        if (hammerView.bakedActive)
        {
            ImGui::TextColored({0.98f, 0.78f, 0.35f, 1.0f},
                               "驱动：行为包烘焙轨迹（无实时刚体）");
            ImGui::Text("模块状态：%s    事件 #%u", hammerView.stateName.c_str(),
                        hammerView.eventCount);
            ImGui::Text("最近事件：%s", hammerView.lastEventName.c_str());
            ImGui::Text("Host %.3f s   行为包 %.3f s",
                        hammerView.hostTimeSeconds, hammerView.cycleTimeSeconds);
            if (hammerView.plannedStrikeSeconds >= 0.0f)
            {
                ImGui::Text("撞针代理接触计划：%.4f s", hammerView.plannedStrikeSeconds);
            }
            else
            {
                ImGui::TextDisabled("撞针代理：尚未计算接触时刻");
            }
            if (!hammerView.notice.empty())
            {
                ImGui::TextWrapped("%s", hammerView.notice.c_str());
            }
            if (ImGui::Button("待击"))
            {
                command = WorkbenchCommand::CockHammerModule;
            }
            ImGui::SameLine();
            if (ImGui::Button("释放"))
            {
                command = WorkbenchCommand::ReleaseHammerModule;
            }
            ImGui::SameLine();
            if (ImGui::Button("重置"))
            {
                command = WorkbenchCommand::ResetHammerModule;
            }
            if (ImGui::Button("切回实时 Jolt"))
            {
                command = WorkbenchCommand::UseLiveHammer;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("H 切换待击/释放");
        }
        else
        {
            ImGui::TextColored({0.58f, 0.80f, 0.96f, 1.0f},
                               "驱动：实时 Jolt 铰链 + 角速度伺服");
            if (!hammerView.notice.empty())
            {
                ImGui::TextWrapped("%s", hammerView.notice.c_str());
            }
            if (ImGui::Button("装入击锤行为包"))
            {
                command = WorkbenchCommand::UseBakedHammer;
            }
            ImGui::TextDisabled("按当前击锤角度烘焙，约需 0.3 秒");
        }
        ImGui::PopID();
    }

    if (ImGui::CollapsingHeader("枪机与撞针模块 · 行为包装配", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushID("bolt_module");
        if (boltView.bakedActive)
        {
            ImGui::TextColored({0.98f, 0.78f, 0.35f, 1.0f},
                               "驱动：烘焙轨迹（枪机 + 撞针，无实时刚体）");
            ImGui::Text("模块状态：%s    事件 #%u", boltView.stateName.c_str(),
                        boltView.eventCount);
            ImGui::Text("最近事件：%s", boltView.lastEventName.c_str());
            ImGui::Text("枪机 X %.3f   撞针 +%.3f   Host %.3f s",
                        boltView.boltX, boltView.pinOffset, boltView.hostTimeSeconds);
            if (!boltView.notice.empty())
            {
                ImGui::TextWrapped("%s", boltView.notice.c_str());
            }
            if (!boltView.canOpen)
            {
                ImGui::BeginDisabled();
            }
            if (ImGui::Button("开锁"))
            {
                command = WorkbenchCommand::OpenBoltModule;
            }
            if (!boltView.canOpen)
            {
                ImGui::EndDisabled();
            }
            ImGui::SameLine();
            if (!boltView.canClose)
            {
                ImGui::BeginDisabled();
            }
            if (ImGui::Button("闭锁"))
            {
                command = WorkbenchCommand::CloseBoltModule;
            }
            if (!boltView.canClose)
            {
                ImGui::EndDisabled();
            }
            ImGui::SameLine();
            if (ImGui::Button("重置"))
            {
                command = WorkbenchCommand::ResetBoltModule;
            }
            if (ImGui::Button("切回实时 Jolt"))
            {
                command = WorkbenchCommand::UseLiveBolt;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("B 开锁/闭锁");
        }
        else
        {
            ImGui::TextColored({0.58f, 0.80f, 0.96f, 1.0f},
                               "驱动：实时 Jolt 滑块 + 速度伺服");
            if (!boltView.notice.empty())
            {
                ImGui::TextWrapped("%s", boltView.notice.c_str());
            }
            if (ImGui::Button("装入枪机与撞针行为包"))
            {
                command = WorkbenchCommand::UseBakedBolt;
            }
            ImGui::TextDisabled("按当前枪机前/后端位置烘焙，约需 0.5 秒");
        }
        ImGui::PopID();
    }

    if (ImGui::CollapsingHeader("扳机模块 · 行为包装配", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushID("trigger_module");
        if (triggerView.bakedActive)
        {
            ImGui::TextColored({0.98f, 0.78f, 0.35f, 1.0f},
                               "驱动：烘焙轨迹（扣压 → Break → 回位）");
            ImGui::Text("模块状态：%s    事件 #%u", triggerView.stateName.c_str(),
                        triggerView.eventCount);
            ImGui::Text("最近事件：%s", triggerView.lastEventName.c_str());
            ImGui::Text("Host %.3f s   行为包 %.3f s",
                        triggerView.hostTimeSeconds, triggerView.cycleTimeSeconds);
            if (!triggerView.notice.empty())
            {
                ImGui::TextWrapped("%s", triggerView.notice.c_str());
            }
            if (!triggerView.canPull)
            {
                ImGui::BeginDisabled();
            }
            if (ImGui::Button("扣下"))
            {
                command = WorkbenchCommand::PullTriggerModule;
            }
            if (!triggerView.canPull)
            {
                ImGui::EndDisabled();
            }
            ImGui::SameLine();
            if (!triggerView.canRelease)
            {
                ImGui::BeginDisabled();
            }
            if (ImGui::Button("释放"))
            {
                command = WorkbenchCommand::ReleaseTriggerModule;
            }
            if (!triggerView.canRelease)
            {
                ImGui::EndDisabled();
            }
            ImGui::SameLine();
            if (ImGui::Button("重置"))
            {
                command = WorkbenchCommand::ResetTriggerModule;
            }
            ImGui::SameLine();
            if (ImGui::Button("切回实时按键"))
            {
                command = WorkbenchCommand::UseLiveTrigger;
            }
            ImGui::TextDisabled("T：扣下触发 Break，松开后回位");
        }
        else
        {
            ImGui::TextColored({0.58f, 0.80f, 0.96f, 1.0f},
                               "驱动：实时按键轨迹（T 直接触发）");
            if (!triggerView.notice.empty())
            {
                ImGui::TextWrapped("%s", triggerView.notice.c_str());
            }
            if (ImGui::Button("装入扳机行为包"))
            {
                command = WorkbenchCommand::UseBakedTrigger;
            }
            ImGui::TextDisabled("烘焙扣压、释放点 Break 与回位轨迹");
        }
        ImGui::PopID();
    }

    if (ImGui::CollapsingHeader("子弹模块 · 行为包装配", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushID("bullet_module");
        if (bulletView.bakedActive)
        {
            ImGui::TextColored({0.98f, 0.78f, 0.35f, 1.0f},
                               "驱动：烘焙轨迹（推进 → 出膛 → 下游）");
            ImGui::Text("模块状态：%s    事件 #%u", bulletView.stateName.c_str(),
                        bulletView.eventCount);
            ImGui::Text("最近事件：%s", bulletView.lastEventName.c_str());
            ImGui::Text("弹头 X %.3f   速度 %.2f   Host %.3f s",
                        bulletView.bulletX, bulletView.bulletVelocityX,
                        bulletView.hostTimeSeconds);
            if (!bulletView.notice.empty())
            {
                ImGui::TextWrapped("%s", bulletView.notice.c_str());
            }
            if (!bulletView.canLaunch)
            {
                ImGui::BeginDisabled();
            }
            if (ImGui::Button("试射"))
            {
                command = WorkbenchCommand::LaunchBulletModule;
            }
            if (!bulletView.canLaunch)
            {
                ImGui::EndDisabled();
            }
            ImGui::SameLine();
            if (ImGui::Button("重置"))
            {
                command = WorkbenchCommand::ResetBulletModule;
            }
            ImGui::SameLine();
            if (ImGui::Button("切回实时枪口"))
            {
                command = WorkbenchCommand::UseLiveBullet;
            }
            ImGui::TextDisabled("实弹击发会自动启动；试射只播放弹头轨迹");
        }
        else
        {
            ImGui::TextColored({0.58f, 0.80f, 0.96f, 1.0f},
                               "驱动：旧版枪口闪光（无弹道）");
            if (!bulletView.notice.empty())
            {
                ImGui::TextWrapped("%s", bulletView.notice.c_str());
            }
            if (ImGui::Button("装入子弹行为包"))
            {
                command = WorkbenchCommand::UseBakedBullet;
            }
            ImGui::TextDisabled("烘焙膛内加速、出膛事件与下游滑行");
        }
        ImGui::PopID();
    }

    ImGui::Separator();
    if (ImGui::CollapsingHeader("操作说明（鼠标 / 键盘）"))
    {
        ImGui::BulletText("右键环绕 · 滚轮缩放");
        ImGui::BulletText("左键拖枪机；实时 Jolt 模式可向下扳击锤；B 换端");
        ImGui::BulletText("行为包模式：待击/释放按钮，或 H / T");
        ImGui::BulletText("R 装弹一发 · 按住 T 扣扳机 · H 击锤切换");
        ImGui::BulletText("X 抽壳 · E 抛壳（各阶段有效）· U 强制开锁");
        ImGui::BulletText("扳机与子弹默认也是行为包装配：T 经扳机 Break 释放击锤，实弹击发自动播放弹道");
        ImGui::BulletText("F2 或顶部按钮：打开行为包工坊，调参数、烘焙、预览并导出 JSON");
        ImGui::TextDisabled("空仓开锁直接回空仓，不产生弹壳");
    }

    ImGui::Separator();
    if (ImGui::CollapsingHeader("结构参数（实时生效）", ImGuiTreeNodeFlags_DefaultOpen))
    {
        const bool hammerParamsLocked = hammerView.bakedActive;
        const bool boltParamsLocked = boltView.bakedActive;
        ImGui::PushItemWidth(140.0f);
        ImGui::BeginDisabled(boltParamsLocked);
        ImGui::DragFloat("枪机前端 X", &tuning.boltForwardX, 0.005f, -0.60f, 0.0f, "%.2f");
        ImGui::DragFloat("枪机后端 X", &tuning.boltRearX, 0.005f, -1.20f, -0.30f, "%.2f");
        ImGui::DragFloat("到位阈值", &tuning.boltForwardThreshold, 0.005f, -1.20f, 0.0f, "%.2f");
        ImGui::DragFloat("开锁阈值", &tuning.boltUnlockedThreshold, 0.005f, -1.20f, 0.0f, "%.2f");
        ImGui::DragFloat("端点吸附", &tuning.boltSnapRange, 0.002f, 0.0f, 0.20f, "%.2f");
        ImGui::EndDisabled();
        ImGui::BeginDisabled(hammerParamsLocked);
        ImGui::DragFloat("击锤静止角", &tuning.hammerRestAngle, 0.01f, -1.20f, 0.60f, "%.2f");
        ImGui::DragFloat("击锤待击角", &tuning.hammerCockedAngle, 0.01f, 0.50f, 2.65f, "%.2f");
        ImGui::DragFloat("待击卡入阈值", &tuning.hammerCockThreshold, 0.01f, -1.00f, 2.60f, "%.2f");
        ImGui::EndDisabled();
        ImGui::PopItemWidth();
        if (hammerParamsLocked || boltParamsLocked)
        {
            ImGui::TextDisabled("行为包模式锁定对应结构参数；切回实时 Jolt 可调");
        }
        if (ImGui::SmallButton("还原默认参数"))
        {
            tuning = MechanismTuning{};
            if (hammerView.bakedActive || boltView.bakedActive)
            {
                command = WorkbenchCommand::RebakeModules;
            }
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
    return command;
#else
    (void)stateName;
    (void)completedCycles;
    (void)timeInState;
    (void)tuning;
    (void)hammerView;
    (void)boltView;
    (void)triggerView;
    (void)bulletView;
    return WorkbenchCommand::None;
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
