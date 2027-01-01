#include "workbench/Workbench.hpp"

#include <algorithm>
#include <cmath>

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

void DrawLiveFourBar(const RealtimeFireView& view)
{
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float width = std::max(280.0f, ImGui::GetContentRegionAvail().x);
    const float height = 236.0f;
    ImGui::Dummy(ImVec2(width, height));

    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImVec2 minScreen = origin;
    const ImVec2 maxScreen(origin.x + width, origin.y + height);
    draw->PushClipRect(minScreen, maxScreen, true);
    draw->AddRectFilled(minScreen, maxScreen, IM_COL32(13, 19, 27, 255), 8.0f);
    draw->AddRect(minScreen, maxScreen, IM_COL32(56, 78, 99, 255), 8.0f, 0, 1.4f);

    constexpr float xMin = -2.15f;
    constexpr float xMax = -0.45f;
    constexpr float yMin = 0.22f;
    constexpr float yMax = 1.49f;
    const float scale = std::min(
        (width - 14.0f) / (xMax - xMin),
        (height - 14.0f) / (yMax - yMin));
    const float centerX = origin.x + width * 0.5f;
    const float centerY = origin.y + height * 0.5f;
    const float worldCenterX = (xMin + xMax) * 0.5f;
    const float worldCenterY = (yMin + yMax) * 0.5f;
    const auto map = [&](const float x, const float y) -> ImVec2
    {
        return ImVec2(
            centerX + (x - worldCenterX) * scale,
            centerY - (y - worldCenterY) * scale);
    };

    // Light world grid for a readable schematic, not part of the body graph.
    for (float gx = -2.0f; gx <= -0.5f; gx += 0.5f)
    {
        draw->AddLine(map(gx, yMin), map(gx, yMax), IM_COL32(27, 39, 52, 255), 1.0f);
    }
    for (float gy = 0.25f; gy <= 1.25f; gy += 0.25f)
    {
        draw->AddLine(map(xMin, gy), map(xMax, gy), IM_COL32(27, 39, 52, 255), 1.0f);
    }

    const auto limb = [&](const ImVec2 a, const ImVec2 b, const ImU32 color, const float thickness)
    {
        draw->AddLine(a, b, IM_COL32(0, 0, 0, 190), thickness + 4.0f);
        draw->AddLine(a, b, color, thickness);
        draw->AddCircleFilled(a, thickness * 0.55f, color);
        draw->AddCircleFilled(b, thickness * 0.55f, color);
    };
    const auto point = [&](const float px, const float py, const float angle, const float radius)
    {
        return ImVec2(px + std::cos(angle) * radius, py + std::sin(angle) * radius);
    };
    const auto mapPoint = [&](const ImVec2 p) { return map(p.x, p.y); };

    const ImU32 hammerColor = IM_COL32(137, 151, 166, 255);
    const bool triggerActive = view.triggerState != "Idle";
    const ImU32 triggerColor = triggerActive
        ? IM_COL32(242, 193, 78, 255)
        : IM_COL32(74, 163, 223, 255);
    const ImU32 searColor = IM_COL32(227, 139, 60, 255);
    const ImU32 pinAColor = IM_COL32(242, 193, 78, 255);
    const ImU32 pinBColor = IM_COL32(93, 242, 161, 255);

    // Hammer is shown from its live Jolt hinge angle; it is background context
    // for the trigger/sear four-bar rather than a drawn proxy.
    const ImVec2 hammerTip = mapPoint(
        point(view.hammerPivotX, view.hammerPivotY, view.hammerAngle, view.hammerLength));
    limb(map(view.hammerPivotX, view.hammerPivotY), hammerTip, hammerColor, 8.0f);
    draw->AddCircleFilled(map(view.hammerPivotX, view.hammerPivotY), 3.0f, hammerColor);

    const ImVec2 triggerTip = mapPoint(
        point(view.triggerPivotX, view.triggerPivotY, view.triggerAngle, view.triggerLength));
    limb(map(view.triggerPivotX, view.triggerPivotY), triggerTip, triggerColor, 10.0f);
    const ImVec2 searTip = mapPoint(
        point(view.searPivotX, view.searPivotY, view.searAngle, view.searLength));
    limb(map(view.searPivotX, view.searPivotY), searTip, searColor, 9.0f);

    const ImVec2 pinA = map(view.triggerPinX, view.triggerPinY);
    const ImVec2 pinB = map(view.searPinX, view.searPinY);
    const ImVec2 linkMid((pinA.x + pinB.x) * 0.5f, (pinA.y + pinB.y) * 0.5f);
    if (view.linkGeometryValid)
    {
        const float stretch = std::abs(view.linkDistance - view.linkRestLength);
        const ImU32 linkColor = stretch < 0.01f
            ? IM_COL32(93, 242, 161, 255)
            : IM_COL32(255, 90, 95, 255);
        draw->AddLine(pinA, pinB, IM_COL32(0, 0, 0, 190), 7.0f);
        draw->AddLine(pinA, pinB, linkColor, 3.5f);
        draw->AddCircleFilled(pinA, 4.5f, pinAColor);
        draw->AddCircleFilled(pinB, 4.5f, pinBColor);
        draw->AddCircle(pinA, 7.5f, linkColor, 12, 1.2f);
        draw->AddCircle(pinB, 7.5f, linkColor, 12, 1.2f);
    }

    const float pivotRadius = 5.0f;
    draw->AddCircleFilled(map(view.triggerPivotX, view.triggerPivotY), pivotRadius,
                          IM_COL32(74, 163, 223, 255));
    draw->AddCircleFilled(map(view.searPivotX, view.searPivotY), pivotRadius,
                          IM_COL32(227, 139, 60, 255));
    draw->AddCircleFilled(map(view.triggerPivotX, view.triggerPivotY), 2.0f,
                          IM_COL32(13, 19, 27, 255));
    draw->AddCircleFilled(map(view.searPivotX, view.searPivotY), 2.0f,
                          IM_COL32(13, 19, 27, 255));

    ImFont* font = ImGui::GetFont();
    const ImU32 labelColor = IM_COL32(222, 232, 241, 255);
    const auto tag = [&](const ImVec2 p, const char* text, const ImU32 color, const ImVec2 offset)
    {
        const ImVec2 size = font->CalcTextSizeA(12.0f, 1000.0f, 0.0f, text);
        const ImVec2 at(p.x + offset.x, p.y + offset.y);
        draw->AddRectFilled(
            ImVec2(at.x - 3.0f, at.y - 1.0f),
            ImVec2(at.x + size.x + 3.0f, at.y + size.y + 1.0f),
            IM_COL32(9, 13, 19, 220), 3.0f);
        draw->AddText(font, 12.0f, at, color, text);
    };
    const auto midpoint = [](const ImVec2 a, const ImVec2 b)
    {
        return ImVec2((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f);
    };
    tag(midpoint(map(view.hammerPivotX, view.hammerPivotY), hammerTip),
        "击锤", hammerColor, ImVec2(6.0f, -15.0f));
    tag(midpoint(map(view.triggerPivotX, view.triggerPivotY), triggerTip),
        "扳机", triggerColor, ImVec2(-30.0f, 5.0f));
    tag(midpoint(map(view.searPivotX, view.searPivotY), searTip),
        "阻铁", IM_COL32(255, 170, 72, 255), ImVec2(6.0f, -15.0f));
    if (view.linkGeometryValid)
    {
        const float stretch = std::abs(view.linkDistance - view.linkRestLength);
        const ImU32 linkColor = stretch < 0.01f
            ? IM_COL32(93, 242, 161, 255)
            : IM_COL32(255, 90, 95, 255);
        tag(linkMid, "连杆 L", linkColor, ImVec2(-10.0f, 9.0f));
    }
    draw->AddText(font, 12.0f, ImVec2(pinA.x + 8.0f, pinA.y - 7.0f), pinAColor, "A");
    draw->AddText(font, 12.0f, ImVec2(pinB.x + 8.0f, pinB.y - 7.0f), pinBColor, "B");
    draw->AddText(font, 12.0f, ImVec2(map(view.triggerPivotX, view.triggerPivotY).x + 8.0f,
                                      map(view.triggerPivotX, view.triggerPivotY).y - 7.0f),
                  labelColor, "T");
    draw->AddText(font, 12.0f, ImVec2(map(view.searPivotX, view.searPivotY).x + 8.0f,
                                      map(view.searPivotX, view.searPivotY).y - 7.0f),
                  labelColor, "S");
    draw->AddText(font, 11.0f, ImVec2(origin.x + 8.0f, origin.y + 6.0f),
                  IM_COL32(111, 134, 155, 255), "LIVE JOLT");
    draw->PopClipRect();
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
    const BulletModuleView& bulletView,
    const RealtimeFireView& realtimeFireView)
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

    if (realtimeFireView.active)
    {
        ImGui::PushID("realtime_fire_group");
        ImGui::TextColored(
            {0.55f, 0.92f, 0.62f, 1.0f},
            realtimeFireView.linkExperiment
                ? "四连杆实验 · 扳机 → 阻铁（实时物理映射）"
                : "实时物理击发组 · 共享 Jolt 世界（实验）");
        ImGui::Text("击锤 %s   扳机 %s   撞针 %s",
                    realtimeFireView.hammerState.c_str(),
                    realtimeFireView.triggerState.c_str(),
                    realtimeFireView.pinState.c_str());
        ImGui::Text("实时积分 %.3f s   事件 #%u   最近 %s",
                    realtimeFireView.timeSeconds, realtimeFireView.eventCount,
                    realtimeFireView.lastEventName.c_str());
        ImGui::Text("击锤 %.3f rad   扳机 %.3f rad   撞针 %.3f",
                    realtimeFireView.hammerAngle, realtimeFireView.triggerAngle,
                    realtimeFireView.pinOffset);
        if (realtimeFireView.linkExperiment)
        {
            ImGui::TextColored({1.0f, 0.67f, 0.30f, 1.0f},
                               "阻铁 θs %.3f rad", realtimeFireView.searAngle);
            ImGui::SameLine();
            ImGui::Text("|AB| %.4f / L %.4f",
                        realtimeFireView.linkDistance, realtimeFireView.linkRestLength);
            if (realtimeFireView.linkGeometryValid)
            {
                DrawLiveFourBar(realtimeFireView);
                ImGui::Text("A(%.3f, %.3f)  B(%.3f, %.3f)",
                            realtimeFireView.triggerPinX, realtimeFireView.triggerPinY,
                            realtimeFireView.searPinX, realtimeFireView.searPinY);
                ImGui::TextDisabled("橙=阻铁  灰=击锤  蓝/金=扳机  绿=连杆");
            }
            else
            {
                ImGui::TextDisabled("四连杆几何尚未就绪");
            }
            if (ImGui::Button("切回稳定阻铁模式"))
            {
                command = WorkbenchCommand::UseRealtimeFireGroup;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("红杆=约束误差 >0.01");
        }
        else
        {
            if (ImGui::Button("切到四连杆实验（动态结构）"))
            {
                command = WorkbenchCommand::UseRealtimeFireLinkGroup;
            }
            ImGui::TextDisabled("四连杆：扳机经 DistanceConstraint 带动重排后的阻铁；击锤/撞针仍真实接触");
            ImGui::TextDisabled("蓝图枪械零件/端点/碰撞箱/弹簧/装配求解 → 行为包工坊 (F2)");
        }
        if (!realtimeFireView.notice.empty())
        {
            ImGui::TextWrapped("%s", realtimeFireView.notice.c_str());
        }
        if (ImGui::Button("待击"))
        {
            command = WorkbenchCommand::RealtimeCockHammer;
        }
        ImGui::SameLine();
        if (ImGui::Button("扣下"))
        {
            command = WorkbenchCommand::RealtimePullTrigger;
        }
        ImGui::SameLine();
        if (ImGui::Button("释放扳机"))
        {
            command = WorkbenchCommand::RealtimeReleaseTrigger;
        }
        ImGui::SameLine();
        if (ImGui::Button("重置"))
        {
            command = WorkbenchCommand::RealtimeReset;
        }
        if (ImGui::Button("切回烘焙击发组"))
        {
            command = WorkbenchCommand::UseBakedFireGroup;
        }
        ImGui::SameLine();
        ImGui::TextDisabled("H 待击/释放 · T 实时扣压");
        ImGui::PopID();
        ImGui::Separator();
    }
    else
    {
        ImGui::PushID("realtime_fire_toggle");
        if (ImGui::Button("开始实时物理：扳机 + 击锤 + 撞针", {-1.0f, 28.0f}))
        {
            command = WorkbenchCommand::UseRealtimeFireGroup;
        }
        if (ImGui::Button("开始四连杆实验（动态物理映射）", {-1.0f, 28.0f}))
        {
            command = WorkbenchCommand::UseRealtimeFireLinkGroup;
        }
        ImGui::TextDisabled("四连杆：扳机—阻铁刚性连杆实时驱动；下置短行程击锤沿轴线撞击撞针");
        ImGui::TextDisabled("要用蓝图直线/圆/圆弧设计枪械零件并加端点/碰撞箱/弹簧，打开行为包工坊（F2）→ 蓝图枪械 · 物理设计");
        if (!realtimeFireView.notice.empty())
        {
            ImGui::TextWrapped("%s", realtimeFireView.notice.c_str());
        }
        ImGui::TextDisabled("共享 Jolt 实时积分替代这三个烘焙包；枪机与子弹仍为行为包");
        ImGui::PopID();
        ImGui::Separator();
    }

    if (!realtimeFireView.active
        && ImGui::CollapsingHeader("击锤模块 · 行为包装配", ImGuiTreeNodeFlags_DefaultOpen))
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

    if (!realtimeFireView.active
        && ImGui::CollapsingHeader("扳机模块 · 行为包装配", ImGuiTreeNodeFlags_DefaultOpen))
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
    (void)realtimeFireView;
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
