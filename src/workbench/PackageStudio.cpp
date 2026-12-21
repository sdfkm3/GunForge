#include "workbench/PackageStudio.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>

#include "modules/BoltGroupAssembly.hpp"
#include "modules/BoltModule.hpp"
#include "modules/BulletModule.hpp"
#include "modules/HammerModule.hpp"
#include "modules/HammerPlayback.hpp"
#include "modules/TriggerModule.hpp"

#if GUNFORGE_ENABLE_IMGUI
#include "imgui.h"
#include "rlImGui.h"
#endif

namespace gunforge
{

#if GUNFORGE_ENABLE_IMGUI

namespace
{

constexpr ImU32 kColorCanvas = IM_COL32(10, 13, 18, 255);
constexpr ImU32 kColorGrid = IM_COL32(28, 36, 48, 255);
constexpr ImU32 kColorTitle = IM_COL32(240, 196, 95, 255);
constexpr ImU32 kColorMuted = IM_COL32(150, 164, 182, 255);
constexpr ImU32 kColorBlue = IM_COL32(120, 190, 255, 255);
constexpr ImU32 kColorBlueFill = IM_COL32(90, 170, 255, 68);
constexpr ImU32 kColorLightBlue = IM_COL32(130, 220, 255, 255);
constexpr ImU32 kColorLightBlueFill = IM_COL32(120, 210, 255, 56);
constexpr ImU32 kColorGold = IM_COL32(240, 196, 95, 255);
constexpr ImU32 kColorGoldFill = IM_COL32(240, 196, 95, 70);
constexpr ImU32 kColorOrange = IM_COL32(255, 142, 70, 255);
constexpr ImU32 kColorOrangeFill = IM_COL32(255, 142, 70, 52);
constexpr ImU32 kColorRed = IM_COL32(255, 92, 80, 255);
constexpr ImU32 kColorRedFill = IM_COL32(255, 92, 80, 75);

struct Bounds2D
{
    float minX = 1.0e9f;
    float maxX = -1.0e9f;
    float minY = 1.0e9f;
    float maxY = -1.0e9f;

    void AddPoint(const float x, const float y)
    {
        minX = std::min(minX, x);
        maxX = std::max(maxX, x);
        minY = std::min(minY, y);
        maxY = std::max(maxY, y);
    }

    void AddBox(const CollisionBox& box)
    {
        const float cosine = std::cos(box.rotationZ);
        const float sine = std::sin(box.rotationZ);
        for (const float sx : {-1.0f, 1.0f})
        {
            for (const float sy : {-1.0f, 1.0f})
            {
                AddPoint(
                    box.centerX + sx * box.halfX * cosine - sy * box.halfY * sine,
                    box.centerY + sx * box.halfX * sine + sy * box.halfY * cosine);
            }
        }
    }

    [[nodiscard]] bool IsValid() const
    {
        return maxX >= minX && maxY >= minY;
    }
};

struct CanvasMap
{
    ImVec2 center{};
    float midX = 0.0f;
    float midY = 0.0f;
    float scale = 1.0f;

    [[nodiscard]] ImVec2 ToScreen(const float x, const float y) const
    {
        return {center.x + (x - midX) * scale, center.y - (y - midY) * scale};
    }
};

[[nodiscard]] Bounds2D ComputeHammerPreviewBounds(const HammerBehaviorPackage& package)
{
    Bounds2D bounds{};
    for (const HammerFrame& frame : package.frames)
    {
        for (const CollisionBox& box : frame.collisionBoxes)
        {
            bounds.AddBox(box);
        }
    }
    bounds.AddBox(MakeHammerFiringPinProbe(package.design));
    bounds.AddPoint(package.design.pivotX, package.design.pivotY);
    return bounds;
}

[[nodiscard]] Bounds2D ComputeBoltPreviewBounds(const BoltGroupBehaviorPackage& package)
{
    Bounds2D bounds{};
    for (const BoltCycleFrame& frame : package.boltFrames)
    {
        for (const CollisionBox& box : frame.collisionBoxes)
        {
            bounds.AddBox(box);
        }
    }
    for (const PinStrikeFrame& frame : package.pinFrames)
    {
        bounds.AddBox(frame.pinCollisionBox);
    }
    bounds.AddPoint(package.design.openX - 0.15f, 1.0f);
    bounds.AddPoint(package.design.closedX + 0.55f, 1.0f);
    return bounds;
}

[[nodiscard]] Bounds2D ComputeTriggerPreviewBounds(const TriggerBehaviorPackage& package)
{
    Bounds2D bounds{};
    for (const TriggerFrame& frame : package.frames)
    {
        for (const CollisionBox& box : frame.collisionBoxes)
        {
            bounds.AddBox(box);
        }
    }
    bounds.AddPoint(package.design.pivotX, package.design.pivotY);
    return bounds;
}

[[nodiscard]] Bounds2D ComputeBulletPreviewBounds(const BulletBehaviorPackage& package)
{
    Bounds2D bounds{};
    bounds.AddPoint(package.design.startX, 1.0f);
    bounds.AddPoint(package.design.endX, 1.0f);
    bounds.AddBox(package.frames.empty()
        ? ComputeBulletCollisionBox(package.design, package.design.startX)
        : package.frames.front().collisionBox);
    bounds.AddBox(package.frames.empty()
        ? ComputeBulletCollisionBox(package.design, package.design.startX)
        : package.frames.back().collisionBox);
    return bounds;
}

[[nodiscard]] CanvasMap FitCanvas(
    const Bounds2D& bounds,
    const ImVec2 areaPosition,
    const ImVec2 areaSize,
    const float padding)
{
    CanvasMap map{};
    map.center = {areaPosition.x + areaSize.x * 0.5f, areaPosition.y + areaSize.y * 0.5f};
    map.midX = (bounds.minX + bounds.maxX) * 0.5f;
    map.midY = (bounds.minY + bounds.maxY) * 0.5f;
    const float worldWidth = std::max(0.05f, bounds.maxX - bounds.minX);
    const float worldHeight = std::max(0.05f, bounds.maxY - bounds.minY);
    const float availableWidth = std::max(20.0f, areaSize.x - padding * 2.0f);
    const float availableHeight = std::max(20.0f, areaSize.y - padding * 2.0f);
    map.scale = std::min(availableWidth / worldWidth, availableHeight / worldHeight);
    return map;
}

void DrawBox2D(
    ImDrawList* drawList,
    const CanvasMap& map,
    const CollisionBox& box,
    const ImU32 fill,
    const ImU32 outline,
    const float thickness = 2.0f)
{
    const float cosine = std::cos(box.rotationZ);
    const float sine = std::sin(box.rotationZ);
    const float signs[4][2] = {{-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}};
    std::array<ImVec2, 4> points{};
    for (int i = 0; i < 4; ++i)
    {
        const float localX = signs[i][0] * box.halfX;
        const float localY = signs[i][1] * box.halfY;
        points[static_cast<std::size_t>(i)] = map.ToScreen(
            box.centerX + localX * cosine - localY * sine,
            box.centerY + localX * sine + localY * cosine);
    }
    drawList->AddConvexPolyFilled(points.data(), 4, fill);
    drawList->AddPolyline(points.data(), 4, outline, ImDrawFlags_Closed, thickness);
}

void DrawCanvasBackdrop(
    ImDrawList* drawList,
    const ImVec2 position,
    const ImVec2 size,
    const char* title,
    const char* legend)
{
    drawList->AddRectFilled(position, {position.x + size.x, position.y + size.y}, kColorCanvas);
    drawList->AddRect(position, {position.x + size.x, position.y + size.y}, IM_COL32(52, 66, 86, 255));
    for (float x = position.x + 32.0f; x < position.x + size.x; x += 48.0f)
    {
        drawList->AddLine({x, position.y + 1.0f}, {x, position.y + size.y - 1.0f}, kColorGrid);
    }
    for (float y = position.y + 30.0f; y < position.y + size.y; y += 42.0f)
    {
        drawList->AddLine({position.x + 1.0f, y}, {position.x + size.x - 1.0f, y}, kColorGrid);
    }
    drawList->AddText({position.x + 14.0f, position.y + 9.0f}, kColorTitle, title);
    if (legend != nullptr)
    {
        const ImVec2 legendSize = ImGui::CalcTextSize(legend);
        drawList->AddText(
            {position.x + size.x - legendSize.x - 14.0f, position.y + size.y - legendSize.y - 10.0f},
            kColorMuted,
            legend);
    }
}

void DrawCenteredMessage(ImDrawList* drawList, const ImVec2 position, const ImVec2 size, const char* text)
{
    const ImVec2 textSize = ImGui::CalcTextSize(text);
    drawList->AddText(
        {position.x + (size.x - textSize.x) * 0.5f, position.y + (size.y - textSize.y) * 0.5f},
        kColorMuted,
        text);
}

[[nodiscard]] std::string HexHash(const std::uint32_t hash)
{
    std::ostringstream stream;
    stream << "0x" << std::hex << std::uppercase << hash;
    return stream.str();
}

[[nodiscard]] std::string FormatSeconds(const double seconds)
{
    char buffer[32]{};
    std::snprintf(buffer, sizeof(buffer), "%.3f", seconds);
    return buffer;
}

[[nodiscard]] std::string FormatHashSeconds(const double seconds)
{
    char buffer[32]{};
    std::snprintf(buffer, sizeof(buffer), "%.4f", seconds);
    return buffer;
}

[[nodiscard]] std::string SanitizeFileName(const std::string& raw, const std::string& fallback)
{
    std::string stem;
    for (const unsigned char character : raw)
    {
        if (std::isalnum(character) != 0 || character == '_' || character ==
            '-' || character == '.')
        {
            stem.push_back(static_cast<char>(character));
        }
        else if (!std::isspace(character))
        {
            stem.push_back('_');
        }
    }
    while (!stem.empty() && (stem.front() == '.' || stem.front() == ' '))
    {
        stem.erase(stem.begin());
    }
    while (!stem.empty() && (stem.back() == '.' || stem.back() == ' '))
    {
        stem.pop_back();
    }
    if (stem.empty() || stem == "." || stem == "..")
    {
        stem = fallback;
    }

    const std::string extension = ".json";
    if (stem.size() >= extension.size()
        && std::equal(
            extension.rbegin(),
            extension.rend(),
            stem.rbegin(),
            [](const char a, const char b)
            {
                return static_cast<char>(std::tolower(static_cast<unsigned char>(a)))
                    == static_cast<char>(std::tolower(static_cast<unsigned char>(b)));
            }))
    {
        stem.erase(stem.size() - extension.size());
        if (stem.empty())
        {
            stem = fallback;
        }
    }
    return stem;
}

} // namespace

struct PackageStudio::Impl
{
    enum class Kind
    {
        Hammer,
        BoltGroup,
        Trigger,
        Bullet,
    };

    bool initialized = false;
    Kind kind = Kind::Hammer;

    HammerDesign hammerDesign{};
    BoltGroupDesign boltDesign{};
    TriggerDesign triggerDesign{};
    BulletDesign bulletDesign{};
    bool hammerDirty = false;
    bool boltDirty = false;
    bool triggerDirty = false;
    bool bulletDirty = false;
    std::optional<HammerBehaviorPackage> hammerPackage;
    std::optional<BoltGroupBehaviorPackage> boltPackage;
    std::optional<TriggerBehaviorPackage> triggerPackage;
    std::optional<BulletBehaviorPackage> bulletPackage;

    bool playing = false;
    float playTimeSeconds = 0.0f;
    float playSpeed = 0.5f;

    bool lastBakeOk = false;
    std::string lastBakeMessage;
    bool exportOk = false;
    std::string exportMessage;
    std::filesystem::path exportRoot;
    std::array<char, 128> packageName{};

    [[nodiscard]] bool HasPackage() const
    {
        switch (kind)
        {
        case Kind::Hammer: return hammerPackage.has_value();
        case Kind::BoltGroup: return boltPackage.has_value();
        case Kind::Trigger: return triggerPackage.has_value();
        case Kind::Bullet: return bulletPackage.has_value();
        }
        return false;
    }

    [[nodiscard]] bool IsDirty() const
    {
        switch (kind)
        {
        case Kind::Hammer: return hammerDirty;
        case Kind::BoltGroup: return boltDirty;
        case Kind::Trigger: return triggerDirty;
        case Kind::Bullet: return bulletDirty;
        }
        return false;
    }

    [[nodiscard]] float CurrentDuration() const
    {
        if (kind == Kind::Hammer && hammerPackage)
        {
            return hammerPackage->durationSeconds;
        }
        if (kind == Kind::BoltGroup && boltPackage)
        {
            return boltPackage->boltTrackDurationSeconds + boltPackage->pinTrackDurationSeconds;
        }
        if (kind == Kind::Trigger && triggerPackage)
        {
            return triggerPackage->durationSeconds;
        }
        if (kind == Kind::Bullet && bulletPackage)
        {
            return bulletPackage->durationSeconds;
        }
        return 0.0f;
    }

    [[nodiscard]] std::string CurrentHashText() const
    {
        if (kind == Kind::Hammer && hammerPackage)
        {
            return HexHash(hammerPackage->designHash);
        }
        if (kind == Kind::BoltGroup && boltPackage)
        {
            return HexHash(boltPackage->designHash);
        }
        if (kind == Kind::Trigger && triggerPackage)
        {
            return HexHash(triggerPackage->designHash);
        }
        if (kind == Kind::Bullet && bulletPackage)
        {
            return HexHash(bulletPackage->designHash);
        }
        return {};
    }

    void SetDefaultName()
    {
        const char* name = "hammer-design";
        if (kind == Kind::BoltGroup) { name = "bolt-group-design"; }
        else if (kind == Kind::Trigger) { name = "trigger-design"; }
        else if (kind == Kind::Bullet) { name = "bullet-design"; }
        std::snprintf(packageName.data(), packageName.size(), "%s", name);
    }

    void SwitchKind(const Kind next)
    {
        if (kind == next)
        {
            return;
        }
        kind = next;
        playTimeSeconds = 0.0f;
        playing = HasPackage();
        lastBakeMessage.clear();
        lastBakeOk = false;
        exportMessage.clear();
        exportOk = false;
        SetDefaultName();
    }

    void BakeCurrent()
    {
        lastBakeMessage.clear();
        exportMessage.clear();
        exportOk = false;
        playing = true;
        playTimeSeconds = 0.0f;

        std::string error;
        if (kind == Kind::Hammer)
        {
            auto baked = BakeHammerBehavior(hammerDesign, &error);
            if (!baked)
            {
                lastBakeOk = false;
                lastBakeMessage = "烘焙失败：" + error;
                return;
            }
            hammerPackage = std::move(*baked);
            hammerDirty = false;
            lastBakeOk = true;
            lastBakeMessage = "烘焙成功 · " + HexHash(hammerPackage->designHash) + " · "
                + std::to_string(hammerPackage->frames.size()) + " 帧";
        }
        else if (kind == Kind::BoltGroup)
        {
            auto baked = BakeBoltGroupBehavior(boltDesign, &error);
            if (!baked)
            {
                lastBakeOk = false;
                lastBakeMessage = "烘焙失败：" + error;
                return;
            }
            boltPackage = std::move(*baked);
            boltDirty = false;
            lastBakeOk = true;
            lastBakeMessage = "烘焙成功 · " + HexHash(boltPackage->designHash) + " · "
                + std::to_string(boltPackage->boltFrames.size() + boltPackage->pinFrames.size())
                + " 帧";
        }
        else if (kind == Kind::Trigger)
        {
            auto baked = BakeTriggerBehavior(triggerDesign, &error);
            if (!baked)
            {
                lastBakeOk = false;
                lastBakeMessage = "烘焙失败：" + error;
                return;
            }
            triggerPackage = std::move(*baked);
            triggerDirty = false;
            lastBakeOk = true;
            lastBakeMessage = "烘焙成功 · " + HexHash(triggerPackage->designHash) + " · "
                + std::to_string(triggerPackage->frames.size()) + " 帧";
        }
        else
        {
            auto baked = BakeBulletBehavior(bulletDesign, &error);
            if (!baked)
            {
                lastBakeOk = false;
                lastBakeMessage = "烘焙失败：" + error;
                return;
            }
            bulletPackage = std::move(*baked);
            bulletDirty = false;
            lastBakeOk = true;
            lastBakeMessage = "烘焙成功 · " + HexHash(bulletPackage->designHash) + " · "
                + std::to_string(bulletPackage->frames.size()) + " 帧";
        }
    }

    void RestoreCurrentDefaults()
    {
        if (kind == Kind::Hammer)
        {
            hammerDesign = HammerDesign{};
            hammerDirty = true;
        }
        else if (kind == Kind::BoltGroup)
        {
            boltDesign = BoltGroupDesign{};
            boltDirty = true;
        }
        else if (kind == Kind::Trigger)
        {
            triggerDesign = TriggerDesign{};
            triggerDirty = true;
        }
        else
        {
            bulletDesign = BulletDesign{};
            bulletDirty = true;
        }
        lastBakeMessage.clear();
        lastBakeOk = false;
        exportMessage.clear();
        exportOk = false;
    }

    bool DrawHammerParams()
    {
        HammerDesign& design = hammerDesign;
        bool changed = false;
        ImGui::PushItemWidth(128.0f);
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "几何与角度");
        changed |= ImGui::DragFloat("枢轴 X", &design.pivotX, 0.005f, -3.0f, 0.0f, "%.3f");
        changed |= ImGui::DragFloat("枢轴 Y", &design.pivotY, 0.005f, 0.0f, 2.0f, "%.3f");
        changed |= ImGui::DragFloat("杆长", &design.length, 0.005f, 0.10f, 1.20f, "%.3f");
        changed |= ImGui::DragFloat("半高", &design.halfHeight, 0.002f, 0.01f, 0.15f, "%.3f");
        changed |= ImGui::DragFloat("半厚", &design.halfDepth, 0.002f, 0.01f, 0.15f, "%.3f");
        changed |= ImGui::DragFloat("质量 kg", &design.mass, 0.01f, 0.05f, 3.0f, "%.2f");
        changed |= ImGui::DragFloat("静止角 rad", &design.restAngle, 0.005f, -1.20f, 0.60f, "%.3f");
        changed |= ImGui::DragFloat("待击角 rad", &design.cockedAngle, 0.005f, 0.50f, 2.65f, "%.3f");
        ImGui::Spacing();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "弹簧与轨迹");
        changed |= ImGui::DragFloat("弹簧刚度", &design.springStiffness, 0.05f, 0.5f, 20.0f, "%.2f");
        changed |= ImGui::DragFloat("弹簧阻尼", &design.springDamping, 0.01f, 0.0f, 3.0f, "%.2f");
        changed |= ImGui::DragFloat("待击速度", &design.cockingSpeed, 0.1f, 1.0f, 20.0f, "%.1f");
        changed |= ImGui::DragFloat("待击保持 s", &design.holdSeconds, 0.005f, 0.0f, 0.5f, "%.3f");
        changed |= ImGui::DragFloat("撞后观察 s", &design.settleSeconds, 0.01f, 0.0f, 1.0f, "%.3f");
        changed |= ImGui::DragInt("采样率 Hz", &design.sampleRate, 10, 60, 960, "%d");
        ImGui::PopItemWidth();
        return changed;
    }

    bool DrawBoltParams()
    {
        BoltGroupDesign& design = boltDesign;
        bool changed = false;
        ImGui::PushItemWidth(128.0f);
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "枪机几何与行程");
        changed |= ImGui::DragFloat("闭锁 X", &design.closedX, 0.005f, -0.60f, 0.20f, "%.3f");
        changed |= ImGui::DragFloat("开锁 X", &design.openX, 0.005f, -1.40f, -0.20f, "%.3f");
        changed |= ImGui::DragFloat("枪机半长 X", &design.boltHalfX, 0.005f, 0.08f, 0.45f, "%.3f");
        changed |= ImGui::DragFloat("枪机半高 Y", &design.boltHalfY, 0.005f, 0.08f, 0.45f, "%.3f");
        changed |= ImGui::DragFloat("枪机半厚 Z", &design.boltHalfZ, 0.005f, 0.08f, 0.45f, "%.3f");
        changed |= ImGui::DragFloat("枪机质量 kg", &design.boltMass, 0.02f, 0.10f, 3.0f, "%.2f");
        changed |= ImGui::DragFloat("循环速度", &design.boltCycleSpeed, 0.1f, 0.8f, 12.0f, "%.2f");
        ImGui::Spacing();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "拉机柄代理");
        changed |= ImGui::DragFloat("拉机柄高 Y", &design.handleLocalY, 0.005f, 0.20f, 0.80f, "%.3f");
        changed |= ImGui::DragFloat("拉机柄半长", &design.handleHalfX, 0.002f, 0.03f, 0.25f, "%.3f");
        changed |= ImGui::DragFloat("拉机柄半高", &design.handleHalfY, 0.002f, 0.02f, 0.25f, "%.3f");
        changed |= ImGui::DragFloat("拉机柄半厚", &design.handleHalfZ, 0.002f, 0.03f, 0.25f, "%.3f");
        ImGui::Spacing();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "撞针几何与行程");
        changed |= ImGui::DragFloat("撞针静止 X", &design.pinRestLocalX, 0.005f, 0.0f, 0.50f, "%.3f");
        changed |= ImGui::DragFloat("撞针半长", &design.pinHalfX, 0.005f, 0.04f, 0.30f, "%.3f");
        changed |= ImGui::DragFloat("撞针半高", &design.pinHalfY, 0.002f, 0.01f, 0.10f, "%.3f");
        changed |= ImGui::DragFloat("撞针半厚", &design.pinHalfZ, 0.002f, 0.01f, 0.10f, "%.3f");
        changed |= ImGui::DragFloat("撞针质量 kg", &design.pinMass, 0.002f, 0.01f, 0.30f, "%.3f");
        changed |= ImGui::DragFloat("撞针行程", &design.pinTravel, 0.002f, 0.02f, 0.20f, "%.3f");
        ImGui::Spacing();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "撞针动力学与求解");
        changed |= ImGui::DragFloat("击锤冲量 N·s", &design.hammerImpulse, 0.005f, 0.05f, 1.0f, "%.3f");
        changed |= ImGui::DragFloat("回位刚度", &design.pinSpringStiffness, 0.5f, 5.0f, 120.0f, "%.1f");
        changed |= ImGui::DragFloat("回位阻尼", &design.pinSpringDamping, 0.05f, 0.1f, 8.0f, "%.2f");
        changed |= ImGui::DragInt("采样率 Hz", &design.sampleRate, 10, 60, 960, "%d");
        ImGui::PopItemWidth();
        return changed;
    }

    bool DrawTriggerParams()
    {
        TriggerDesign& design = triggerDesign;
        bool changed = false;
        ImGui::PushItemWidth(128.0f);
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "扳机几何与角度");
        changed |= ImGui::DragFloat("枢轴 X", &design.pivotX, 0.005f, -1.50f, 0.0f, "%.3f");
        changed |= ImGui::DragFloat("枢轴 Y", &design.pivotY, 0.005f, 0.20f, 1.20f, "%.3f");
        changed |= ImGui::DragFloat("杆长", &design.length, 0.005f, 0.10f, 1.00f, "%.3f");
        changed |= ImGui::DragFloat("杆半高", &design.halfHeight, 0.002f, 0.01f, 0.12f, "%.3f");
        changed |= ImGui::DragFloat("杆半厚", &design.halfDepth, 0.002f, 0.01f, 0.15f, "%.3f");
        changed |= ImGui::DragFloat("质量 kg", &design.mass, 0.005f, 0.02f, 1.5f, "%.3f");
        changed |= ImGui::DragFloat("静止角 rad", &design.restAngle, 0.005f, -2.0f, -0.20f, "%.3f");
        changed |= ImGui::DragFloat("扣下角 rad", &design.pulledAngle, 0.005f, -2.2f, -0.30f, "%.3f");
        ImGui::Spacing();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "扣压 / 释放点 / 回位");
        changed |= ImGui::DragFloat("扣压速度", &design.pullSpeed, 0.1f, 0.5f, 30.0f, "%.1f");
        changed |= ImGui::DragFloat("回位速度", &design.returnSpeed, 0.1f, 0.5f, 30.0f, "%.1f");
        changed |= ImGui::DragFloat("释放点进度", &design.breakProgress, 0.005f, 0.05f, 0.95f, "%.2f");
        changed |= ImGui::DragInt("采样率 Hz", &design.sampleRate, 10, 60, 960, "%d");
        ImGui::PopItemWidth();
        return changed;
    }

    bool DrawBulletParams()
    {
        BulletDesign& design = bulletDesign;
        bool changed = false;
        ImGui::PushItemWidth(128.0f);
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "膛内起点 / 枪口 / 下游终点");
        changed |= ImGui::DragFloat("起点 X", &design.startX, 0.005f, -0.20f, 1.20f, "%.3f");
        changed |= ImGui::DragFloat("枪口 X", &design.muzzleX, 0.02f, 0.80f, 5.0f, "%.2f");
        changed |= ImGui::DragFloat("终点 X", &design.endX, 0.05f, 2.0f, 12.0f, "%.2f");
        ImGui::Spacing();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "弹头几何与质量");
        changed |= ImGui::DragFloat("半长 X", &design.halfX, 0.002f, 0.02f, 0.30f, "%.3f");
        changed |= ImGui::DragFloat("半高 Y", &design.halfY, 0.002f, 0.01f, 0.20f, "%.3f");
        changed |= ImGui::DragFloat("半厚 Z", &design.halfZ, 0.002f, 0.01f, 0.20f, "%.3f");
        changed |= ImGui::DragFloat("质量 kg", &design.mass, 0.002f, 0.005f, 0.30f, "%.3f");
        ImGui::Spacing();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "推进力 / 时间 / 阻力");
        changed |= ImGui::DragFloat("推进力 N", &design.propulsionForce, 0.2f, 1.0f, 100.0f, "%.1f");
        changed |= ImGui::DragFloat("推进时间 s", &design.propulsionDuration, 0.001f, 0.005f, 0.20f, "%.3f");
        changed |= ImGui::DragFloat("阻力系数", &design.dragCoefficient, 0.002f, 0.0f, 1.0f, "%.3f");
        changed |= ImGui::DragInt("采样率 Hz", &design.sampleRate, 10, 60, 960, "%d");
        ImGui::PopItemWidth();
        return changed;
    }

    void DrawPreview(const ImVec2 canvasPosition, const ImVec2 canvasSize)
    {
        ImDrawList* drawList = ImGui::GetWindowDrawList();
        if (canvasSize.x < 40.0f || canvasSize.y < 40.0f)
        {
            return;
        }
        if (kind == Kind::Hammer)
        {
            if (!hammerPackage)
            {
                DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, "击锤预览", nullptr);
                DrawCenteredMessage(
                    drawList, canvasPosition, canvasSize,
                    "尚未烘焙：调整左侧参数，然后点击「烘焙行为包」");
                return;
            }

            const HammerBehaviorPackage& package = *hammerPackage;
            const auto pose = EvaluateHammerPlayback(package, playTimeSeconds);
            if (!pose)
            {
                DrawCenteredMessage(drawList, canvasPosition, canvasSize, "行为包回放失败");
                return;
            }

            std::size_t nearestFrame = 0;
            float nearestDelta = 1.0e9f;
            for (std::size_t i = 0; i < package.frames.size(); ++i)
            {
                const float delta = std::abs(package.frames[i].timeSeconds - playTimeSeconds);
                if (delta < nearestDelta)
                {
                    nearestDelta = delta;
                    nearestFrame = i;
                }
            }
            const HammerFrame& frame = package.frames[nearestFrame];
            char title[256]{};
            std::snprintf(
                title,
                sizeof(title),
                "击锤预览  t=%.3f / %.3f s  ·  %s  ·  frame %zu/%zu",
                playTimeSeconds,
                package.durationSeconds,
                ToString(frame.phase),
                nearestFrame + 1,
                package.frames.size());
            DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, title,
                               "蓝：锤身代理   金/红：锤头代理   橙：外部撞针");

            const Bounds2D bounds = ComputeHammerPreviewBounds(package);
            const CanvasMap map = FitCanvas(
                bounds,
                {canvasPosition.x + 10.0f, canvasPosition.y + 34.0f},
                {canvasSize.x - 20.0f, canvasSize.y - 54.0f},
                18.0f);

            const CollisionBox& shank = pose->collisionBoxes[
                static_cast<std::size_t>(HammerProxyIndex::Shank)];
            const CollisionBox& head = pose->collisionBoxes[
                static_cast<std::size_t>(HammerProxyIndex::Head)];
            const CollisionBox pinProbe = MakeHammerFiringPinProbe(package.design);
            const bool pinContact = CollisionBoxesOverlap(head, pinProbe);

            drawList->AddLine(
                map.ToScreen(package.design.pivotX, package.design.pivotY),
                map.ToScreen(head.centerX, head.centerY),
                IM_COL32(196, 149, 88, 200),
                3.0f);
            DrawBox2D(drawList, map, shank, kColorBlueFill, kColorBlue, 2.0f);
            DrawBox2D(
                drawList, map, head,
                pinContact ? kColorRedFill : kColorGoldFill,
                pinContact ? kColorRed : kColorGold,
                2.5f);
            DrawBox2D(
                drawList, map, pinProbe,
                pinContact ? kColorRedFill : kColorOrangeFill,
                pinContact ? kColorRed : kColorOrange,
                2.0f);

            const ImVec2 pivot = map.ToScreen(package.design.pivotX, package.design.pivotY);
            drawList->AddCircleFilled(pivot, 5.0f, IM_COL32(220, 225, 235, 255));
            drawList->AddCircle(pivot, 7.0f, IM_COL32(90, 105, 125, 255));
            const ImVec2 tip = map.ToScreen(
                package.design.pivotX + package.design.length * std::cos(pose->angle),
                package.design.pivotY + package.design.length * std::sin(pose->angle));
            drawList->AddCircleFilled(tip, 4.0f, kColorGold);
            return;
        }

        if (kind == Kind::BoltGroup)
        {
        if (!boltPackage)
        {
            DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, "枪机与撞针预览", nullptr);
            DrawCenteredMessage(
                drawList, canvasPosition, canvasSize,
                "尚未烘焙：调整左侧参数，然后点击「烘焙行为包」");
            return;
        }

        const BoltGroupBehaviorPackage& package = *boltPackage;
        const auto sample = EvaluateBoltGroupTimeline(package, playTimeSeconds);
        if (!sample)
        {
            DrawCenteredMessage(drawList, canvasPosition, canvasSize, "行为包回放失败");
            return;
        }

        const float boltDuration = package.boltTrackDurationSeconds;
        const float totalDuration = boltDuration + package.pinTrackDurationSeconds;
        std::string phaseText;
        std::size_t nearestFrame = 0;
        float nearestDelta = 1.0e9f;
        std::size_t frameCount = 0;
        if (!sample->onPinTrack)
        {
            for (std::size_t i = 0; i < package.boltFrames.size(); ++i)
            {
                const float delta = std::abs(
                    package.boltFrames[i].timeSeconds - sample->trackTimeSeconds);
                if (delta < nearestDelta)
                {
                    nearestDelta = delta;
                    nearestFrame = i;
                }
            }
            phaseText = ToString(package.boltFrames[nearestFrame].phase);
            frameCount = package.boltFrames.size();
        }
        else
        {
            for (std::size_t i = 0; i < package.pinFrames.size(); ++i)
            {
                const float delta = std::abs(
                    package.pinFrames[i].timeSeconds - sample->trackTimeSeconds);
                if (delta < nearestDelta)
                {
                    nearestDelta = delta;
                    nearestFrame = i;
                }
            }
            phaseText = ToString(package.pinFrames[nearestFrame].phase);
            frameCount = package.pinFrames.size();
        }

        char title[256]{};
        std::snprintf(
            title,
            sizeof(title),
            "枪机 / 撞针预览  t=%.3f / %.3f s  ·  %s  ·  frame %zu/%zu",
            playTimeSeconds,
            totalDuration,
            phaseText.c_str(),
            nearestFrame + 1,
            frameCount);
        DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, title,
                           "蓝：枪机机身   浅蓝：拉机柄   金/红：撞针");

        const Bounds2D bounds = ComputeBoltPreviewBounds(package);
        const CanvasMap map = FitCanvas(
            bounds,
            {canvasPosition.x + 10.0f, canvasPosition.y + 34.0f},
            {canvasSize.x - 20.0f, canvasSize.y - 54.0f},
                18.0f);

        const float railY = 1.0f;
        drawList->AddLine(
            map.ToScreen(package.design.openX - 0.05f, railY),
            map.ToScreen(package.design.closedX + 0.52f, railY),
            IM_COL32(96, 116, 140, 255),
            3.0f);
        for (const float tickX : {package.design.openX, package.design.closedX})
        {
            drawList->AddLine(
                map.ToScreen(tickX, railY - 0.04f),
                map.ToScreen(tickX, railY + 0.04f),
                IM_COL32(160, 180, 202, 255),
                1.6f);
        }
        const float barrelStart = package.design.closedX + package.design.boltHalfX;
        drawList->AddLine(
            map.ToScreen(barrelStart, railY),
            map.ToScreen(barrelStart + 0.48f, railY),
            IM_COL32(76, 86, 100, 255),
            8.0f);

        const BoltGroupPose& pose = sample->pose;
        DrawBox2D(
            drawList, map,
            pose.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::Body)],
            kColorBlueFill, kColorBlue, 2.0f);
        DrawBox2D(
            drawList, map,
            pose.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::Handle)],
            kColorLightBlueFill, kColorLightBlue, 2.0f);
        const bool pinInFlight = pose.pinOffset > 0.004f;
        DrawBox2D(
            drawList, map,
            pose.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::PinAtRest)],
            pinInFlight ? kColorRedFill : kColorGoldFill,
            pinInFlight ? kColorRed : kColorGold,
            2.5f);
        return;
        }

    if (kind == Kind::Trigger)
    {
        if (!triggerPackage)
        {
            DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, "扳机预览", nullptr);
            DrawCenteredMessage(
                drawList, canvasPosition, canvasSize,
                "尚未烘焙：调整左侧参数，然后点击「烘焙行为包」");
            return;
        }
        const TriggerBehaviorPackage& package = *triggerPackage;
        const float duration = std::max(0.001f, package.durationSeconds);
        const float wanted = std::clamp(playTimeSeconds, 0.0f, duration);
        std::size_t nearestFrame = 0;
        float nearestDelta = 1.0e9f;
        for (std::size_t i = 0; i < package.frames.size(); ++i)
        {
            const float delta = std::abs(package.frames[i].timeSeconds - wanted);
            if (delta < nearestDelta)
            {
                nearestDelta = delta;
                nearestFrame = i;
            }
        }
        float angle = package.frames[nearestFrame].angle;
        float omega = package.frames[nearestFrame].angularVelocity;
        for (std::size_t i = 1; i < package.frames.size(); ++i)
        {
            if (wanted <= package.frames[i].timeSeconds)
            {
                const TriggerFrame& previous = package.frames[i - 1];
                const TriggerFrame& next = package.frames[i];
                const float span = next.timeSeconds - previous.timeSeconds;
                const float alpha = span > 0.0f
                    ? std::clamp((wanted - previous.timeSeconds) / span, 0.0f, 1.0f)
                    : 0.0f;
                angle = previous.angle + (next.angle - previous.angle) * alpha;
                omega = previous.angularVelocity
                    + (next.angularVelocity - previous.angularVelocity) * alpha;
                break;
            }
        }

        char title[256]{};
        std::snprintf(
            title,
            sizeof(title),
            "扳机预览  t=%.3f / %.3f s  ·  %s  ·  frame %zu/%zu",
            playTimeSeconds,
            package.durationSeconds,
            ToString(package.frames[nearestFrame].phase),
            nearestFrame + 1,
            package.frames.size());
        DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, title,
                           "蓝：扳机杆   金：扳机片   圆点：枢轴");

        const Bounds2D bounds = ComputeTriggerPreviewBounds(package);
        const CanvasMap map = FitCanvas(
            bounds,
            {canvasPosition.x + 10.0f, canvasPosition.y + 34.0f},
            {canvasSize.x - 20.0f, canvasSize.y - 54.0f},
                22.0f);
        const std::array<CollisionBox, kTriggerCollisionBoxCount> boxes =
            ComputeTriggerCollisionBoxes(package.design, angle);
        const float progress = std::clamp(
            (package.design.restAngle - angle)
                / (package.design.restAngle - package.design.pulledAngle),
            0.0f,
            1.0f);
        const bool pulled = progress >= package.design.breakProgress;
        drawList->AddLine(
            map.ToScreen(package.design.pivotX, package.design.pivotY),
            map.ToScreen(
                package.design.pivotX + std::cos(angle) * package.design.length,
                package.design.pivotY + std::sin(angle) * package.design.length),
            IM_COL32(196, 149, 88, 190),
            2.5f);
        DrawBox2D(
            drawList, map,
            boxes[static_cast<std::size_t>(TriggerProxyIndex::Lever)],
            kColorBlueFill, kColorBlue, 2.0f);
        DrawBox2D(
            drawList, map,
            boxes[static_cast<std::size_t>(TriggerProxyIndex::Shoe)],
            pulled ? kColorGoldFill : kColorGoldFill,
            pulled ? kColorGold : kColorOrange,
            2.5f);
        drawList->AddCircleFilled(
            map.ToScreen(package.design.pivotX, package.design.pivotY),
            5.0f, IM_COL32(220, 225, 235, 255));
        drawList->AddCircle(
            map.ToScreen(package.design.pivotX, package.design.pivotY),
            7.0f, IM_COL32(90, 105, 125, 255));
        (void)omega;
        return;
    }

    if (!bulletPackage)
    {
        DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, "子弹预览", nullptr);
        DrawCenteredMessage(
            drawList, canvasPosition, canvasSize,
            "尚未烘焙：调整左侧参数，然后点击「烘焙行为包」");
        return;
    }
    {
        const BulletBehaviorPackage& package = *bulletPackage;
        const float duration = std::max(0.001f, package.durationSeconds);
        const float wanted = std::clamp(playTimeSeconds, 0.0f, duration);
        std::size_t nearestFrame = 0;
        float nearestDelta = 1.0e9f;
        for (std::size_t i = 0; i < package.frames.size(); ++i)
        {
            const float delta = std::abs(package.frames[i].timeSeconds - wanted);
            if (delta < nearestDelta)
            {
                nearestDelta = delta;
                nearestFrame = i;
            }
        }
        float bulletX = package.frames[nearestFrame].bulletX;
        float velocity = package.frames[nearestFrame].bulletVelocityX;
        for (std::size_t i = 1; i < package.frames.size(); ++i)
        {
            if (wanted <= package.frames[i].timeSeconds)
            {
                const BulletFrame& previous = package.frames[i - 1];
                const BulletFrame& next = package.frames[i];
                const float span = next.timeSeconds - previous.timeSeconds;
                const float alpha = span > 0.0f
                    ? std::clamp((wanted - previous.timeSeconds) / span, 0.0f, 1.0f)
                    : 0.0f;
                bulletX = previous.bulletX + (next.bulletX - previous.bulletX) * alpha;
                velocity = previous.bulletVelocityX
                    + (next.bulletVelocityX - previous.bulletVelocityX) * alpha;
                break;
            }
        }

        char title[256]{};
        std::snprintf(
            title,
            sizeof(title),
            "子弹预览  t=%.3f / %.3f s  ·  %s  ·  frame %zu/%zu",
            playTimeSeconds,
            package.durationSeconds,
            ToString(package.frames[nearestFrame].phase),
            nearestFrame + 1,
            package.frames.size());
        DrawCanvasBackdrop(drawList, canvasPosition, canvasSize, title,
                           "金：推进 / 惯性    蓝：出膛下游    竖线：起点 / 枪口 / 终点");

        const Bounds2D bounds = ComputeBulletPreviewBounds(package);
        const CanvasMap map = FitCanvas(
            bounds,
            {canvasPosition.x + 12.0f, canvasPosition.y + 48.0f},
            {canvasSize.x - 24.0f, canvasSize.y - 86.0f},
                20.0f);
        const float railY = 1.0f;
        drawList->AddLine(
            map.ToScreen(package.design.startX, railY),
            map.ToScreen(package.design.endX, railY),
            IM_COL32(80, 98, 120, 255),
            2.0f);
        const std::array<float, 3> markers = {
            package.design.startX, package.design.muzzleX, package.design.endX};
        const char* markerLabels[3] = {"起点", "枪口", "终点"};
        for (int i = 0; i < 3; ++i)
        {
            const ImVec2 marker = map.ToScreen(markers[static_cast<std::size_t>(i)], railY);
            drawList->AddLine({marker.x, marker.y - 16.0f}, {marker.x, marker.y + 16.0f},
                              IM_COL32(150, 170, 195, 220), 1.6f);
            drawList->AddText(
                {marker.x - 12.0f, marker.y + 22.0f}, kColorMuted,
                markerLabels[i]);
        }

        const CollisionBox box = ComputeBulletCollisionBox(package.design, bulletX);
        const ImU32 phaseColor = package.frames[nearestFrame].phase == BulletPhase::Downrange
            ? kColorBlue
            : (package.frames[nearestFrame].phase == BulletPhase::Accelerating
                   ? kColorGold
                   : kColorOrange);
        const ImU32 phaseFill = package.frames[nearestFrame].phase == BulletPhase::Downrange
            ? kColorBlueFill
            : (package.frames[nearestFrame].phase == BulletPhase::Accelerating
                   ? kColorGoldFill
                   : kColorOrangeFill);
        DrawBox2D(drawList, map, box, phaseFill, phaseColor, 2.5f);
        const ImVec2 bulletPoint = map.ToScreen(bulletX, railY);
        drawList->AddCircleFilled(bulletPoint, 5.0f, IM_COL32(255, 235, 180, 255));
        char readout[128]{};
        std::snprintf(readout, sizeof(readout), "x=%.3f   v=%.3f", bulletX, velocity);
        drawList->AddText(
            {canvasPosition.x + 14.0f, canvasPosition.y + canvasSize.y - 28.0f},
            kColorMuted, readout);
    }
    }

    void DrawEventsPanel()
    {
        if (!HasPackage())
        {
            ImGui::TextWrapped(
                "还没有行为包。先在左侧调整参数，再点击「烘焙行为包」。\n\n"
                "烘焙会运行独立的 Jolt 求解并生成相位、事件、逐帧碰撞箱和设计哈希。");
            return;
        }

        ImGui::TextColored({0.98f, 0.78f, 0.35f, 1.0f}, "当前烘焙结果");
        ImGui::Text("设计哈希  %s", CurrentHashText().c_str());
        if (kind == Kind::Hammer && hammerPackage)
        {
            ImGui::Text("帧数 %zu   总时长 %.4f s", hammerPackage->frames.size(),
                        hammerPackage->durationSeconds);
            ImGui::Text("静止位撞击速度 %.3f rad/s", hammerPackage->impactAngularVelocity);
        }
        else if (kind == Kind::BoltGroup && boltPackage)
        {
            ImGui::Text("枪机轨道 %zu 帧 / %.4f s   撞针轨道 %zu 帧 / %.4f s",
                        boltPackage->boltFrames.size(), boltPackage->boltTrackDurationSeconds,
                        boltPackage->pinFrames.size(), boltPackage->pinTrackDurationSeconds);
            ImGui::Text("底火撞击速度 %.3f units/s", boltPackage->primerImpactVelocity);
        }
        else if (kind == Kind::Trigger && triggerPackage)
        {
            ImGui::Text("帧数 %zu   总时长 %.4f s", triggerPackage->frames.size(),
                        triggerPackage->durationSeconds);
            ImGui::Text("扣压 %.4f s   回位 %.4f s", triggerPackage->pullDurationSeconds,
                        triggerPackage->returnDurationSeconds);
        }
        else if (kind == Kind::Bullet && bulletPackage)
        {
            ImGui::Text("帧数 %zu   总时长 %.4f s", bulletPackage->frames.size(),
                        bulletPackage->durationSeconds);
            ImGui::Text("出膛 %.4f s   速度 %.2f units/s",
                        bulletPackage->muzzleExitSeconds, bulletPackage->muzzleVelocityX);
        }
        if (IsDirty())
        {
            ImGui::TextColored({1.0f, 0.70f, 0.35f, 1.0f},
                               "参数已修改：当前显示的是上一次烘焙结果，请重新烘焙后再导出。");
        }
        ImGui::Separator();

        const ImGuiTableFlags tableFlags = ImGuiTableFlags_Borders
            | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp;
        if (ImGui::BeginTable("studio_events_table", 3, tableFlags))
        {
            ImGui::TableSetupColumn("事件", ImGuiTableColumnFlags_WidthStretch, 1.4f);
            ImGui::TableSetupColumn("时间 s", ImGuiTableColumnFlags_WidthStretch, 0.8f);
            ImGui::TableSetupColumn("速度", ImGuiTableColumnFlags_WidthStretch, 0.8f);
            ImGui::TableHeadersRow();

            if (kind == Kind::Hammer && hammerPackage)
            {
                for (const HammerEvent& event : hammerPackage->events)
                {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(ToString(event.type));
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.4f", event.timeSeconds);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%.3f", event.angularVelocity);
                }
            }
            else if (kind == Kind::BoltGroup && boltPackage)
            {
                for (const BoltGroupEvent& event : boltPackage->events)
                {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(ToString(event.type));
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.4f", event.timeSeconds);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%.3f", event.velocity);
                }
            }
            else if (kind == Kind::Trigger && triggerPackage)
            {
                for (const TriggerEvent& event : triggerPackage->events)
                {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(ToString(event.type));
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.4f", event.timeSeconds);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%.3f", event.angularVelocity);
                }
            }
            else if (kind == Kind::Bullet && bulletPackage)
            {
                for (const BulletEvent& event : bulletPackage->events)
                {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(ToString(event.type));
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.4f", event.timeSeconds);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%.3f", event.velocityX);
                }
            }
            ImGui::EndTable();
        }
    }

    void DrawExportPanel()
    {
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "导出为行为包 JSON");
        ImGui::TextWrapped(
            "起个名字并导出。文件会包含相位帧、碰撞箱、事件、设计哈希和有效性说明，"
            "可用于检查或作为后续部件包输入。");
        ImGui::Spacing();
        ImGui::TextDisabled("包名");
        ImGui::PushItemWidth(-1.0f);
        if (ImGui::InputText("##package_name", packageName.data(), packageName.size()))
        {
            exportMessage.clear();
            exportOk = false;
        }
        ImGui::PopItemWidth();

        const bool canExport = HasPackage() && !IsDirty();
        if (!canExport)
        {
            ImGui::BeginDisabled();
        }
        if (ImGui::Button("导出 JSON", {140.0f, 32.0f}))
        {
            ExportCurrent();
        }
        if (!canExport)
        {
            ImGui::EndDisabled();
        }
        if (!HasPackage())
        {
            ImGui::TextDisabled("先烘焙一个行为包");
        }
        else if (IsDirty())
        {
            ImGui::TextColored({1.0f, 0.70f, 0.35f, 1.0f}, "请重新烘焙当前参数后再导出");
        }

        if (!exportMessage.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored(
                exportOk ? ImVec4{0.55f, 0.9f, 0.62f, 1.0f}
                         : ImVec4{1.0f, 0.45f, 0.4f, 1.0f},
                "%s",
                exportMessage.c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::Spacing();
        ImGui::TextDisabled("导出目录");
        ImGui::TextWrapped("%s", exportRoot.string().c_str());
    }

    void ExportCurrent()
    {
        exportMessage.clear();
        exportOk = false;
        if (!HasPackage() || IsDirty())
        {
            exportMessage = "请先烘焙当前参数";
            return;
        }

        std::error_code directoryError;
        std::filesystem::create_directories(exportRoot, directoryError);
        if (directoryError)
        {
            exportMessage = "无法创建导出目录：" + directoryError.message();
            return;
        }

        std::string fallback = "hammer-";
        if (kind == Kind::BoltGroup) { fallback = "bolt-group-"; }
        else if (kind == Kind::Trigger) { fallback = "trigger-"; }
        else if (kind == Kind::Bullet) { fallback = "bullet-"; }
        fallback += CurrentHashText();
        const std::string stem = SanitizeFileName(packageName.data(), fallback);
        std::filesystem::path outputPath = exportRoot / (stem + ".json");
        for (int suffix = 2; std::filesystem::exists(outputPath); ++suffix)
        {
            outputPath = exportRoot / (stem + "-" + std::to_string(suffix) + ".json");
        }

        std::string error;
        bool saved = false;
        if (kind == Kind::Hammer)
        {
            saved = SaveHammerBehaviorJson(*hammerPackage, outputPath, &error);
        }
        else if (kind == Kind::BoltGroup)
        {
            saved = SaveBoltGroupBehaviorJson(*boltPackage, outputPath, &error);
        }
        else if (kind == Kind::Trigger)
        {
            saved = SaveTriggerBehaviorJson(*triggerPackage, outputPath, &error);
        }
        else
        {
            saved = SaveBulletBehaviorJson(*bulletPackage, outputPath, &error);
        }
        if (!saved)
        {
            exportOk = false;
            exportMessage = "导出失败：" + error;
            return;
        }

        exportOk = true;
        exportMessage = "已导出：" + outputPath.filename().string();
    }

    PackageStudioCommand Draw()
    {
        rlImGuiBegin();
        ImGuiIO& io = ImGui::GetIO();
        ImGui::SetNextWindowPos({0.0f, 0.0f}, ImGuiCond_Always);
        ImGui::SetNextWindowSize(io.DisplaySize, ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {18.0f, 12.0f});
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.0f);
        ImGui::PushStyleColor(ImGuiCol_WindowBg, {0.055f, 0.066f, 0.086f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_ChildBg, {0.078f, 0.092f, 0.118f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_FrameBg, {0.12f, 0.14f, 0.18f, 1.0f});
        ImGui::Begin(
            "##package_studio",
            nullptr,
            ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove
                | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings
                | ImGuiWindowFlags_NoBringToFrontOnFocus);

        PackageStudioCommand command = PackageStudioCommand::None;
        if (ImGui::IsKeyPressed(ImGuiKey_Escape))
        {
            command = PackageStudioCommand::BackToPrototype;
        }

        const ImVec2 windowPosition = ImGui::GetWindowPos();
        const ImVec2 windowSize = ImGui::GetWindowSize();
        ImGui::GetWindowDrawList()->AddRectFilled(
            windowPosition,
            {windowPosition.x + windowSize.x, windowPosition.y + windowSize.y},
            IM_COL32(14, 17, 22, 255));

        ImGui::TextColored({0.94f, 0.76f, 0.35f, 1.0f}, "GUNFORGE  ·  BEHAVIOR PACKAGE STUDIO");
        ImGui::SameLine();
        ImGui::TextDisabled("行为包工坊");
        const float backButtonWidth = 132.0f;
        const float applyButtonWidth = 176.0f;
        const float buttonsStartX = ImGui::GetWindowWidth()
            - ImGui::GetStyle().WindowPadding.x - backButtonWidth - applyButtonWidth - 8.0f;
        ImGui::SameLine(buttonsStartX);
        const bool canApply = HasPackage() && !IsDirty();
        if (!canApply)
        {
            ImGui::BeginDisabled();
        }
        ImGui::PushStyleColor(ImGuiCol_Button, {0.15f, 0.42f, 0.29f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, {0.20f, 0.56f, 0.38f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, {0.25f, 0.64f, 0.44f, 1.0f});
        if (ImGui::Button("应用并返回原型", {applyButtonWidth, 28.0f}))
        {
            if (kind == Kind::Hammer)
            {
                command = PackageStudioCommand::ApplyHammerPackage;
            }
            else if (kind == Kind::BoltGroup)
            {
                command = PackageStudioCommand::ApplyBoltGroupPackage;
            }
            else if (kind == Kind::Trigger)
            {
                command = PackageStudioCommand::ApplyTriggerPackage;
            }
            else
            {
                command = PackageStudioCommand::ApplyBulletPackage;
            }
        }
        ImGui::PopStyleColor(3);
        if (!canApply)
        {
            ImGui::EndDisabled();
        }
        ImGui::SameLine();
        if (ImGui::Button("返回原型 (Esc)", {backButtonWidth, 28.0f}))
        {
            command = PackageStudioCommand::BackToPrototype;
        }
        ImGui::Separator();

        if (HasPackage() && playing)
        {
            playTimeSeconds += io.DeltaTime * playSpeed;
            const float duration = CurrentDuration();
            if (duration > 0.0f && playTimeSeconds > duration)
            {
                playTimeSeconds = std::fmod(playTimeSeconds, duration);
            }
        }
        playSpeed = std::clamp(playSpeed, 0.1f, 2.0f);
        playTimeSeconds = std::clamp(playTimeSeconds, 0.0f, std::max(0.0f, CurrentDuration()));

        const ImVec2 bodySize = ImGui::GetContentRegionAvail();
        const float leftWidth = std::clamp(bodySize.x * 0.29f, 330.0f, 390.0f);

        // ------------------------------------------------------------- left
        ImGui::BeginChild("studio_left", {leftWidth, bodySize.y}, true);
        ImGui::TextColored({0.94f, 0.76f, 0.35f, 1.0f}, "模块类型");
        const float tabWidth = (ImGui::GetContentRegionAvail().x - 8.0f) * 0.5f;
        if (ImGui::Selectable("击锤", kind == Kind::Hammer, 0, {tabWidth, 30.0f}))
        {
            SwitchKind(Kind::Hammer);
        }
        ImGui::SameLine();
        if (ImGui::Selectable("枪机 + 撞针", kind == Kind::BoltGroup, 0, {tabWidth, 30.0f}))
        {
            SwitchKind(Kind::BoltGroup);
        }
        if (ImGui::Selectable("扳机", kind == Kind::Trigger, 0, {tabWidth, 30.0f}))
        {
            SwitchKind(Kind::Trigger);
        }
        ImGui::SameLine();
        if (ImGui::Selectable("子弹", kind == Kind::Bullet, 0, {tabWidth, 30.0f}))
        {
            SwitchKind(Kind::Bullet);
        }
        const char* moduleDescription = "击锤：铰链 + 待击伺服 + 弹簧回落";
        if (kind == Kind::BoltGroup)
        {
            moduleDescription = "枪机：X 滑块 + 配套撞针冲量 / 回位弹簧";
        }
        else if (kind == Kind::Trigger)
        {
            moduleDescription = "扳机：扣压释放点 + 底线 + 回位";
        }
        else if (kind == Kind::Bullet)
        {
            moduleDescription = "子弹：膛内推进 + 惯性滑行 + 出膛下游";
        }
        ImGui::TextDisabled("%s", moduleDescription);
        ImGui::Separator();

        ImGui::BeginChild("params_scroll", {0.0f, -96.0f}, false);
        bool changed = false;
        if (kind == Kind::Hammer)
        {
            changed = DrawHammerParams();
        }
        else if (kind == Kind::BoltGroup)
        {
            changed = DrawBoltParams();
        }
        else if (kind == Kind::Trigger)
        {
            changed = DrawTriggerParams();
        }
        else
        {
            changed = DrawBulletParams();
        }
        ImGui::EndChild();

        if (changed)
        {
            if (kind == Kind::Hammer)
            {
                hammerDirty = true;
            }
            else if (kind == Kind::BoltGroup)
            {
                boltDirty = true;
            }
            else if (kind == Kind::Trigger)
            {
                triggerDirty = true;
            }
            else
            {
                bulletDirty = true;
            }
            lastBakeMessage.clear();
            lastBakeOk = false;
            exportMessage.clear();
            exportOk = false;
        }

        if (!lastBakeMessage.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored(
                lastBakeOk ? ImVec4{0.55f, 0.9f, 0.62f, 1.0f}
                           : ImVec4{1.0f, 0.48f, 0.42f, 1.0f},
                "%s",
                lastBakeMessage.c_str());
            ImGui::PopTextWrapPos();
        }
        else if (IsDirty())
        {
            ImGui::TextColored({1.0f, 0.70f, 0.35f, 1.0f}, "参数已修改，需要重新烘焙");
        }
        else if (HasPackage())
        {
            ImGui::TextColored({0.55f, 0.86f, 0.64f, 1.0f}, "当前显示的是已烘焙版本");
        }
        else
        {
            ImGui::TextDisabled("尚未烘焙");
        }

        if (ImGui::Button("恢复默认", {92.0f, 30.0f}))
        {
            RestoreCurrentDefaults();
        }
        ImGui::SameLine();
        const float bakeWidth = std::max(90.0f, ImGui::GetContentRegionAvail().x);
        ImGui::PushStyleColor(ImGuiCol_Button, {0.72f, 0.52f, 0.16f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, {0.86f, 0.64f, 0.22f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, {0.90f, 0.70f, 0.28f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_Text, {0.06f, 0.06f, 0.06f, 1.0f});
        if (ImGui::Button("烘焙行为包", {bakeWidth, 30.0f}))
        {
            BakeCurrent();
        }
        ImGui::PopStyleColor(4);
        ImGui::EndChild();

        // ------------------------------------------------------------ right
        ImGui::SameLine();
        ImGui::BeginChild("studio_right", {0.0f, bodySize.y}, false);
        const float previewHeight = std::clamp(bodySize.y * 0.45f, 220.0f, 320.0f);
        ImGui::BeginChild(
            "preview_child",
            {0.0f, previewHeight},
            true,
            ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        {
            const ImVec2 canvasPosition = ImGui::GetCursorScreenPos();
            const ImVec2 canvasSize = ImGui::GetContentRegionAvail();
            DrawPreview(canvasPosition, canvasSize);
            ImGui::Dummy(canvasSize);
        }
        ImGui::EndChild();

        const bool hasPackage = HasPackage();
        if (!hasPackage)
        {
            ImGui::BeginDisabled();
        }
        if (ImGui::Button(playing ? "暂停" : "播放", {72.0f, 0.0f}))
        {
            playing = !playing;
        }
        ImGui::SameLine();
        if (ImGui::Button("回到开头", {88.0f, 0.0f}))
        {
            playTimeSeconds = 0.0f;
        }
        ImGui::SameLine();
        ImGui::PushItemWidth(140.0f);
        ImGui::DragFloat("预览速度", &playSpeed, 0.05f, 0.1f, 2.0f, "%.2fx");
        ImGui::PopItemWidth();
        if (!hasPackage)
        {
            ImGui::EndDisabled();
        }

        const float duration = hasPackage ? CurrentDuration() : 0.001f;
        if (!hasPackage)
        {
            ImGui::BeginDisabled();
        }
        ImGui::PushItemWidth(-150.0f);
        if (ImGui::SliderFloat("##timeline", &playTimeSeconds, 0.0f, duration, "%.3f s"))
        {
            playing = false;
        }
        ImGui::PopItemWidth();
        ImGui::SameLine();
        ImGui::Text("%.3f / %.3f s", playTimeSeconds, hasPackage ? CurrentDuration() : 0.0f);
        if (!hasPackage)
        {
            ImGui::EndDisabled();
        }

        const ImVec2 lowerArea = ImGui::GetContentRegionAvail();
        const float lowerHeight = std::max(140.0f, lowerArea.y);
        const float eventsWidth = std::max(320.0f, (lowerArea.x - 8.0f) * 0.56f);
        ImGui::BeginChild("events_panel", {eventsWidth, lowerHeight}, true);
        DrawEventsPanel();
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginChild("export_panel", {0.0f, lowerHeight}, true);
        DrawExportPanel();
        ImGui::EndChild();

        ImGui::EndChild();
        ImGui::End();
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(3);
        rlImGuiEnd();
        return command;
    }
};

bool PackageStudio::Initialize()
{
    if (impl_ != nullptr)
    {
        return true;
    }
    impl_ = std::make_unique<Impl>();
    impl_->initialized = true;

    std::error_code error;
    const std::filesystem::path current = std::filesystem::current_path(error);
    impl_->exportRoot = (error ? std::filesystem::path(".") : current) / "exports";
    impl_->SetDefaultName();
    return true;
}

void PackageStudio::Shutdown()
{
    impl_.reset();
}

void PackageStudio::Open()
{
    if (impl_ == nullptr || !impl_->initialized)
    {
        return;
    }
    impl_->exportMessage.clear();
    impl_->exportOk = false;
    if (!impl_->HasPackage() && !impl_->IsDirty())
    {
        impl_->BakeCurrent();
    }
    if (impl_->HasPackage())
    {
        impl_->playTimeSeconds = 0.0f;
        impl_->playing = true;
    }
}

PackageStudioCommand PackageStudio::Draw()
{
    if (impl_ == nullptr || !impl_->initialized)
    {
        return PackageStudioCommand::None;
    }
    return impl_->Draw();
}

const HammerBehaviorPackage* PackageStudio::GetHammerPackage() const
{
    if (impl_ == nullptr || !impl_->initialized || !impl_->hammerPackage)
    {
        return nullptr;
    }
    return &*impl_->hammerPackage;
}

const BoltGroupBehaviorPackage* PackageStudio::GetBoltGroupPackage() const
{
    if (impl_ == nullptr || !impl_->initialized || !impl_->boltPackage)
    {
        return nullptr;
    }
    return &*impl_->boltPackage;
}

const TriggerBehaviorPackage* PackageStudio::GetTriggerPackage() const
{
    if (impl_ == nullptr || !impl_->initialized || !impl_->triggerPackage)
    {
        return nullptr;
    }
    return &*impl_->triggerPackage;
}

const BulletBehaviorPackage* PackageStudio::GetBulletPackage() const
{
    if (impl_ == nullptr || !impl_->initialized || !impl_->bulletPackage)
    {
        return nullptr;
    }
    return &*impl_->bulletPackage;
}

void PackageStudio::ShowApplyFeedback(const std::string& message, const bool success)
{
    if (impl_ == nullptr || !impl_->initialized)
    {
        return;
    }
    impl_->exportMessage = message;
    impl_->exportOk = success;
}

#else

struct PackageStudio::Impl
{
};

bool PackageStudio::Initialize()
{
    impl_ = std::make_unique<Impl>();
    return true;
}

void PackageStudio::Shutdown()
{
    impl_.reset();
}

void PackageStudio::Open()
{
}

PackageStudioCommand PackageStudio::Draw()
{
    return PackageStudioCommand::None;
}

const HammerBehaviorPackage* PackageStudio::GetHammerPackage() const
{
    return nullptr;
}

const BoltGroupBehaviorPackage* PackageStudio::GetBoltGroupPackage() const
{
    return nullptr;
}

const TriggerBehaviorPackage* PackageStudio::GetTriggerPackage() const
{
    return nullptr;
}

const BulletBehaviorPackage* PackageStudio::GetBulletPackage() const
{
    return nullptr;
}

void PackageStudio::ShowApplyFeedback(const std::string& message, const bool success)
{
    (void)message;
    (void)success;
}

#endif

PackageStudio::PackageStudio() = default;
PackageStudio::~PackageStudio() = default;

} // namespace gunforge
