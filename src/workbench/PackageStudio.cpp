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
#include "modules/LinkageSystem.hpp"
#include "modules/PaintedPartAssembly.hpp"
#include "modules/TriggerModule.hpp"
#include "workbench/Blueprint3DWorkbench.hpp"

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
    if (package.usesBlueprintShape)
    {
        float maxRadius = 0.1f;
        for (const BlueprintShape& shape : package.blueprintShapes)
        {
            maxRadius = std::max(maxRadius, std::hypot(shape.startX - package.blueprintPivotX,
                shape.startY - package.blueprintPivotY));
            maxRadius = std::max(maxRadius, std::hypot(shape.endX - package.blueprintPivotX,
                shape.endY - package.blueprintPivotY));
        }
        for (const PaintCollisionBox& box : package.blueprintBoxes)
        {
            maxRadius = std::max(maxRadius, std::hypot(box.centerX - package.blueprintPivotX,
                box.centerY - package.blueprintPivotY) + std::hypot(box.halfWidth, box.halfHeight));
        }
        bounds.AddPoint(package.blueprintPivotX - maxRadius, package.blueprintPivotY - maxRadius);
        bounds.AddPoint(package.blueprintPivotX + maxRadius, package.blueprintPivotY + maxRadius);
    }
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
    if (package.usesBlueprintShape)
    {
        float maxRadius = 0.05f;
        auto extendRadius = [&](const float x, const float y) {
            maxRadius = std::max(maxRadius, std::hypot(x - package.blueprintPivotX, y - package.blueprintPivotY));
        };
        for (const BlueprintShape& shape : package.blueprintShapes)
        {
            extendRadius(shape.startX, shape.startY);
            extendRadius(shape.endX, shape.endY);
            const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
            if (shape.type == BlueprintShapeType::Circle)
            {
                extendRadius(shape.startX - radius, shape.startY - radius);
                extendRadius(shape.startX + radius, shape.startY + radius);
            }
            else if (shape.type == BlueprintShapeType::Arc)
            {
                const float start = std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                for (int i = 0; i <= 12; ++i)
                {
                    const float a = start + shape.sweepAngle * static_cast<float>(i) / 12.0f;
                    extendRadius(shape.startX + radius * std::cos(a), shape.startY + radius * std::sin(a));
                }
            }
        }
        for (const PaintCollisionBox& box : package.blueprintBoxes)
        {
            extendRadius(box.centerX - box.halfWidth, box.centerY - box.halfHeight);
            extendRadius(box.centerX + box.halfWidth, box.centerY + box.halfHeight);
        }
        bounds.AddPoint(package.blueprintPivotX - maxRadius, package.blueprintPivotY - maxRadius);
        bounds.AddPoint(package.blueprintPivotX + maxRadius, package.blueprintPivotY + maxRadius);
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
        Linkage,
        Blueprint3D,
    };

    bool initialized = false;
    Kind kind = Kind::Hammer;

    HammerDesign hammerDesign{};
    BoltGroupDesign boltDesign{};
    TriggerDesign triggerDesign = MakeBlueprintTriggerDesign();
    BulletDesign bulletDesign{};
    bool hammerDirty = false;
    bool boltDirty = false;
    bool triggerDirty = false;
    bool bulletDirty = false;
    std::optional<HammerBehaviorPackage> hammerPackage;
    std::optional<BoltGroupBehaviorPackage> boltPackage;
    std::optional<TriggerBehaviorPackage> triggerPackage;
    std::optional<BulletBehaviorPackage> bulletPackage;

    // The physical-linkage module is a live Jolt solve rather than a baked
    // timeline. Its authored graph lives in LinkageSystem's document model.
    LinkageSystem linkage;
    bool linkageReady = false;
    int selectedNodeId = 0;
    int selectedLinkId = 0;
    int dragNodeId = 0;
    int newLinkNodeA = 0;
    int newLinkNodeB = 0;
    bool linkageGravityEnabled = true;
    float linkageGravityScale = 1.0f;
    std::string linkageNotice;
    ImVec2 linkageCanvasPosition{};
    ImVec2 linkageCanvasSize{};
    float linkageWorldScale = 130.0f;

    enum class PaintTool
    {
        Move,
        Line,
        Rectangle,
        Circle,
        Arc,
        Erase,
        Endpoint,
        CollisionBox,
    };
    PaintedPartAssembly paint;
    bool paintReady = false;
    PaintTool paintTool = PaintTool::Move;
    int paintActivePart = 0;
    int paintSelectedBox = 0;
    int paintPendingPartA = 0;
    int paintPendingEndpointA = 0;
    int paintPendingPartB = 0;
    int paintPendingEndpointB = 0;
    float blueprintArcSweepDegrees = 180.0f;
    bool blueprintShapeDragging = false;
    PaintTool blueprintDragTool = PaintTool::Line;
    ImVec2 blueprintShapeStartScreen{};
    bool partDragging = false;
    int partDragPartId = 0;
    float partDragLastWorldX = 0.0f;
    float partDragLastWorldY = 0.0f;
    bool paintGravityEnabled = true;
    float paintGravityScale = 1.0f;
    bool paintBoxDragging = false;
    ImVec2 paintBoxStartScreen{};
    ImVec2 paintCanvasPosition{};
    ImVec2 paintCanvasSize{};
    float paintWorldScale = 150.0f;
    std::string paintNotice;
    float blueprintTriggerPullDegrees = 20.0f;
    float blueprintTriggerBreakProgress = 0.35f;
    float blueprintTriggerFingerForce = 16.0f;
    std::string blueprintTriggerNotice;
    PackageStudioCommand pendingBlueprintCommand = PackageStudioCommand::None;
    std::array<char, 128> blueprintFileName{};
    std::string blueprintFileNotice;
    float blueprintHammerStiffness = 4.0f;
    float blueprintHammerDamping = 0.45f;
    float blueprintHammerSweepDegrees = 140.0f;
    float blueprintHammerHoldSeconds = 0.08f;
    float blueprintHammerSettleSeconds = 0.50f;
    std::string blueprintHammerNotice;
    int blueprintViewA = 0; // 0 top (XY), 1 front (XZ), 2 left (YZ)
    int blueprintViewB = 1;
    bool blueprint3DPreview = true;
    Blueprint3DWorkbench blueprint3D;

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
        case Kind::Linkage: return false;
        case Kind::Blueprint3D: return false;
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
        case Kind::Linkage: return false;
        case Kind::Blueprint3D: return false;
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
        if (kind == Kind::Linkage)
        {
            return linkage.IsRunning() ? linkage.GetTimeSeconds() : 0.0f;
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
        else if (kind == Kind::Linkage) { name = "linkage-live"; }
        else if (kind == Kind::Blueprint3D) { name = "solid3d-blueprint"; }
        std::snprintf(packageName.data(), packageName.size(), "%s", name);
    }

    void SwitchKind(const Kind next)
    {
        if (kind == next)
        {
            return;
        }
        kind = next;
        if (linkageReady && next != Kind::Linkage)
        {
            linkage.SetRunning(false);
        }
        if (next == Kind::Blueprint3D)
        {
            blueprint3D.Initialize();
        }
        playTimeSeconds = 0.0f;
        playing = HasPackage();
        lastBakeMessage.clear();
        lastBakeOk = false;
        exportMessage.clear();
        exportOk = false;
        SetDefaultName();
    }

    bool EnsureLinkage()
    {
        if (linkageReady)
        {
            return true;
        }
        std::string error;
        linkageReady = linkage.Initialize(&error);
        if (!linkageReady)
        {
            linkageNotice = "连杆求解器初始化失败：" + error;
            return false;
        }
        SeedDefaultLinkage();
        return true;
    }

    void SeedDefaultLinkage()
    {
        if (!linkageReady)
        {
            return;
        }
        linkage.Clear();
        linkage.SetGravityScale(1.0f);
        linkageGravityEnabled = true;
        linkageGravityScale = 1.0f;
        const int groundA = linkage.AddNode(-0.55f, 0.0f, 1.0f, true);
        const int groundB = linkage.AddNode(0.55f, 0.0f, 1.0f, true);
        const int jointA = linkage.AddNode(-0.39f, 0.277128f, 0.6f, false);
        const int jointB = linkage.AddNode(0.528547f, 0.519557f, 0.8f, false);
        (void)linkage.AddLink(groundA, groundB, 1.10f);
        (void)linkage.AddLink(groundA, jointA, 0.32f);
        const int coupler = linkage.AddLink(jointA, jointB, 0.95f);
        (void)linkage.AddLink(groundB, jointB, 0.52f);
        selectedNodeId = jointA;
        selectedLinkId = coupler;
        newLinkNodeA = groundA;
        newLinkNodeB = jointB;
        dragNodeId = 0;
        linkageNotice = "默认四连杆已装入 Jolt：4 个共享关节点 + 4 根连杆，点“运行求解”或拖动关节。";
    }

    void RestoreLinkageDefaults()
    {
        if (EnsureLinkage())
        {
            SeedDefaultLinkage();
        }
    }

    bool EnsurePaint()
    {
        if (paintReady)
        {
            return true;
        }
        std::string error;
        paintReady = paint.Initialize(&error);
        if (!paintReady)
        {
            paintNotice = "手绘零件求解器初始化失败：" + error;
            return false;
        }
        SeedDefaultPaint();
        return true;
    }

    void SeedDefaultPaint()
    {
        if (!paintReady) return;
        paint.Clear();
        paintGravityEnabled = true;
        paintGravityScale = 1.0f;
        paint.SetGravityScale(1.0f);
        const int first = paint.AddPart("击锤片（示例）");
        (void)paint.AddBlueprintRectangle(first, -0.55f, 0.10f, -0.09f, 0.24f);
        (void)paint.AddCollisionBox(first, -0.32f, 0.17f, 0.23f, 0.07f);
        const int firstGround = paint.AddEndpoint(first, -0.48f, 0.17f);
        const int firstJoint = paint.AddEndpoint(first, -0.08f, 0.17f);
        (void)paint.ConnectHinge(first, firstGround, 0, 0);
        const int second = paint.AddPart("连杆片（示例）");
        (void)paint.AddBlueprintRectangle(second, -0.07f, 0.12f, 0.34f, 0.22f);
        (void)paint.AddCollisionBox(second, 0.135f, 0.17f, 0.205f, 0.05f);
        const int secondJoint = paint.AddEndpoint(second, -0.08f, 0.17f);
        const int secondTip = paint.AddEndpoint(second, 0.30f, 0.17f);
        (void)paint.ConnectHinge(first, firstJoint, second, secondJoint);
        const int anchor = paint.AddPart("机架锚座（固定）");
        (void)paint.AddBlueprintRectangle(anchor, 0.24f, 0.42f, 0.38f, 0.50f);
        (void)paint.AddCollisionBox(anchor, 0.31f, 0.46f, 0.07f, 0.04f);
        (void)paint.SetPartFixed(anchor, true);
        const int anchorPoint = paint.AddEndpoint(anchor, 0.31f, 0.42f);
        (void)paint.ConnectSpring(second, secondTip, anchor, anchorPoint, 0.22f, 220.0f, 6.0f);
        paintActivePart = first;
        paintSelectedBox = 0;
        paintPendingPartA = paintPendingPartB = 0;
        paintPendingEndpointA = paintPendingEndpointB = 0;
        paintTool = PaintTool::Move;
        paintNotice = "示例：蓝图矩形画出击锤片/连杆片/固定锚座；两个铰链连成双摆，端点间有可编辑刚度的弹簧。选直线/矩形/圆/圆弧继续画蓝图。";
    }

    void RestorePaintDefaults()
    {
        if (EnsurePaint())
        {
            SeedDefaultPaint();
        }
    }

    void BakeCurrent()
    {
        lastBakeMessage.clear();
        exportMessage.clear();
        exportOk = false;
        playing = true;
        playTimeSeconds = 0.0f;

        if (kind == Kind::Linkage)
        {
            lastBakeOk = true;
            lastBakeMessage = "物理连杆模块实时求解，无需烘焙";
            return;
        }
        if (kind == Kind::Blueprint3D)
        {
            lastBakeOk = true;
            lastBakeMessage = "三维蓝图实时重建三角网格，无需行为包烘焙";
            return;
        }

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
            auto baked = BakeBlueprintTriggerBehavior(triggerDesign, &error);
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
            triggerDesign = MakeBlueprintTriggerDesign();
            triggerDirty = true;
        }
        else if (kind == Kind::Bullet)
        {
            bulletDesign = BulletDesign{};
            bulletDirty = true;
        }
        else if (kind == Kind::Linkage)
        {
            RestoreLinkageDefaults();
            return;
        }
        else if (kind == Kind::Blueprint3D)
        {
            blueprint3D.ResetDefault();
            return;
        }
        lastBakeMessage.clear();
        lastBakeOk = false;
        exportMessage.clear();
        exportOk = false;
    }

    void ConsumeBlueprint3DBakeEvents()
    {
        Blueprint3DBakeEvents events = blueprint3D.TakeBakeEvents();
        if (events.triggerPackage)
        {
            triggerPackage = std::move(events.triggerPackage);
            triggerDirty = false;
            if (events.applyTriggerToPrototype)
            {
                pendingBlueprintCommand = PackageStudioCommand::ApplyTriggerPackage;
            }
        }
        if (events.hammerPackage)
        {
            hammerPackage = std::move(events.hammerPackage);
            hammerDirty = false;
            if (events.applyHammerToPrototype)
            {
                pendingBlueprintCommand = PackageStudioCommand::ApplyHammerPackage;
            }
        }
        if (!events.message.empty())
        {
            lastBakeMessage = events.message;
            lastBakeOk = events.success;
        }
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

    [[nodiscard]] std::string LinkageNodeLabel(const LinkageNode& node) const
    {
        char text[80];
        std::snprintf(text, sizeof(text), "关节 #%d%s · %.1f kg",
            node.id, node.fixed ? " · 固定" : " · 自由", static_cast<double>(node.mass));
        return text;
    }

    bool LinkageNodeCombo(const char* label, int& selectedId, const std::vector<LinkageNode>& nodes)
    {
        bool changed = false;
        std::string preview = selectedId == 0 ? "（选择关节）" : "关节 #" + std::to_string(selectedId);
        for (const LinkageNode& node : nodes)
        {
            if (node.id == selectedId)
            {
                preview = LinkageNodeLabel(node);
                break;
            }
        }
        ImGui::SetNextItemWidth(158.0f);
        if (ImGui::BeginCombo(label, preview.c_str()))
        {
            for (const LinkageNode& node : nodes)
            {
                ImGui::PushID(node.id);
                const std::string item = LinkageNodeLabel(node);
                if (ImGui::Selectable(item.c_str(), node.id == selectedId))
                {
                    selectedId = node.id;
                    changed = true;
                }
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        return changed;
    }

    bool DrawLinkageParams()
    {
        if (!EnsureLinkage())
        {
            ImGui::TextWrapped("%s", linkageNotice.c_str());
            return false;
        }
        ImGui::TextColored({0.93f, 0.76f, 0.35f, 1.0f}, "物理连杆 · 工坊内实时求解");
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled(
            "物理解算就在本工坊内：关节点是刚体，连杆是固定长度 DistanceConstraint。"
            "同一关节点可接入多根连杆；点选节点后，在右侧新建/修改连杆。");
        ImGui::PopTextWrapPos();
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "创建 / 选择关节点");
        if (ImGui::Button("＋ 新建自由关节", {136.0f, 26.0f}))
        {
            const int count = static_cast<int>(linkage.GetNodes().size());
            const int id = linkage.AddNode(-0.20f + 0.11f * static_cast<float>(count % 4),
                0.12f - 0.08f * static_cast<float>(count % 3), 1.0f, false);
            if (id != 0)
            {
                selectedNodeId = id;
                newLinkNodeB = id;
                linkageNotice = "已新建自由关节 #" + std::to_string(id)
                    + "；可在右侧把它设为某根连杆的端点。";
            }
            else
            {
                linkageNotice = "新建关节失败：" + linkage.GetLastError();
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("＋ 固定铰点", {102.0f, 26.0f}))
        {
            const int count = static_cast<int>(linkage.GetNodes().size());
            const int id = linkage.AddNode(-0.40f + 0.14f * static_cast<float>(count % 3),
                -0.16f - 0.06f * static_cast<float>(count % 2), 1.0f, true);
            if (id != 0)
            {
                selectedNodeId = id;
                newLinkNodeA = id;
                linkageNotice = "已新建固定铰点 #" + std::to_string(id)
                    + "；固定铰点可直接作为连杆的机架端。";
            }
            else
            {
                linkageNotice = "新建固定铰点失败：" + linkage.GetLastError();
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("清空", {44.0f, 26.0f}))
        {
            linkage.Clear();
            selectedNodeId = selectedLinkId = 0;
            newLinkNodeA = newLinkNodeB = 0;
            linkageNotice = "画布已清空；新建自由关节/固定铰点后再创建连杆。";
        }
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "关节点列表（点击选中，暂停时可拖动）");
        const std::vector<LinkageNode> nodes = linkage.GetNodes();
        if (nodes.empty())
        {
            ImGui::TextDisabled("还没有关节点");
        }
        for (const LinkageNode& node : nodes)
        {
            ImGui::PushID(node.id);
            char row[96];
            std::snprintf(row, sizeof(row), "关节 #%d  %s  (%.3f, %.3f)",
                node.id, node.fixed ? "固定" : "自由",
                static_cast<double>(node.x), static_cast<double>(node.y));
            if (ImGui::Selectable(row, selectedNodeId == node.id, 0, {218.0f, 22.0f}))
            {
                selectedNodeId = node.id;
                if (newLinkNodeA == 0) { newLinkNodeA = node.id; }
                else if (newLinkNodeB == 0 || newLinkNodeB == newLinkNodeA) { newLinkNodeB = node.id; }
                else if (newLinkNodeA != node.id && newLinkNodeB != node.id)
                {
                    newLinkNodeA = newLinkNodeB;
                    newLinkNodeB = node.id;
                }
            }
            ImGui::SameLine();
            bool fixed = node.fixed;
            if (ImGui::Checkbox("固定", &fixed))
            {
                (void)linkage.SetNodeFixed(node.id, fixed);
                linkageNotice = "关节 #" + std::to_string(node.id)
                    + (fixed ? " 已改为固定机架铰点。" : " 已改为自由动铰点。");
                ImGui::PopID();
                break;
            }
            if (selectedNodeId == node.id)
            {
                ImGui::PushItemWidth(96.0f);
                float mass = node.mass;
                if (ImGui::DragFloat("质量 kg", &mass, 0.02f, 0.05f, 5.0f, "%.2f"))
                {
                    (void)linkage.SetNodeMass(node.id, mass);
                    linkageNotice = "已修改关节 #" + std::to_string(node.id) + " 的质量并重建求解。";
                    ImGui::PopItemWidth();
                    ImGui::PopID();
                    break;
                }
                ImGui::PopItemWidth();
                float x = 0, y = 0, vx = 0, vy = 0;
                if (linkage.GetNodeState(node.id, x, y, vx, vy))
                {
                    ImGui::TextDisabled("  当前 (%.3f, %.3f)  v (%.3f, %.3f)",
                        static_cast<double>(x), static_cast<double>(y),
                        static_cast<double>(vx), static_cast<double>(vy));
                }
                if (ImGui::SmallButton("删关节"))
                {
                    (void)linkage.RemoveNode(node.id);
                    selectedNodeId = 0;
                    if (newLinkNodeA == node.id) newLinkNodeA = 0;
                    if (newLinkNodeB == node.id) newLinkNodeB = 0;
                    linkageNotice = "已删除关节及其附着的连杆。";
                    ImGui::PopID();
                    break;
                }
            }
            ImGui::PopID();
        }
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "求解场");
        if (ImGui::Checkbox("启用重力", &linkageGravityEnabled))
        {
            linkage.SetGravityScale(linkageGravityEnabled ? linkageGravityScale : 0.0f);
            linkageNotice = linkageGravityEnabled ? "重力已启用。" : "重力已关闭（只剩外部拖拽力）。";
        }
        ImGui::SameLine();
        ImGui::PushItemWidth(110.0f);
        if (ImGui::DragFloat("g 倍率", &linkageGravityScale, 0.05f, 0.0f, 4.0f, "%.2f"))
        {
            linkage.SetGravityScale(linkageGravityEnabled ? linkageGravityScale : 0.0f);
        }
        ImGui::PopItemWidth();
        ImGui::TextDisabled("求解固定步长 480 Hz；暂停时编辑会重建 Jolt 世界。");
        if (!linkageNotice.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextWrapped("%s", linkageNotice.c_str());
            ImGui::PopTextWrapPos();
        }
        return false;
    }

    ImVec2 LinkageToScreen(const float x, const float y) const
    {
        return {
            linkageCanvasPosition.x + linkageCanvasSize.x * 0.5f + x * linkageWorldScale,
            linkageCanvasPosition.y + linkageCanvasSize.y * 0.5f + 8.0f - y * linkageWorldScale};
    }

    void LinkageScreenToWorld(const ImVec2 screen, float& x, float& y) const
    {
        x = (screen.x - linkageCanvasPosition.x - linkageCanvasSize.x * 0.5f) / linkageWorldScale;
        y = (linkageCanvasPosition.y + linkageCanvasSize.y * 0.5f + 8.0f - screen.y) / linkageWorldScale;
    }

    void DrawLinkagePreview(const ImVec2 canvasPosition, const ImVec2 canvasSize)
    {
        if (!EnsureLinkage())
        {
            return;
        }
        linkageCanvasPosition = canvasPosition;
        linkageCanvasSize = canvasSize;
        const float usableWidth = std::max(100.0f, canvasSize.x - 34.0f);
        const float usableHeight = std::max(90.0f, canvasSize.y - 46.0f);
        linkageWorldScale = std::clamp(std::min(usableWidth / 2.35f, usableHeight / 1.85f), 42.0f, 320.0f);
        ImDrawList* drawList = ImGui::GetWindowDrawList();
        DrawCanvasBackdrop(drawList, canvasPosition, canvasSize,
            "物理连杆 · LIVE JOLT 480 Hz", "拖关节施加受力/编辑 · 金=固定铰 · 蓝=自由关节 · 绿=连杆");
        const ImVec2 axisLeft = LinkageToScreen(-1.22f, 0.0f);
        const ImVec2 axisRight = LinkageToScreen(1.22f, 0.0f);
        drawList->AddLine(axisLeft, axisRight, IM_COL32(52, 76, 94, 160), 1.0f);

        const std::vector<LinkageNode> nodesBefore = linkage.GetNodes();
        const std::vector<LinkageLink> links = linkage.GetLinks();
        auto readPosition = [this](const int id, ImVec2& out) {
            float x = 0, y = 0, vx = 0, vy = 0;
            if (linkage.GetNodeState(id, x, y, vx, vy))
            {
                out = LinkageToScreen(x, y);
                return true;
            }
            out = {};
            return false;
        };

        // Links first, joints on top.
        for (const LinkageLink& link : links)
        {
            ImVec2 a{};
            ImVec2 b{};
            if (!readPosition(link.nodeA, a) || !readPosition(link.nodeB, b))
            {
                continue;
            }
            const bool selected = link.id == selectedLinkId;
            ImU32 color = link.enabled
                ? (selected ? IM_COL32(255, 210, 96, 255) : IM_COL32(98, 220, 162, 255))
                : IM_COL32(100, 112, 124, 220);
            drawList->AddLine(a, b, color, selected ? 5.0f : 4.0f);
            const ImVec2 mid{(a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f};
            char label[48];
            if (selected)
            {
                std::snprintf(label, sizeof(label), "L%d %.3f%s",
                    link.id, static_cast<double>(link.restLength), link.enabled ? "" : " 停用");
            }
            else
            {
                std::snprintf(label, sizeof(label), "L%d", link.id);
            }
            drawList->AddText({mid.x + 7.0f, mid.y - 17.0f},
                link.enabled ? IM_COL32(174, 226, 193, 255) : IM_COL32(145, 154, 164, 255), label);
        }

        ImGuiIO& io = ImGui::GetIO();
        const bool inside = io.MousePos.x >= canvasPosition.x && io.MousePos.x <= canvasPosition.x + canvasSize.x
            && io.MousePos.y >= canvasPosition.y && io.MousePos.y <= canvasPosition.y + canvasSize.y;
        int hoveredNode = 0;
        for (const LinkageNode& node : nodesBefore)
        {
            ImVec2 point{};
            if (!readPosition(node.id, point))
            {
                continue;
            }
            const bool selected = node.id == selectedNodeId;
            if (node.fixed)
            {
                const ImVec2 half{7.0f, 7.0f};
                drawList->AddRectFilled({point.x - half.x, point.y - half.y},
                    {point.x + half.x, point.y + half.y}, IM_COL32(232, 184, 82, 255));
                drawList->AddLine({point.x - 12.0f, point.y + 11.0f},
                    {point.x + 12.0f, point.y + 11.0f}, IM_COL32(232, 184, 82, 255), 2.0f);
            }
            else
            {
                drawList->AddCircleFilled(point, 7.5f, IM_COL32(101, 196, 255, 255), 20);
                drawList->AddCircle(point, 8.0f, IM_COL32(20, 31, 46, 255), 20, 1.5f);
            }
            if (selected)
            {
                drawList->AddCircle(point, 13.0f, IM_COL32(255, 221, 105, 255), 24, 2.0f);
            }
            char label[24];
            std::snprintf(label, sizeof(label), "#%d", node.id);
            drawList->AddText({point.x + 11.0f, point.y - 17.0f},
                selected ? IM_COL32(255, 235, 153, 255) : IM_COL32(204, 218, 233, 255), label);
            if (inside && std::hypot(io.MousePos.x - point.x, io.MousePos.y - point.y) <= 15.0f)
            {
                hoveredNode = node.id;
            }
        }

        if (inside && ImGui::IsMouseClicked(0))
        {
            if (hoveredNode != 0)
            {
                selectedNodeId = hoveredNode;
                dragNodeId = hoveredNode;
                linkageNotice = linkage.IsRunning()
                    ? "拖动自由关节 -> 对它施加实时拖拽弹簧力；固定铰点不会被拖动。"
                    : "暂停编辑：拖动关节点会移动其铰点位置；松手后可继续新建/修改连杆。";
            }
            else
            {
                dragNodeId = 0;
                selectedLinkId = 0;
                float bestDistance = 12.0f;
                for (const LinkageLink& link : links)
                {
                    ImVec2 a{}, b{};
                    if (!readPosition(link.nodeA, a) || !readPosition(link.nodeB, b)) continue;
                    const float dx = b.x - a.x, dy = b.y - a.y;
                    const float len2 = dx * dx + dy * dy;
                    const float t = len2 > 0.0001f
                        ? std::clamp(((io.MousePos.x - a.x) * dx + (io.MousePos.y - a.y) * dy) / len2, 0.0f, 1.0f)
                        : 0.0f;
                    const float px = a.x + t * dx, py = a.y + t * dy;
                    const float distance = std::hypot(io.MousePos.x - px, io.MousePos.y - py);
                    if (distance < bestDistance)
                    {
                        bestDistance = distance;
                        selectedLinkId = link.id;
                    }
                }
            }
        }

        if (dragNodeId != 0)
        {
            if (!ImGui::IsMouseDown(0))
            {
                dragNodeId = 0;
            }
            else
            {
                float targetX = 0.0f, targetY = 0.0f;
                LinkageScreenToWorld(io.MousePos, targetX, targetY);
                targetX = std::clamp(targetX, -1.35f, 1.35f);
                targetY = std::clamp(targetY, -1.10f, 1.10f);
                const LinkageNode* dragged = nullptr;
                for (const LinkageNode& node : nodesBefore) if (node.id == dragNodeId) dragged = &node;
                if (dragged != nullptr)
                {
                    if (!linkage.IsRunning())
                    {
                        if (std::hypot(dragged->x - targetX, dragged->y - targetY) > 0.0005f)
                        {
                            (void)linkage.SetNodePosition(dragNodeId, targetX, targetY);
                        }
                    }
                    else if (!dragged->fixed)
                    {
                        float x = 0, y = 0, vx = 0, vy = 0;
                        (void)linkage.GetNodeState(dragNodeId, x, y, vx, vy);
                        const float spring = 95.0f * dragged->mass;
                        const float damper = 12.0f * dragged->mass;
                        (void)linkage.SetExternalForce(dragNodeId,
                            (targetX - x) * spring - vx * damper,
                            (targetY - y) * spring - vy * damper);
                    }
                }
            }
        }

        if (linkage.IsRunning())
        {
            linkage.Advance(static_cast<double>(io.DeltaTime));
            drawList->AddText({canvasPosition.x + 14.0f, canvasPosition.y + canvasSize.y - 22.0f},
                IM_COL32(111, 221, 163, 255), "● 求解运行中");
        }
        else
        {
            drawList->AddText({canvasPosition.x + 14.0f, canvasPosition.y + canvasSize.y - 22.0f},
                IM_COL32(240, 184, 97, 255), "Ⅱ 已暂停：拖关节编辑几何");
        }
    }

    void DrawLinkageControls()
    {
        if (!EnsureLinkage())
        {
            return;
        }
        const bool running = linkage.IsRunning();
        if (ImGui::Button(running ? "Ⅱ 暂停求解" : "▶ 运行求解", {112.0f, 28.0f}))
        {
            linkage.SetRunning(!running);
            linkageNotice = !running
                ? "物理解算开始：Jolt 480 Hz 固定步长；连杆是真实 DistanceConstraint。"
                : "物理解算已暂停；当前姿态保留，可拖动关节点编辑。";
        }
        ImGui::SameLine();
        if (ImGui::Button("重置姿态", {92.0f, 28.0f}))
        {
            linkage.Reset();
            linkageNotice = "已恢复所有关节到作者设定位置，速度/时间清零并暂停。";
        }
        ImGui::SameLine();
        ImGui::Text("t %.3f s   |AB|-L 误差 max %.5f   %s",
            static_cast<double>(linkage.GetTimeSeconds()),
            static_cast<double>(linkage.GetMaxConstraintError()),
            running ? "RUNNING" : "PAUSED");
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "创建连杆 · 选两个已有节点即可连接");
        const std::vector<LinkageNode> nodes = linkage.GetNodes();
        LinkageNodeCombo("端点 A##newlink", newLinkNodeA, nodes);
        ImGui::SameLine();
        LinkageNodeCombo("端点 B##newlink", newLinkNodeB, nodes);
        ImGui::SameLine();
        if (ImGui::Button("＋ 创建连杆", {116.0f, 26.0f}))
        {
            const int id = linkage.AddLink(newLinkNodeA, newLinkNodeB, 0.0f);
            if (id != 0)
            {
                selectedLinkId = id;
                linkageNotice = "已创建连杆 L" + std::to_string(id)
                    + "：长度取两端当前距离。可在下方改长度、端点或启用状态。";
            }
            else
            {
                linkageNotice = "创建连杆失败：" + (linkage.GetLastError().empty()
                    ? "需要选择两个不同的关节点（且不能重复同一对端点）"
                    : linkage.GetLastError());
            }
        }
        ImGui::SameLine();
        ImGui::TextDisabled("共享端点 = 互相连接，多根杆可汇于同一铰点");
        const std::vector<LinkageLink> linksBefore = linkage.GetLinks();
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "连杆列表（勾选=参与求解；端点/长度/启用均可修改）");
        ImGui::BeginChild("linkage_links_scroll", {0.0f, 98.0f}, true);
        if (linksBefore.empty())
        {
            ImGui::TextDisabled("还没有连杆：先在上方选择两个关节点并点“创建连杆”。");
        }
        for (const LinkageLink& link : linksBefore)
        {
            ImGui::PushID(link.id);
            bool enabled = link.enabled;
            if (ImGui::Checkbox("##enabled", &enabled))
            {
                (void)linkage.SetLinkEnabled(link.id, enabled);
                linkageNotice = "连杆 L" + std::to_string(link.id)
                    + (enabled ? " 已启用并加入 Jolt 求解。" : " 已停用：保留几何参考，不参与求解。");
                ImGui::PopID();
                break;
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("启用/停用这根连杆的物理约束");
            ImGui::SameLine();
            ImGui::TextColored(link.id == selectedLinkId
                    ? ImVec4{1.0f, 0.85f, 0.40f, 1.0f} : ImVec4{0.66f, 0.86f, 0.72f, 1.0f},
                "L%d", link.id);
            ImGui::SameLine();
            int nodeA = link.nodeA;
            if (LinkageNodeCombo("##link_a", nodeA, nodes))
            {
                if (!linkage.SetLinkEndpoints(link.id, nodeA, link.nodeB))
                {
                    linkageNotice = "修改连杆 L" + std::to_string(link.id) + " 端点失败：" + linkage.GetLastError();
                }
                else
                {
                    linkageNotice = "连杆 L" + std::to_string(link.id) + " A 端已接到关节 #"
                        + std::to_string(nodeA) + "，求解约束已重建。";
                }
                ImGui::PopID();
                break;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("↔");
            ImGui::SameLine();
            int nodeB = link.nodeB;
            if (LinkageNodeCombo("##link_b", nodeB, nodes))
            {
                if (!linkage.SetLinkEndpoints(link.id, link.nodeA, nodeB))
                {
                    linkageNotice = "修改连杆 L" + std::to_string(link.id) + " 端点失败：" + linkage.GetLastError();
                }
                else
                {
                    linkageNotice = "连杆 L" + std::to_string(link.id) + " B 端已接到关节 #"
                        + std::to_string(nodeB) + "，求解约束已重建。";
                }
                ImGui::PopID();
                break;
            }
            ImGui::SameLine();
            ImGui::PushItemWidth(108.0f);
            float length = link.restLength;
            if (ImGui::DragFloat("L##length", &length, 0.002f, 0.03f, 2.50f, "%.3f"))
            {
                if (length > 0.03f)
                {
                    (void)linkage.SetLinkLength(link.id, length);
                    linkageNotice = "连杆 L" + std::to_string(link.id) + " 长度已改为 "
                        + std::to_string(length) + " 并重建约束。";
                }
                ImGui::PopItemWidth();
                ImGui::PopID();
                break;
            }
            ImGui::PopItemWidth();
            ImGui::SameLine();
            if (ImGui::SmallButton("删"))
            {
                (void)linkage.RemoveLink(link.id);
                linkageNotice = "已删除连杆 L" + std::to_string(link.id) + "。";
                if (selectedLinkId == link.id) selectedLinkId = 0;
                ImGui::PopID();
                break;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("选"))
            {
                selectedLinkId = link.id;
                linkageNotice = "已选中连杆 L" + std::to_string(link.id) + "（金色高亮）。";
            }
            ImGui::PopID();
        }
        ImGui::EndChild();
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("%s", linkageNotice.c_str());
        ImGui::PopTextWrapPos();
    }

    [[nodiscard]] std::string PaintEndpointLabel(const int partId, const int endpointId) const
    {
        if (partId == 0 || endpointId == 0) return "（未选）";
        return "零件#" + std::to_string(partId) + " : 端点#" + std::to_string(endpointId);
    }

    void PaintSelectEndpoint(const int partId, const int endpointId)
    {
        if (endpointId == 0) return;
        if (paintPendingEndpointA == 0)
        {
            paintPendingPartA = partId;
            paintPendingEndpointA = endpointId;
            paintNotice = "已选端点 A：" + PaintEndpointLabel(partId, endpointId)
                + "。再点另一个端点或按钮来连接。";
        }
        else if (paintPendingPartA == partId && paintPendingEndpointA == endpointId)
        {
            paintNotice = "端点 A 保持不变。点另一个端点设为 B。";
        }
        else
        {
            paintPendingPartB = partId;
            paintPendingEndpointB = endpointId;
            paintNotice = "已选端点 B：" + PaintEndpointLabel(partId, endpointId)
                + "。现在可点“铰接”或“刚性连杆”。";
        }
    }

    bool DrawPaintParams()
    {
        if (!EnsurePaint())
        {
            ImGui::TextWrapped("%s", paintNotice.c_str());
            return false;
        }
        ImGui::TextColored({0.93f, 0.76f, 0.35f, 1.0f}, "蓝图枪械零件 · 工坊内物理解算");
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled(
            "蓝图模式：用直线/矩形/圆/圆弧（拉拽）画零件轮廓；再选“端点”或“碰撞箱”在零件上点/拖。"
            "轮廓是矢量蓝图图元，碰撞箱是真实 Jolt 复合碰撞体，所有零件在工坊内实时求解。");
        ImGui::PopTextWrapPos();
        ImGui::Separator();
        if (ImGui::Button("＋ 新建空白零件", {142.0f, 26.0f}))
        {
            const int id = paint.AddPart();
            if (id != 0)
            {
                paintActivePart = id;
                paintSelectedBox = 0;
                (void)paint.AddBlueprintRectangle(id, -0.16f, -0.06f, 0.16f, 0.06f);
                paintNotice = "新建蓝图零件 #" + std::to_string(id)
                    + "：默认给了一个矩形图元；用直线/矩形/圆/圆弧改蓝图轮廓，再切“碰撞箱”放物理碰撞箱。";
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("清空蓝图", {82.0f, 26.0f}))
        {
            (void)paint.ClearBlueprintShapes(paintActivePart);
            paintNotice = "已清空当前零件的蓝图图元；碰撞箱/端点仍保留，可重新画轮廓。";
        }
        ImGui::SameLine();
        if (ImGui::Button("删零件", {62.0f, 26.0f}))
        {
            const int removed = paintActivePart;
            if (paint.RemovePart(removed))
            {
                paintActivePart = paint.GetParts().empty() ? 0 : paint.GetParts()[0].id;
                paintNotice = "已删除手绘零件 #" + std::to_string(removed) + " 及其连接。";
            }
        }
        ImGui::Separator();
        ImGui::TextColored({0.55f, 0.86f, 0.64f, 1.0f}, "保存 / 导入蓝图（全部零件、图元、碰撞箱、端点、连接、弹簧）");
        ImGui::PushItemWidth(-1.0f);
        ImGui::InputText("##blueprint_filename", blueprintFileName.data(), blueprintFileName.size());
        ImGui::PopItemWidth();
        const std::filesystem::path blueprintFolder = exportRoot / "blueprints";
        auto blueprintFileTarget = [&]() {
            std::string name = blueprintFileName.data();
            if (name.empty()) name = "my-trigger.gfblueprint";
            if (std::filesystem::path(name).extension().empty()) name += ".gfblueprint";
            return blueprintFolder / name;
        };
        if (ImGui::Button("保存蓝图", {96.0f, 26.0f}))
        {
            std::string saveError;
            const std::filesystem::path target = blueprintFileTarget();
            if (paint.SaveBlueprintFile(target, &saveError))
            {
                blueprintFileNotice = "蓝图已保存：" + target.string();
            }
            else
            {
                blueprintFileNotice = "保存蓝图失败：" + saveError;
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("导入蓝图", {96.0f, 26.0f}))
        {
            std::string loadError;
            const std::filesystem::path target = blueprintFileTarget();
            if (paint.LoadBlueprintFile(target, &loadError))
            {
                paintActivePart = paint.GetParts().empty() ? 0 : paint.GetParts()[0].id;
                paintSelectedBox = 0;
                paintPendingPartA = paintPendingEndpointA = paintPendingPartB = paintPendingEndpointB = 0;
                partDragging = false;
                blueprintShapeDragging = false;
                paintBoxDragging = false;
                paintTool = PaintTool::Move;
                blueprintTriggerNotice.clear();
                blueprintFileNotice = "蓝图已导入：" + target.string()
                    + " · " + std::to_string(paint.GetParts().size()) + " 个零件，"
                    + std::to_string(paint.GetConnections().size()) + " 个连接。";
            }
            else
            {
                blueprintFileNotice = "导入蓝图失败：" + loadError;
            }
        }
        ImGui::TextDisabled("%s", blueprintFolder.string().c_str());
        if (!blueprintFileNotice.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored({0.95f, 0.80f, 0.45f, 1.0f}, "%s", blueprintFileNotice.c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "蓝图零件列表（点击设为当前编辑零件）");
        const std::vector<PaintedGunPart> parts = paint.GetParts();
        for (const PaintedGunPart& part : parts)
        {
            ImGui::PushID(part.id * 1949 + 7);
            char row[144];
            std::snprintf(row, sizeof(row), "#%d %s · 图元%d 箱%d 端点%d",
                part.id, part.name.c_str(), static_cast<int>(part.shapes.size()),
                static_cast<int>(part.boxes.size()), static_cast<int>(part.endpoints.size()));
            if (ImGui::Selectable(row, paintActivePart == part.id, 0, {244.0f, 22.0f}))
            {
                paintActivePart = part.id;
                paintSelectedBox = 0;
            }
            ImGui::SameLine();
            bool fixed = part.fixed;
            if (ImGui::Checkbox("固定", &fixed))
            {
                (void)paint.SetPartFixed(part.id, fixed);
                paintNotice = "零件 #" + std::to_string(part.id)
                    + (fixed ? " 已设为固定机架刚体；其他手绘零件会与它碰撞。" : " 已恢复动态刚体，可受重力和连接驱动。");
                ImGui::PopID();
                break;
            }
            ImGui::PopID();
        }
        if (parts.empty())
        {
            ImGui::TextDisabled("还没有手绘零件：点“新建空白零件”。");
        }
        const PaintedGunPart* active = nullptr;
        for (const PaintedGunPart& part : parts)
        {
            if (part.id == paintActivePart) active = &part;
        }
        if (active != nullptr)
        {
            ImGui::TextColored({0.93f, 0.76f, 0.35f, 1.0f},
                "当前零件 #%d · %s", active->id, active->name.c_str());
            ImGui::PushItemWidth(110.0f);
            float mass = active->mass;
            if (ImGui::DragFloat("质量 kg", &mass, 0.02f, 0.05f, 10.0f, "%.2f"))
            {
                (void)paint.SetPartMass(active->id, mass);
                paintNotice = "零件 #" + std::to_string(active->id) + " 的质量已修改并重建刚体惯性。";
            }
            ImGui::PopItemWidth();
            ImGui::TextDisabled("蓝图几何包围盒中心 = 刚体质心；图元/端点/碰撞箱随刚体一起运动。");
            ImGui::Separator();
            ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "画布工具（编辑前请暂停求解）");
            int tool = static_cast<int>(paintTool);
            if (ImGui::RadioButton("拖动", &tool, static_cast<int>(PaintTool::Move))) paintTool = PaintTool::Move;
            ImGui::SameLine();
            if (ImGui::RadioButton("直线", &tool, static_cast<int>(PaintTool::Line))) paintTool = PaintTool::Line;
            ImGui::SameLine();
            if (ImGui::RadioButton("矩形", &tool, static_cast<int>(PaintTool::Rectangle))) paintTool = PaintTool::Rectangle;
            ImGui::SameLine();
            if (ImGui::RadioButton("圆", &tool, static_cast<int>(PaintTool::Circle))) paintTool = PaintTool::Circle;
            ImGui::SameLine();
            if (ImGui::RadioButton("圆弧", &tool, static_cast<int>(PaintTool::Arc))) paintTool = PaintTool::Arc;
            ImGui::SameLine();
            if (ImGui::RadioButton("橡皮", &tool, static_cast<int>(PaintTool::Erase))) paintTool = PaintTool::Erase;
            if (ImGui::RadioButton("端点", &tool, static_cast<int>(PaintTool::Endpoint))) paintTool = PaintTool::Endpoint;
            ImGui::SameLine();
            if (ImGui::RadioButton("碰撞箱", &tool, static_cast<int>(PaintTool::CollisionBox))) paintTool = PaintTool::CollisionBox;
            ImGui::PushItemWidth(120.0f);
            ImGui::DragFloat("圆弧角度°", &blueprintArcSweepDegrees, 1.0f, -360.0f, 360.0f, "%.0f");
            ImGui::PopItemWidth();
            ImGui::TextDisabled("拖动：暂停时点击零件轮廓/碰撞箱内部拖走整个零件（蓝图图元+碰撞箱+端点一起移动，连接跟随）；运行中请先暂停。");
            ImGui::TextDisabled("直线：拖起点→终点；矩形：拖对角；圆：从圆心拖半径；圆弧：从圆心拖起点，扫过角度用上方“圆弧角度°”。");
            ImGui::TextDisabled("橡皮：点击或拖过当前零件的蓝图图元，整条擦除（保留碰撞箱/端点/连接）。");
            ImGui::TextDisabled("端点：在零件上点一下；碰撞箱：在零件上拖矩形（单击放默认箱）。");
            ImGui::TextDisabled("固定正交视图（任选两个，不提供自由旋转；含上视图时可编辑，前/左视图只读投影）：");
            ImGui::PushItemWidth(128.0f);
            ImGui::Combo("视图 A", &blueprintViewA, "上视图 XY\0前视图 XZ\0左视图 YZ\0");
            ImGui::SameLine();
            ImGui::Combo("视图 B", &blueprintViewB, "上视图 XY\0前视图 XZ\0左视图 YZ\0");
            ImGui::PopItemWidth();
            if (blueprintViewA == blueprintViewB) blueprintViewB = (blueprintViewA + 1) % 3;
            ImGui::Checkbox("右侧显示三维轴测实体预览（按真实厚度 Z）", &blueprint3DPreview);
            ImGui::Separator();
            ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "蓝图图元（矢量轮廓，可单独删除/清空重画）");
            if (active->shapes.empty())
            {
                ImGui::TextDisabled("还没有蓝图图元：选直线/矩形/圆/圆弧，在画布上拖动绘制。");
            }
            for (const BlueprintShape& shape : active->shapes)
            {
                ImGui::PushID(shape.id * 4099 + 5);
                char label[192];
                if (shape.type == BlueprintShapeType::Line)
                {
                    std::snprintf(label, sizeof(label), "直线 #%d  (%.3f,%.3f)→(%.3f,%.3f)  L=%.3f",
                        shape.id, static_cast<double>(shape.startX), static_cast<double>(shape.startY),
                        static_cast<double>(shape.endX), static_cast<double>(shape.endY),
                        static_cast<double>(std::hypot(shape.endX - shape.startX, shape.endY - shape.startY)));
                }
                else if (shape.type == BlueprintShapeType::Rectangle)
                {
                    std::snprintf(label, sizeof(label), "矩形 #%d  (%.3f,%.3f)-(%.3f,%.3f)  %.3f×%.3f",
                        shape.id, static_cast<double>(shape.startX), static_cast<double>(shape.startY),
                        static_cast<double>(shape.endX), static_cast<double>(shape.endY),
                        static_cast<double>(std::abs(shape.endX - shape.startX)),
                        static_cast<double>(std::abs(shape.endY - shape.startY)));
                }
                else if (shape.type == BlueprintShapeType::Circle)
                {
                    std::snprintf(label, sizeof(label), "圆 #%d  圆心(%.3f,%.3f)  R=%.3f",
                        shape.id, static_cast<double>(shape.startX), static_cast<double>(shape.startY),
                        static_cast<double>(std::hypot(shape.endX - shape.startX, shape.endY - shape.startY)));
                }
                else
                {
                    constexpr float kDegrees = 57.2957795f;
                    const float startAngle = std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                    std::snprintf(label, sizeof(label), "圆弧 #%d  圆心(%.3f,%.3f) R=%.3f 角%.0f° 扫%.0f°",
                        shape.id, static_cast<double>(shape.startX), static_cast<double>(shape.startY),
                        static_cast<double>(std::hypot(shape.endX - shape.startX, shape.endY - shape.startY)),
                        static_cast<double>(startAngle * kDegrees),
                        static_cast<double>(shape.sweepAngle * kDegrees));
                }
                ImGui::TextUnformatted(label);
                ImGui::SameLine();
                if (ImGui::SmallButton("删图元"))
                {
                    (void)paint.RemoveBlueprintShape(active->id, shape.id);
                    paintNotice = "已删除蓝图图元 #" + std::to_string(shape.id) + " 并重建零件重心。";
                    ImGui::PopID();
                    break;
                }
                ImGui::PopID();
            }
            ImGui::Separator();
            ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "这个零件上的碰撞箱（真实 Jolt 碰撞体）");
            if (active->boxes.empty())
            {
                ImGui::TextColored({1.0f, 0.65f, 0.42f, 1.0f}, "还没有碰撞箱 → 此零件暂不参与刚体求解");
            }
            for (const PaintCollisionBox& box : active->boxes)
            {
                ImGui::PushID(box.id * 7919 + 3);
                char label[96];
                std::snprintf(label, sizeof(label), "碰撞箱 #%d  (%.3f, %.3f)  %.3f × %.3f",
                    box.id, static_cast<double>(box.centerX), static_cast<double>(box.centerY),
                    static_cast<double>(box.halfWidth), static_cast<double>(box.halfHeight));
                if (ImGui::Selectable(label, paintSelectedBox == box.id, 0, {228.0f, 22.0f}))
                {
                    paintSelectedBox = box.id;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("删箱"))
                {
                    if (paint.IsRunning()) (void)paint.SetRunning(false);
                    const bool removedBox = paint.RemoveCollisionBox(active->id, box.id);
                    if (paintSelectedBox == box.id) paintSelectedBox = 0;
                    paintNotice = removedBox
                        ? "已删除零件 #" + std::to_string(active->id)
                            + " 的碰撞箱 #" + std::to_string(box.id) + " 并重建碰撞体。"
                        : "删除碰撞箱失败：" + paint.GetLastError();
                    ImGui::PopID();
                    break;
                }
                if (paintSelectedBox == box.id)
                {
                    float cx = box.centerX, cy = box.centerY, hw = box.halfWidth, hh = box.halfHeight;
                    ImGui::PushItemWidth(92.0f);
                    bool boxChanged = false;
                    boxChanged |= ImGui::DragFloat("中心 X", &cx, 0.002f, -1.35f, 1.35f, "%.3f");
                    ImGui::SameLine();
                    boxChanged |= ImGui::DragFloat("中心 Y", &cy, 0.002f, -1.0f, 0.95f, "%.3f");
                    boxChanged |= ImGui::DragFloat("半宽 W", &hw, 0.002f, 0.008f, 1.0f, "%.3f");
                    ImGui::SameLine();
                    boxChanged |= ImGui::DragFloat("半高 H", &hh, 0.002f, 0.008f, 0.8f, "%.3f");
                    ImGui::PopItemWidth();
                    if (boxChanged)
                    {
                        (void)paint.UpdateCollisionBox(active->id, box.id, cx, cy, hw, hh);
                        paintNotice = "已修改碰撞箱 #" + std::to_string(box.id) + " 的位置/尺寸并重建复合碰撞体。";
                    }
                }
                ImGui::PopID();
            }
            if (!active->boxes.empty())
            {
                if (ImGui::Button("清空此零件所有碰撞箱", {190.0f, 24.0f}))
                {
                    if (paint.IsRunning()) (void)paint.SetRunning(false);
                    std::vector<int> boxIds;
                    for (const PaintCollisionBox& box : active->boxes) boxIds.push_back(box.id);
                    bool allRemoved = true;
                    for (const int boxId : boxIds)
                    {
                        allRemoved = paint.RemoveCollisionBox(active->id, boxId) && allRemoved;
                    }
                    paintSelectedBox = 0;
                    paintNotice = allRemoved
                        ? "已清空零件 #" + std::to_string(active->id) + " 的全部碰撞箱；零件保留但暂不参与刚体求解。"
                        : "部分碰撞箱删除失败：" + paint.GetLastError();
                }
            }
            ImGui::Separator();
            ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "这个零件上的端点（关节/连接位置）");
            if (active->endpoints.empty())
            {
                ImGui::TextDisabled("还没有端点：切“加端点”后在画布零件上点一下。");
            }
            for (const PaintEndpoint& endpoint : active->endpoints)
            {
                ImGui::PushID(endpoint.id * 3571 + 11);
                const bool pending = (paintPendingPartA == active->id && paintPendingEndpointA == endpoint.id)
                    || (paintPendingPartB == active->id && paintPendingEndpointB == endpoint.id);
                char label[96];
                std::snprintf(label, sizeof(label), "端点 #%d  (%.3f, %.3f)%s%s",
                    endpoint.id, static_cast<double>(endpoint.x), static_cast<double>(endpoint.y),
                    paintPendingPartA == active->id && paintPendingEndpointA == endpoint.id ? "  [A]" : "",
                    paintPendingPartB == active->id && paintPendingEndpointB == endpoint.id ? "  [B]" : "");
                if (ImGui::Selectable(label, pending, 0, {234.0f, 22.0f}))
                {
                    PaintSelectEndpoint(active->id, endpoint.id);
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("删端"))
                {
                    (void)paint.RemoveEndpoint(active->id, endpoint.id);
                    if (paintPendingPartA == active->id && paintPendingEndpointA == endpoint.id)
                    { paintPendingPartA = paintPendingEndpointA = 0; }
                    if (paintPendingPartB == active->id && paintPendingEndpointB == endpoint.id)
                    { paintPendingPartB = paintPendingEndpointB = 0; }
                    paintNotice = "已删除端点 #" + std::to_string(endpoint.id) + " 及依赖连接。";
                    ImGui::PopID();
                    break;
                }
                if (pending)
                {
                    float ex = endpoint.x, ey = endpoint.y;
                    ImGui::PushItemWidth(96.0f);
                    bool endpointChanged = false;
                    endpointChanged |= ImGui::DragFloat("端点 X", &ex, 0.002f, -1.35f, 1.35f, "%.3f");
                    ImGui::SameLine();
                    endpointChanged |= ImGui::DragFloat("端点 Y", &ey, 0.002f, -1.0f, 0.95f, "%.3f");
                    ImGui::PopItemWidth();
                    if (endpointChanged)
                    {
                        (void)paint.MoveEndpoint(active->id, endpoint.id, ex, ey);
                        paintNotice = "端点 #" + std::to_string(endpoint.id) + " 坐标已移动并重建相关约束。";
                    }
                }
                ImGui::PopID();
            }
        }
        ImGui::Separator();
        if (!paintNotice.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextWrapped("%s", paintNotice.c_str());
            ImGui::PopTextWrapPos();
        }
        return false;
    }

    ImVec2 PaintToScreen(const float worldX, const float worldY) const
    {
        return {
            paintCanvasPosition.x + paintCanvasSize.x * 0.5f + worldX * paintWorldScale,
            paintCanvasPosition.y + paintCanvasSize.y * 0.5f + 8.0f - worldY * paintWorldScale};
    }

    void PaintScreenToWorld(const ImVec2 screen, float& worldX, float& worldY) const
    {
        worldX = (screen.x - paintCanvasPosition.x - paintCanvasSize.x * 0.5f) / paintWorldScale;
        worldY = (paintCanvasPosition.y + paintCanvasSize.y * 0.5f + 8.0f - screen.y) / paintWorldScale;
    }

    ImVec2 PaintTransformPoint(const PaintedGunPart& part, const float poseX, const float poseY,
        const float angle, const float authoredX, const float authoredY) const
    {
        const float dx = authoredX - part.originX;
        const float dy = authoredY - part.originY;
        const float cosine = std::cos(angle);
        const float sine = std::sin(angle);
        return PaintToScreen(poseX + cosine * dx - sine * dy, poseY + sine * dx + cosine * dy);
    }

    void DrawOrthographicPane(const ImVec2 pos, const ImVec2 size, const int view)
    {
        if (view == 0 || size.x < 40.0f || size.y < 50.0f) return;
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(pos, {pos.x + size.x, pos.y + size.y}, IM_COL32(10, 16, 24, 255), 3.0f);
        draw->AddRect(pos, {pos.x + size.x, pos.y + size.y}, IM_COL32(70, 100, 125, 255), 3.0f, 0, 1.0f);
        const char* title = view == 1 ? "前视图 XZ · X→ Z↑ · 固定正交" : "左视图 YZ · Y→ Z↑ · 固定正交";
        draw->AddText({pos.x + 8.0f, pos.y + 7.0f}, IM_COL32(130, 205, 240, 255), title);
        draw->AddText({pos.x + 8.0f, pos.y + 24.0f}, IM_COL32(145, 160, 175, 255),
            "厚度 Z=±0.10 · 只读投影 · 俯视为可编辑主视图");
        const float left = pos.x + 12.0f, right = pos.x + size.x - 12.0f;
        const float top = pos.y + 46.0f, bottom = pos.y + size.y - 14.0f;
        if (right <= left || bottom <= top) return;
        const float hMin = view == 1 ? PaintedPartAssembly::kWorldMinX : PaintedPartAssembly::kWorldMinY;
        const float hMax = view == 1 ? PaintedPartAssembly::kWorldMaxX : PaintedPartAssembly::kWorldMaxY;
        const float zHalf = 0.10f;
        auto project = [&](const float horizontal, const float z) {
            return ImVec2{left + (horizontal - hMin) / (hMax - hMin) * (right - left),
                bottom - (z + zHalf) / (2.0f * zHalf) * (bottom - top)};
        };
        const float z0 = project(hMin, 0.0f).y;
        draw->AddLine({left, z0}, {right, z0}, IM_COL32(50, 68, 86, 255), 1.0f);
        draw->AddLine({left, top}, {right, top}, IM_COL32(90, 170, 210, 160), 1.0f);
        draw->AddLine({left, bottom}, {right, bottom}, IM_COL32(90, 170, 210, 160), 1.0f);
        const ImU32 palette[] = {
            IM_COL32(92, 196, 255, 95), IM_COL32(255, 158, 92, 95),
            IM_COL32(128, 222, 139, 95), IM_COL32(218, 148, 255, 95),
            IM_COL32(255, 216, 102, 95), IM_COL32(255, 130, 172, 95)};
        for (const PaintedGunPart& part : paint.GetParts())
        {
            const ImU32 color = palette[(part.id - 1) % 6];
            for (const PaintCollisionBox& box : part.boxes)
            {
                const float center = view == 1 ? box.centerX : box.centerY;
                const float half = view == 1 ? box.halfWidth : box.halfHeight;
                const ImVec2 a = project(center - half, zHalf);
                const ImVec2 b = project(center + half, -zHalf);
                draw->AddRectFilled(a, b, color);
                draw->AddRect(a, b, IM_COL32(105, 235, 164, 210), 0.0f, 0, 1.2f);
            }
            for (const BlueprintShape& shape : part.shapes)
            {
                float minH = view == 1 ? shape.startX : shape.startY;
                float maxH = minH;
                if (shape.type == BlueprintShapeType::Rectangle)
                {
                    const float a = view == 1 ? shape.startX : shape.startY;
                    const float b = view == 1 ? shape.endX : shape.endY;
                    minH = std::min(a, b); maxH = std::max(a, b);
                }
                else if (shape.type == BlueprintShapeType::Circle || shape.type == BlueprintShapeType::Arc)
                {
                    const float r = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                    const float c = view == 1 ? shape.startX : shape.startY;
                    if (shape.type == BlueprintShapeType::Circle) { minH = c - r; maxH = c + r; }
                    else
                    {
                        const float start = std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                        for (int i = 0; i <= 12; ++i)
                        {
                            const float a = start + shape.sweepAngle * static_cast<float>(i) / 12.0f;
                            const float h = (view == 1 ? shape.startX : shape.startY) + r * (view == 1 ? std::cos(a) : std::sin(a));
                            minH = std::min(minH, h); maxH = std::max(maxH, h);
                        }
                    }
                }
                draw->AddLine(project(minH, 0.0f), project(maxH, 0.0f), IM_COL32(255, 222, 133, 210), 1.6f);
            }
        }
    }

    void DrawBlueprintIsometricPane(const ImVec2 pos, const ImVec2 size)
    {
        if (size.x < 40.0f || size.y < 50.0f) return;
        ImDrawList* d = ImGui::GetWindowDrawList();
        d->AddRectFilled(pos, {pos.x + size.x, pos.y + size.y}, IM_COL32(9, 15, 23, 255), 3.0f);
        d->AddRect(pos, {pos.x + size.x, pos.y + size.y}, IM_COL32(70, 110, 135, 255), 3.0f, 0, 1.0f);
        d->AddText({pos.x + 8.0f, pos.y + 7.0f}, IM_COL32(130, 215, 245, 255), "三维轴测预览 · 真实厚度 Z");
        d->AddText({pos.x + 8.0f, pos.y + 24.0f}, IM_COL32(145, 165, 180, 255), "蓝绿=碰撞实体　金线=蓝图轮廓上下皮");
        const ImVec2 center{pos.x + size.x * 0.5f, pos.y + size.y * 0.55f};
        const float scale = std::clamp(std::min(size.x / 3.4f, size.y / 2.7f), 24.0f, 125.0f);
        auto iso = [&](const float x, const float y, const float z) {
            return ImVec2{center.x + (x - y) * 0.866f * scale,
                center.y - ((x + y) * 0.5f - z * 1.15f) * scale};
        };
        const ImU32 palette[] = {
            IM_COL32(92, 196, 255, 220), IM_COL32(255, 158, 92, 220),
            IM_COL32(128, 222, 139, 220), IM_COL32(218, 148, 255, 220),
            IM_COL32(255, 216, 102, 220), IM_COL32(255, 130, 172, 220)};
        const std::vector<PaintedGunPart> parts = paint.GetParts();
        for (const PaintedGunPart& part : parts)
        {
            const ImU32 main = palette[(part.id - 1) % 6];
            for (const PaintCollisionBox& box : part.boxes)
            {
                const float x0 = box.centerX - box.halfWidth, x1 = box.centerX + box.halfWidth;
                const float y0 = box.centerY - box.halfHeight, y1 = box.centerY + box.halfHeight;
                const float z0 = -part.halfDepth, z1 = part.halfDepth;
                const ImVec2 b0 = iso(x0, y0, z0), b1 = iso(x1, y0, z0), b2 = iso(x1, y1, z0), b3 = iso(x0, y1, z0);
                const ImVec2 t0 = iso(x0, y0, z1), t1 = iso(x1, y0, z1), t2 = iso(x1, y1, z1), t3 = iso(x0, y1, z1);
                const ImVec2 tq[4] = {t0, t1, t2, t3};
                d->AddConvexPolyFilled(tq, 4, IM_COL32(90, 180, 255, 42));
                const ImU32 edge = part.id == paintActivePart ? IM_COL32(160, 235, 255, 245) : main;
                d->AddLine(b0, b1, edge, 1.5f); d->AddLine(b1, b2, edge, 1.5f);
                d->AddLine(b2, b3, edge, 1.5f); d->AddLine(b3, b0, edge, 1.5f);
                d->AddLine(t0, t1, edge, 1.5f); d->AddLine(t1, t2, edge, 1.5f);
                d->AddLine(t2, t3, edge, 1.5f); d->AddLine(t3, t0, edge, 1.5f);
                d->AddLine(b0, t0, edge, 1.3f); d->AddLine(b1, t1, edge, 1.3f);
                d->AddLine(b2, t2, edge, 1.3f); d->AddLine(b3, t3, edge, 1.3f);
            }
            for (const BlueprintShape& shape : part.shapes)
            {
                const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                auto drawSkin = [&](const float z, const ImU32 color, const float thick) {
                    if (shape.type == BlueprintShapeType::Line)
                        d->AddLine(iso(shape.startX, shape.startY, z), iso(shape.endX, shape.endY, z), color, thick);
                    else if (shape.type == BlueprintShapeType::Rectangle)
                    {
                        const ImVec2 q[4] = {iso(shape.startX, shape.startY, z), iso(shape.endX, shape.startY, z),
                            iso(shape.endX, shape.endY, z), iso(shape.startX, shape.endY, z)};
                        d->AddPolyline(q, 4, color, ImDrawFlags_Closed, thick);
                    }
                    else
                    {
                        const float start = shape.type == BlueprintShapeType::Circle
                            ? 0.0f : std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                        const float sweep = shape.type == BlueprintShapeType::Circle ? 6.2831853f : shape.sweepAngle;
                        const int seg = std::clamp(static_cast<int>(std::ceil(std::abs(sweep) / 0.16f)), 8, 36);
                        ImVec2 prev = iso(shape.startX + radius * std::cos(start), shape.startY + radius * std::sin(start), z);
                        for (int i = 1; i <= seg; ++i)
                        {
                            const float a = start + sweep * static_cast<float>(i) / static_cast<float>(seg);
                            const ImVec2 cur = iso(shape.startX + radius * std::cos(a), shape.startY + radius * std::sin(a), z);
                            d->AddLine(prev, cur, color, thick); prev = cur;
                        }
                    }
                };
                drawSkin(part.halfDepth, IM_COL32(255, 222, 133, 230), 1.8f);
                drawSkin(-part.halfDepth, IM_COL32(190, 145, 70, 220), 1.6f);
            }
        }
    }

    void DrawPaintPreview(const ImVec2 canvasPosition, const ImVec2 canvasSize)
    {
        if (!EnsurePaint()) return;
        if (blueprintViewA == blueprintViewB) blueprintViewB = (blueprintViewA + 1) % 3;
        const int otherView = blueprintViewA == 0 ? blueprintViewB : (blueprintViewB == 0 ? blueprintViewA : 0);
        if (otherView == 0)
        {
            // Front + Left: two read-only orthographic projections. Editing
            // lives in the top view; choose Top as one of the two views.
            DrawOrthographicPane({canvasPosition.x, canvasPosition.y},
                {canvasSize.x * 0.5f - 4.0f, canvasSize.y}, blueprintViewA);
            DrawOrthographicPane({canvasPosition.x + canvasSize.x * 0.5f + 4.0f, canvasPosition.y},
                {canvasSize.x * 0.5f - 4.0f, canvasSize.y}, blueprintViewB);
            ImGui::GetWindowDrawList()->AddText({canvasPosition.x + 8.0f, canvasPosition.y + canvasSize.y - 20.0f},
                IM_COL32(240, 184, 97, 255), "仅投影只读：请把视图 A 或 B 之一设为“上视图 XY”后继续编辑");
            return;
        }
        const float sideWidth = otherView != 0 ? std::clamp(canvasSize.x * 0.28f, 170.0f, 280.0f) : 0.0f;
        const float mainWidth = otherView != 0 ? canvasSize.x - sideWidth - 8.0f : canvasSize.x;
        paintCanvasPosition = canvasPosition;
        paintCanvasSize = {mainWidth, canvasSize.y};
        const float usableWidth = std::max(120.0f, mainWidth - 30.0f);
        const float usableHeight = std::max(90.0f, canvasSize.y - 46.0f);
        paintWorldScale = std::clamp(std::min(
            usableWidth / (PaintedPartAssembly::kWorldMaxX - PaintedPartAssembly::kWorldMinX),
            usableHeight / (PaintedPartAssembly::kWorldMaxY - PaintedPartAssembly::kWorldMinY)),
            44.0f, 380.0f);
        ImDrawList* drawList = ImGui::GetWindowDrawList();
        DrawCanvasBackdrop(drawList, canvasPosition, canvasSize,
            "蓝图枪械零件 · LIVE JOLT 480 Hz",
            "左键绘制/放点 · 洋红=端点 · 绿框=碰撞箱 · 金圈=当前零件 · 细线=连接");
        const ImVec2 gridMin = PaintToScreen(PaintedPartAssembly::kWorldMinX, PaintedPartAssembly::kWorldMaxY);
        const ImVec2 gridMax = PaintToScreen(PaintedPartAssembly::kWorldMaxX, PaintedPartAssembly::kWorldMinY);
        drawList->AddRect(gridMin, gridMax, IM_COL32(58, 83, 104, 255), 0.0f, 0, 1.0f);

        const std::vector<PaintedGunPart> parts = paint.GetParts();
        const ImU32 palette[] = {
            IM_COL32(92, 196, 255, 150), IM_COL32(255, 158, 92, 150),
            IM_COL32(128, 222, 139, 150), IM_COL32(218, 148, 255, 150),
            IM_COL32(255, 216, 102, 150), IM_COL32(255, 130, 172, 150)};
        struct PartPose { float x = 0, y = 0, angle = 0; bool hasBody = false; };
        std::vector<PartPose> poses;
        poses.reserve(parts.size());
        for (const PaintedGunPart& part : parts)
        {
            PartPose pose;
            (void)paint.GetPartPose(part.id, pose.x, pose.y, pose.angle);
            pose.hasBody = paint.HasPhysicsBody(part.id);
            poses.push_back(pose);
        }

        // Vector blueprint primitives, transformed by live rigid pose.
        const ImU32 strokePalette[] = {
            IM_COL32(100, 205, 255, 255), IM_COL32(255, 170, 105, 255),
            IM_COL32(145, 235, 155, 255), IM_COL32(225, 165, 255, 255),
            IM_COL32(255, 225, 120, 255), IM_COL32(255, 145, 185, 255)};
        for (std::size_t pi = 0; pi < parts.size(); ++pi)
        {
            const PaintedGunPart& part = parts[pi];
            const PartPose& pose = poses[pi];
            const ImU32 stroke = strokePalette[(part.id - 1) % 6];
            const ImU32 fill = palette[(part.id - 1) % 6];
            for (const BlueprintShape& shape : part.shapes)
            {
                const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                if (shape.type == BlueprintShapeType::Line)
                {
                    const ImVec2 a = PaintTransformPoint(part, pose.x, pose.y, pose.angle, shape.startX, shape.startY);
                    const ImVec2 b = PaintTransformPoint(part, pose.x, pose.y, pose.angle, shape.endX, shape.endY);
                    drawList->AddLine(a, b, stroke, 2.4f);
                }
                else if (shape.type == BlueprintShapeType::Rectangle)
                {
                    const ImVec2 quad[4] = {
                        PaintTransformPoint(part, pose.x, pose.y, pose.angle, shape.startX, shape.startY),
                        PaintTransformPoint(part, pose.x, pose.y, pose.angle, shape.endX, shape.startY),
                        PaintTransformPoint(part, pose.x, pose.y, pose.angle, shape.endX, shape.endY),
                        PaintTransformPoint(part, pose.x, pose.y, pose.angle, shape.startX, shape.endY)};
                    drawList->AddConvexPolyFilled(quad, 4, fill);
                    drawList->AddPolyline(quad, 4, stroke, ImDrawFlags_Closed, 2.4f);
                }
                else
                {
                    const float startAngle = shape.type == BlueprintShapeType::Circle
                        ? 0.0f : std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                    const float sweep = shape.type == BlueprintShapeType::Circle
                        ? 6.2831853f : shape.sweepAngle;
                    const int segments = std::clamp(
                        static_cast<int>(std::ceil(std::abs(sweep) / 0.105f)), 8, 72);
                    ImVec2 points[73];
                    for (int i = 0; i <= segments; ++i)
                    {
                        const float t = static_cast<float>(i) / static_cast<float>(segments);
                        const float angle = startAngle + sweep * t;
                        const float wx = shape.startX + radius * std::cos(angle);
                        const float wy = shape.startY + radius * std::sin(angle);
                        points[i] = PaintTransformPoint(part, pose.x, pose.y, pose.angle, wx, wy);
                    }
                    if (shape.type == BlueprintShapeType::Circle)
                    {
                        drawList->AddConvexPolyFilled(points, segments, fill);
                        drawList->AddPolyline(points, segments, stroke, ImDrawFlags_Closed, 2.4f);
                    }
                    else
                    {
                        drawList->AddPolyline(points, segments + 1, stroke, 0, 2.4f);
                    }
                }
            }
            if (part.id == paintActivePart)
            {
                const ImVec2 originScreen = PaintTransformPoint(
                    part, pose.x, pose.y, pose.angle, part.originX, part.originY);
                drawList->AddCircle(originScreen, 10.0f, IM_COL32(255, 211, 92, 220), 20, 1.5f);
                drawList->AddText({originScreen.x + 9.0f, originScreen.y - 23.0f},
                    IM_COL32(255, 228, 142, 255), ("零件#" + std::to_string(part.id)).c_str());
            }
        }

        // User-placed collision boxes, in live rigid transform.
        for (std::size_t pi = 0; pi < parts.size(); ++pi)
        {
            const PaintedGunPart& part = parts[pi];
            const PartPose& pose = poses[pi];
            if (!pose.hasBody) continue;
            for (const PaintCollisionBox& box : part.boxes)
            {
                const float x0 = box.centerX - box.halfWidth;
                const float x1 = box.centerX + box.halfWidth;
                const float y0 = box.centerY - box.halfHeight;
                const float y1 = box.centerY + box.halfHeight;
                const ImVec2 quad[4] = {
                    PaintTransformPoint(part, pose.x, pose.y, pose.angle, x0, y0),
                    PaintTransformPoint(part, pose.x, pose.y, pose.angle, x1, y0),
                    PaintTransformPoint(part, pose.x, pose.y, pose.angle, x1, y1),
                    PaintTransformPoint(part, pose.x, pose.y, pose.angle, x0, y1)};
                const bool selected = part.id == paintActivePart && box.id == paintSelectedBox;
                const ImU32 outline = selected ? IM_COL32(255, 223, 107, 255) : IM_COL32(105, 235, 164, 255);
                drawList->AddConvexPolyFilled(quad, 4, IM_COL32(80, 215, 138, selected ? 48 : 24));
                drawList->AddPolyline(quad, 4, outline, ImDrawFlags_Closed, selected ? 2.5f : 1.6f);
                char boxLabel[48];
                std::snprintf(boxLabel, sizeof(boxLabel), "B%d", box.id);
                drawList->AddText({quad[0].x + 4.0f, quad[0].y - 16.0f}, outline, boxLabel);
            }
        }

        // Connection glyphs between live endpoint world positions.
        for (const PaintedConnection& connection : paint.GetConnections())
        {
            if (!connection.enabled) continue;
            float ax = 0, ay = 0;
            if (!paint.GetEndpointWorld(connection.partA, connection.endpointA, ax, ay)) continue;
            const ImVec2 pa = PaintToScreen(ax, ay);
            if (connection.kind == PaintedConnectionKind::Spring)
            {
                float bx = 0, by = 0;
                if (!paint.GetEndpointWorld(connection.partB, connection.endpointB, bx, by)) continue;
                const ImVec2 pb = PaintToScreen(bx, by);
                const float dx = pb.x - pa.x;
                const float dy = pb.y - pa.y;
                const float length = std::hypot(dx, dy);
                if (length > 1.0f)
                {
                    const float ux = dx / length;
                    const float uy = dy / length;
                    const float amplitude = std::clamp(0.028f * paintWorldScale, 3.5f, 8.0f);
                    constexpr int kSegments = 18;
                    ImVec2 points[kSegments + 1];
                    points[0] = pa;
                    for (int i = 1; i < kSegments; ++i)
                    {
                        const float t = static_cast<float>(i) / static_cast<float>(kSegments);
                        const float wave = std::sin(t * 2.0f * 3.14159265f * 7.0f) * amplitude;
                        points[i] = {pa.x + dx * t - uy * wave, pa.y + dy * t + ux * wave};
                    }
                    points[kSegments] = pb;
                    drawList->AddPolyline(points, kSegments + 1,
                        IM_COL32(255, 169, 82, 255), 0, 2.4f);
                    char label[48];
                    std::snprintf(label, sizeof(label), "S%d k%.0f", connection.id, connection.stiffness);
                    drawList->AddText({(pa.x + pb.x) * 0.5f + 8.0f, (pa.y + pb.y) * 0.5f - 19.0f},
                        IM_COL32(255, 190, 120, 255), label);
                }
            }
            else if (connection.kind == PaintedConnectionKind::RigidLink)
            {
                float bx = 0, by = 0;
                if (!paint.GetEndpointWorld(connection.partB, connection.endpointB, bx, by)) continue;
                const ImVec2 pb = PaintToScreen(bx, by);
                drawList->AddLine(pa, pb, IM_COL32(255, 213, 102, 255), 3.0f);
            }
            else if (connection.partB == 0)
            {
                drawList->AddCircleFilled(pa, 5.5f, IM_COL32(225, 108, 255, 255), 16);
                drawList->AddTriangleFilled(
                    {pa.x - 8.0f, pa.y + 13.0f}, {pa.x + 8.0f, pa.y + 13.0f}, {pa.x, pa.y + 4.0f},
                    IM_COL32(225, 108, 255, 255));
            }
            else
            {
                float bx = 0, by = 0;
                if (!paint.GetEndpointWorld(connection.partB, connection.endpointB, bx, by)) continue;
                const ImVec2 pb = PaintToScreen(bx, by);
                drawList->AddCircle({(pa.x + pb.x) * 0.5f, (pa.y + pb.y) * 0.5f}, 5.0f,
                    IM_COL32(225, 108, 255, 255), 16, 2.0f);
                drawList->AddCircleFilled(pa, 3.0f, IM_COL32(225, 108, 255, 255), 12);
            }
        }

        // Endpoints on top.
        for (std::size_t pi = 0; pi < parts.size(); ++pi)
        {
            const PaintedGunPart& part = parts[pi];
            for (const PaintEndpoint& endpoint : part.endpoints)
            {
                const ImVec2 point = PaintTransformPoint(
                    part, poses[pi].x, poses[pi].y, poses[pi].angle, endpoint.x, endpoint.y);
                const bool isA = paintPendingPartA == part.id && paintPendingEndpointA == endpoint.id;
                const bool isB = paintPendingPartB == part.id && paintPendingEndpointB == endpoint.id;
                const ImU32 color = isA ? IM_COL32(255, 229, 102, 255)
                    : isB ? IM_COL32(128, 255, 181, 255) : IM_COL32(255, 111, 236, 255);
                drawList->AddCircleFilled(point, 6.5f, color, 20);
                drawList->AddCircle(point, 8.5f, IM_COL32(28, 18, 36, 255), 20, 2.0f);
                if (isA || isB)
                {
                    drawList->AddText({point.x + 9.0f, point.y - 18.0f}, color, isA ? "A" : "B");
                }
                if (part.id == paintActivePart)
                {
                    char label[24];
                    std::snprintf(label, sizeof(label), "e%d", endpoint.id);
                    drawList->AddText({point.x + 8.0f, point.y + 2.0f}, IM_COL32(240, 196, 235, 230), label);
                }
            }
        }

        ImGuiIO& io = ImGui::GetIO();
        const bool inside = io.MousePos.x >= canvasPosition.x && io.MousePos.x <= canvasPosition.x + canvasSize.x
            && io.MousePos.y >= canvasPosition.y && io.MousePos.y <= canvasPosition.y + canvasSize.y;
        float mouseX = 0.0f, mouseY = 0.0f;
        PaintScreenToWorld(io.MousePos, mouseX, mouseY);
        const bool insideGrid = inside && mouseX >= PaintedPartAssembly::kWorldMinX
            && mouseX <= PaintedPartAssembly::kWorldMaxX
            && mouseY >= PaintedPartAssembly::kWorldMinY
            && mouseY <= PaintedPartAssembly::kWorldMaxY;
        if (inside)
        {
            // Move glyph, eraser footprint, then crosshair for drag-based blueprint/box tools.
            if (paintTool == PaintTool::Move)
            {
                const ImVec2 p = io.MousePos;
                const ImU32 color = IM_COL32(255, 215, 110, 230);
                drawList->AddLine({p.x - 9.0f, p.y}, {p.x + 9.0f, p.y}, color, 1.4f);
                drawList->AddLine({p.x, p.y - 9.0f}, {p.x, p.y + 9.0f}, color, 1.4f);
                drawList->AddTriangleFilled({p.x + 9.0f, p.y - 4.0f}, {p.x + 9.0f, p.y + 4.0f}, {p.x + 14.0f, p.y}, color);
                drawList->AddTriangleFilled({p.x - 9.0f, p.y - 4.0f}, {p.x - 9.0f, p.y + 4.0f}, {p.x - 14.0f, p.y}, color);
                drawList->AddText({p.x + 12.0f, p.y + 8.0f}, color, "拖件");
            }
            else if (paintTool == PaintTool::Erase)
            {
                drawList->AddCircleFilled(io.MousePos, 12.0f, IM_COL32(255, 130, 120, 32), 24);
                drawList->AddCircle(io.MousePos, 12.0f, IM_COL32(255, 145, 130, 235), 24, 1.6f);
            }
            else if (!paintBoxDragging && !blueprintShapeDragging
                && (paintTool == PaintTool::CollisionBox || paintTool == PaintTool::Line
                    || paintTool == PaintTool::Rectangle || paintTool == PaintTool::Circle
                    || paintTool == PaintTool::Arc))
            {
                const ImVec2 p = io.MousePos;
                const ImU32 color = paintTool == PaintTool::CollisionBox
                    ? IM_COL32(105, 235, 164, 220) : IM_COL32(130, 215, 255, 220);
                drawList->AddLine({p.x - 6, p.y}, {p.x + 6, p.y}, color, 1.2f);
                drawList->AddLine({p.x, p.y - 6}, {p.x, p.y + 6}, color, 1.2f);
            }
        }

        if (inside)
        {
            // Clicking an existing endpoint always selects it for connection.
            if (ImGui::IsMouseClicked(0))
            {
                int hitPart = 0;
                int hitEndpoint = 0;
                float best = 13.0f;
                for (std::size_t pi = 0; pi < parts.size(); ++pi)
                {
                    for (const PaintEndpoint& endpoint : parts[pi].endpoints)
                    {
                        const ImVec2 p = PaintTransformPoint(
                            parts[pi], poses[pi].x, poses[pi].y, poses[pi].angle, endpoint.x, endpoint.y);
                        const float distance = std::hypot(io.MousePos.x - p.x, io.MousePos.y - p.y);
                        if (distance < best)
                        {
                            best = distance;
                            hitPart = parts[pi].id;
                            hitEndpoint = endpoint.id;
                        }
                    }
                }
                if (hitEndpoint != 0 && paintTool != PaintTool::Move && paintTool != PaintTool::Erase)
                {
                    PaintSelectEndpoint(hitPart, hitEndpoint);
                }
                else if (paint.IsRunning())
                {
                    paintNotice = "求解正在运行：请先点“暂停求解”，再拉蓝图图元/添加端点/拖出碰撞箱。";
                }
                else if (paintActivePart == 0)
                {
                    paintNotice = "先新建或选择一个蓝图零件。";
                }
                else if (insideGrid && paintTool == PaintTool::Endpoint)
                {
                    const int id = paint.AddEndpoint(paintActivePart, mouseX, mouseY);
                    if (id != 0)
                    {
                        if (paintPendingEndpointA == 0) { paintPendingPartA = paintActivePart; paintPendingEndpointA = id; }
                        else { paintPendingPartB = paintActivePart; paintPendingEndpointB = id; }
                        paintNotice = "已在零件 #" + std::to_string(paintActivePart) + " 的 ("
                            + std::to_string(mouseX) + ", " + std::to_string(mouseY)
                            + ") 添加端点 #" + std::to_string(id) + "；已选为连接端点。";
                    }
                }
                else if (insideGrid && paintTool == PaintTool::CollisionBox)
                {
                    paintBoxDragging = true;
                    paintBoxStartScreen = io.MousePos;
                }
                else if (insideGrid && paintTool == PaintTool::Move)
                {
                    int moveHitPart = 0;
                    if (paintActivePart != 0
                        && paint.HitTestPart(paintActivePart, mouseX, mouseY, 0.012f))
                    {
                        moveHitPart = paintActivePart;
                    }
                    else
                    {
                        const std::vector<PaintedGunPart> moveParts = paint.GetParts();
                        for (auto it = moveParts.rbegin(); it != moveParts.rend(); ++it)
                        {
                            if (paint.HitTestPart(it->id, mouseX, mouseY, 0.012f))
                            {
                                moveHitPart = it->id;
                                break;
                            }
                        }
                    }
                    if (moveHitPart != 0)
                    {
                        paintActivePart = moveHitPart;
                        paintSelectedBox = 0;
                        partDragging = true;
                        partDragPartId = moveHitPart;
                        partDragLastWorldX = mouseX;
                        partDragLastWorldY = mouseY;
                        paintNotice = "正在拖动蓝图零件 #" + std::to_string(moveHitPart)
                            + "：蓝图图元、碰撞箱、端点整体平移；刚性连杆长度跟随，弹簧 L0 保持不变。";
                    }
                    else
                    {
                        paintNotice = "拖动：请点击某个零件的蓝图轮廓或碰撞箱内部；运行中请先暂停求解。";
                    }
                }
                else if (insideGrid && paintTool != PaintTool::Erase)
                {
                    blueprintShapeDragging = true;
                    blueprintDragTool = paintTool;
                    blueprintShapeStartScreen = io.MousePos;
                }
            }
        }

        // Blueprint vector eraser: swipe/click on the active part's outlines to
        // remove touched Line/Rectangle/Circle/Arc primitives. Collision boxes,
        // endpoints and connections are untouched.
        if (inside && paintTool == PaintTool::Erase && !paint.IsRunning()
            && ImGui::IsMouseDown(0) && paintActivePart != 0)
        {
            const std::vector<PaintedGunPart> eraseParts = paint.GetParts();
            const PaintedGunPart* erasePart = nullptr;
            for (const PaintedGunPart& part : eraseParts)
            {
                if (part.id == paintActivePart) erasePart = &part;
            }
            if (erasePart != nullptr && !erasePart->shapes.empty())
            {
                float poseX = 0, poseY = 0, poseAngle = 0;
                (void)paint.GetPartPose(erasePart->id, poseX, poseY, poseAngle);
                auto pointSegmentDistance = [](const ImVec2 p, const ImVec2 a, const ImVec2 b) {
                    const float dx = b.x - a.x, dy = b.y - a.y;
                    const float len2 = dx * dx + dy * dy;
                    const float t = len2 > 0.0001f
                        ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / len2, 0.0f, 1.0f)
                        : 0.0f;
                    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
                };
                auto hitsOutline = [&](const BlueprintShape& shape) {
                    auto screenPoint = [&](const float wx, const float wy) {
                        return PaintTransformPoint(*erasePart, poseX, poseY, poseAngle, wx, wy);
                    };
                    if (shape.type == BlueprintShapeType::Line)
                    {
                        return pointSegmentDistance(io.MousePos,
                            screenPoint(shape.startX, shape.startY),
                            screenPoint(shape.endX, shape.endY)) <= 12.0f;
                    }
                    if (shape.type == BlueprintShapeType::Rectangle)
                    {
                        const ImVec2 a = screenPoint(shape.startX, shape.startY);
                        const ImVec2 b = screenPoint(shape.endX, shape.startY);
                        const ImVec2 c = screenPoint(shape.endX, shape.endY);
                        const ImVec2 d = screenPoint(shape.startX, shape.endY);
                        return pointSegmentDistance(io.MousePos, a, b) <= 12.0f
                            || pointSegmentDistance(io.MousePos, b, c) <= 12.0f
                            || pointSegmentDistance(io.MousePos, c, d) <= 12.0f
                            || pointSegmentDistance(io.MousePos, d, a) <= 12.0f;
                    }
                    const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                    const float startAngle = shape.type == BlueprintShapeType::Circle
                        ? 0.0f : std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                    const float sweep = shape.type == BlueprintShapeType::Circle
                        ? 6.2831853f : shape.sweepAngle;
                    const int segments = std::clamp(
                        static_cast<int>(std::ceil(std::abs(sweep) / 0.11f)), 8, 64);
                    ImVec2 previous = screenPoint(shape.startX + radius * std::cos(startAngle),
                        shape.startY + radius * std::sin(startAngle));
                    for (int i = 1; i <= segments; ++i)
                    {
                        const float angle = startAngle + sweep * static_cast<float>(i) / static_cast<float>(segments);
                        const ImVec2 current = screenPoint(shape.startX + radius * std::cos(angle),
                            shape.startY + radius * std::sin(angle));
                        if (pointSegmentDistance(io.MousePos, previous, current) <= 12.0f) return true;
                        previous = current;
                    }
                    return false;
                };
                int removedCount = 0;
                for (const BlueprintShape& shape : erasePart->shapes)
                {
                    if (hitsOutline(shape) && paint.RemoveBlueprintShape(erasePart->id, shape.id))
                    {
                        ++removedCount;
                    }
                }
                if (removedCount > 0)
                {
                    paintNotice = "橡皮已擦除零件 #" + std::to_string(erasePart->id) + " 的 "
                        + std::to_string(removedCount) + " 个蓝图图元；碰撞箱/端点/连接保持不变。";
                }
            }
        }

        if (partDragging)
        {
            if (!ImGui::IsMouseDown(0))
            {
                partDragging = false;
                paintNotice = "已移动蓝图零件 #" + std::to_string(partDragPartId)
                    + "：轮廓/碰撞箱/端点整体平移，连接已跟随。";
                partDragPartId = 0;
            }
            else if (partDragPartId != 0)
            {
                const float targetX = std::clamp(mouseX, PaintedPartAssembly::kWorldMinX, PaintedPartAssembly::kWorldMaxX);
                const float targetY = std::clamp(mouseY, PaintedPartAssembly::kWorldMinY, PaintedPartAssembly::kWorldMaxY);
                const float deltaX = targetX - partDragLastWorldX;
                const float deltaY = targetY - partDragLastWorldY;
                if (std::abs(deltaX) > 1.0e-5f || std::abs(deltaY) > 1.0e-5f)
                {
                    if (paint.MovePart(partDragPartId, deltaX, deltaY))
                    {
                        partDragLastWorldX = targetX;
                        partDragLastWorldY = targetY;
                        paintNotice = "拖动蓝图零件 #" + std::to_string(partDragPartId)
                            + " 到 (" + std::to_string(targetX) + ", " + std::to_string(targetY)
                            + ")，图元/碰撞箱/端点/连接同步跟随。";
                    }
                    else
                    {
                        paintNotice = "拖动零件失败：移动后几何无效。";
                        partDragging = false;
                    }
                }
            }
        }

        if (blueprintShapeDragging)
        {
            float startX = 0, startY = 0;
            PaintScreenToWorld(blueprintShapeStartScreen, startX, startY);
            startX = std::clamp(startX, PaintedPartAssembly::kWorldMinX, PaintedPartAssembly::kWorldMaxX);
            startY = std::clamp(startY, PaintedPartAssembly::kWorldMinY, PaintedPartAssembly::kWorldMaxY);
            const float endX = std::clamp(mouseX, PaintedPartAssembly::kWorldMinX, PaintedPartAssembly::kWorldMaxX);
            const float endY = std::clamp(mouseY, PaintedPartAssembly::kWorldMinY, PaintedPartAssembly::kWorldMaxY);
            const ImVec2 p0 = PaintToScreen(startX, startY);
            const ImVec2 p1 = PaintToScreen(endX, endY);
            const ImU32 previewColor = IM_COL32(130, 220, 255, 255);
            const float radius = std::hypot(endX - startX, endY - startY);
            if (blueprintDragTool == PaintTool::Line)
            {
                drawList->AddLine(p0, p1, previewColor, 2.4f);
            }
            else if (blueprintDragTool == PaintTool::Rectangle)
            {
                drawList->AddRect(p0, p1, previewColor, 0.0f, 0, 2.0f);
                drawList->AddRectFilled(p0, p1, IM_COL32(90, 190, 255, 34));
            }
            else if (blueprintDragTool == PaintTool::Circle)
            {
                drawList->AddCircle(p0, radius * paintWorldScale, previewColor, 40, 2.0f);
                drawList->AddCircleFilled(p0, radius * paintWorldScale, IM_COL32(90, 190, 255, 30), 40);
                drawList->AddLine(p0, p1, IM_COL32(130, 220, 255, 140), 1.0f);
            }
            else if (blueprintDragTool == PaintTool::Arc)
            {
                const float startAngle = std::atan2(endY - startY, endX - startX);
                const float sweep = blueprintArcSweepDegrees * 3.14159265f / 180.0f;
                ImVec2 points[49];
                const int segments = 40;
                for (int i = 0; i <= segments; ++i)
                {
                    const float t = static_cast<float>(i) / static_cast<float>(segments);
                    const float angle = startAngle + sweep * t;
                    points[i] = PaintToScreen(startX + radius * std::cos(angle), startY + radius * std::sin(angle));
                }
                drawList->AddPolyline(points, segments + 1, previewColor, 0, 2.2f);
                drawList->AddLine(p0, p1, IM_COL32(130, 220, 255, 140), 1.0f);
            }
            if (!ImGui::IsMouseDown(0))
            {
                int id = 0;
                const char* createdName = "蓝图图元";
                if (blueprintDragTool == PaintTool::Line)
                {
                    id = paint.AddBlueprintLine(paintActivePart, startX, startY, endX, endY);
                    createdName = "直线";
                }
                else if (blueprintDragTool == PaintTool::Rectangle)
                {
                    id = paint.AddBlueprintRectangle(paintActivePart, startX, startY, endX, endY);
                    createdName = "矩形";
                }
                else if (blueprintDragTool == PaintTool::Circle)
                {
                    id = paint.AddBlueprintCircle(paintActivePart, startX, startY, radius);
                    createdName = "圆";
                }
                else if (blueprintDragTool == PaintTool::Arc)
                {
                    const float startAngle = std::atan2(endY - startY, endX - startX);
                    const float sweep = blueprintArcSweepDegrees * 3.14159265f / 180.0f;
                    id = paint.AddBlueprintArc(paintActivePart, startX, startY, radius, startAngle, sweep);
                    createdName = "圆弧";
                }
                if (id != 0)
                {
                    paintNotice = "已在蓝图零件 #" + std::to_string(paintActivePart) + " 创建"
                        + createdName + " #" + std::to_string(id) + "；几何包围盒中心即刚体质心。";
                }
                else
                {
                    paintNotice = "蓝图图元太小或参数无效：请拖出更长直线/更大矩形/半径，圆弧角度不能为 0。";
                }
                blueprintShapeDragging = false;
            }
        }

        if (paintBoxDragging)
        {
            float startX = 0, startY = 0;
            PaintScreenToWorld(paintBoxStartScreen, startX, startY);
            const float endX = std::clamp(mouseX, PaintedPartAssembly::kWorldMinX, PaintedPartAssembly::kWorldMaxX);
            const float endY = std::clamp(mouseY, PaintedPartAssembly::kWorldMinY, PaintedPartAssembly::kWorldMaxY);
            const ImVec2 p0 = PaintToScreen(startX, startY);
            const ImVec2 p1 = PaintToScreen(endX, endY);
            drawList->AddRect(p0, p1, IM_COL32(105, 235, 164, 255), 0.0f, 0, 1.8f);
            drawList->AddRectFilled(p0, p1, IM_COL32(80, 215, 138, 55));
            if (!ImGui::IsMouseDown(0))
            {
                float hw = std::abs(endX - startX) * 0.5f;
                float hh = std::abs(endY - startY) * 0.5f;
                float cx = (startX + endX) * 0.5f;
                float cy = (startY + endY) * 0.5f;
                if (hw < 0.012f || hh < 0.012f)
                {
                    hw = 0.12f;
                    hh = 0.07f;
                    cx = startX;
                    cy = startY;
                }
                const int boxId = paint.AddCollisionBox(paintActivePart, cx, cy, hw, hh);
                if (boxId != 0)
                {
                    paintSelectedBox = boxId;
                    paintNotice = "已在零件 #" + std::to_string(paintActivePart)
                        + " 添加碰撞箱 #" + std::to_string(boxId) + "；现在它成为真实 Jolt 碰撞体。可在左侧改位置/尺寸。";
                }
                paintBoxDragging = false;
            }
        }

        if (paint.IsRunning())
        {
            paint.Advance(static_cast<double>(io.DeltaTime));
            drawList->AddText({canvasPosition.x + 14.0f, canvasPosition.y + canvasSize.y - 21.0f},
                IM_COL32(111, 221, 163, 255), "● 手绘零件物理解算运行中 · Jolt 480 Hz");
        }
        else
        {
            drawList->AddText({canvasPosition.x + 14.0f, canvasPosition.y + canvasSize.y - 21.0f},
                IM_COL32(240, 184, 97, 255), "Ⅱ 已暂停：左侧选工具，在画布上绘制轮廓/加端点/加碰撞箱");
        }
        if (otherView != 0)
        {
            if (blueprint3DPreview)
                DrawBlueprintIsometricPane({canvasPosition.x + canvasSize.x - sideWidth, canvasPosition.y},
                    {sideWidth, canvasSize.y});
            else
                DrawOrthographicPane({canvasPosition.x + canvasSize.x - sideWidth, canvasPosition.y},
                    {sideWidth, canvasSize.y}, otherView);
        }
    }

    void DrawPaintControls()
    {
        if (!EnsurePaint()) return;
        const bool running = paint.IsRunning();
        if (ImGui::Button(running ? "Ⅱ 暂停求解" : "▶ 运行求解", {112.0f, 28.0f}))
        {
            paint.SetRunning(!running);
            paintNotice = !running
                ? "手绘零件物理解算开始：碰撞箱是真实 Jolt 复合碰撞体，端点约束/重力同时求解。"
                : "已暂停；当前刚体姿态保留，可手绘/加端点/加碰撞箱。";
        }
        ImGui::SameLine();
        if (ImGui::Button("重置零件姿态", {112.0f, 28.0f}))
        {
            paint.Reset();
            paintNotice = "所有手绘零件已回到绘制时的位置/角度，速度与时间清零并暂停。";
        }
        ImGui::SameLine();
        if (ImGui::Checkbox("重力", &paintGravityEnabled))
        {
            paint.SetGravityScale(paintGravityEnabled ? paintGravityScale : 0.0f);
        }
        ImGui::SameLine();
        ImGui::PushItemWidth(110.0f);
        if (ImGui::DragFloat("g 倍率", &paintGravityScale, 0.05f, 0.0f, 4.0f, "%.2f"))
        {
            paint.SetGravityScale(paintGravityEnabled ? paintGravityScale : 0.0f);
        }
        ImGui::PopItemWidth();
        ImGui::SameLine();
        ImGui::Text("t %.3f s  约束误差 max %.5f  %s",
            static_cast<double>(paint.GetTimeSeconds()),
            static_cast<double>(paint.GetMaxConstraintError()),
            running ? "RUNNING" : "PAUSED");
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f},
            "端点连接 · 在画布依次点端点 A、B（或点左侧端点列表）");
        ImGui::Text("A: %s", PaintEndpointLabel(paintPendingPartA, paintPendingEndpointA).c_str());
        ImGui::SameLine();
        ImGui::Text("   B: %s", PaintEndpointLabel(paintPendingPartB, paintPendingEndpointB).c_str());
        const bool hasA = paintPendingPartA != 0 && paintPendingEndpointA != 0;
        const bool hasB = paintPendingPartB != 0 && paintPendingEndpointB != 0;
        if (!hasA) ImGui::BeginDisabled();
        if (ImGui::Button("A 固定到机架（销）", {158.0f, 26.0f}))
        {
            const int id = paint.ConnectHinge(paintPendingPartA, paintPendingEndpointA, 0, 0);
            paintNotice = id != 0
                ? "已把端点 A 铰接到固定机架：手绘零件可绕此端点转动（铰链 #" + std::to_string(id) + "）。"
                : "机架铰接失败：请确认端点所属零件已有碰撞箱。";
            if (id != 0) paintPendingPartA = paintPendingEndpointA = 0;
        }
        if (!hasA) ImGui::EndDisabled();
        ImGui::SameLine();
        if (!(hasA && hasB)) ImGui::BeginDisabled();
        if (ImGui::Button("A ↔ B 铰接", {128.0f, 26.0f}))
        {
            const int id = paint.ConnectHinge(paintPendingPartA, paintPendingEndpointA,
                paintPendingPartB, paintPendingEndpointB);
            paintNotice = id != 0
                ? "已用铰链连接 A 与 B（# " + std::to_string(id) + "）：两个手绘刚体共享该转轴。"
                : "铰接失败：两端点需属于不同刚体且都有碰撞箱；建议放在相同位置。";
            if (id != 0) paintPendingPartA = paintPendingEndpointA = paintPendingPartB = paintPendingEndpointB = 0;
        }
        ImGui::SameLine();
        if (ImGui::Button("A ↔ B 刚性连杆", {150.0f, 26.0f}))
        {
            const int id = paint.ConnectRigidLink(paintPendingPartA, paintPendingEndpointA,
                paintPendingPartB, paintPendingEndpointB);
            paintNotice = id != 0
                ? "已用刚性 DistanceConstraint 连接 A 与 B（# " + std::to_string(id) + "）：长度固定为当前端点距离。"
                : "刚性连杆创建失败：两端点需属于不同手绘刚体且距离 > 0.02。";
            if (id != 0) paintPendingPartA = paintPendingEndpointA = paintPendingPartB = paintPendingEndpointB = 0;
        }
        ImGui::SameLine();
        if (ImGui::Button("A ↔ B 弹簧", {122.0f, 26.0f}))
        {
            const int id = paint.ConnectSpring(paintPendingPartA, paintPendingEndpointA,
                paintPendingPartB, paintPendingEndpointB);
            paintNotice = id != 0
                ? "已创建弹簧 #" + std::to_string(id) + "：轴向 k(L-L0)+c·v_rel 真实施力；可在连接列表改 L0/刚度/阻尼。"
                : "弹簧创建失败：两端点需属于不同手绘零件（可把一端放在固定机架零件上）。";
            if (id != 0) paintPendingPartA = paintPendingEndpointA = paintPendingPartB = paintPendingEndpointB = 0;
        }
        if (!(hasA && hasB)) ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::SmallButton("清除 A/B"))
        {
            paintPendingPartA = paintPendingEndpointA = paintPendingPartB = paintPendingEndpointB = 0;
            paintNotice = "已清除选中的连接端点 A/B。";
        }
        ImGui::TextDisabled("铰接=共点转轴（销）；机架销=把端点固定到静态世界；刚性连杆=固定距离，只传拉压；弹簧=轴向压缩/拉伸力。");
        const std::vector<PaintedConnection> connectionsBefore = paint.GetConnections();
        ImGui::Separator();
        ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "已创建连接（勾选=参与求解，可停用/删除）");
        ImGui::BeginChild("paint_connections_scroll", {0.0f, 88.0f}, true);
        if (connectionsBefore.empty())
        {
            ImGui::TextDisabled("还没有连接：在左侧给手绘零件加端点，然后回这里选 A/B 建立铰接或刚性连杆。");
        }
        for (const PaintedConnection& connection : connectionsBefore)
        {
            ImGui::PushID(connection.id);
            bool enabled = connection.enabled;
            if (ImGui::Checkbox("##enabled", &enabled))
            {
                (void)paint.SetConnectionEnabled(connection.id, enabled);
                paintNotice = "连接 #" + std::to_string(connection.id)
                    + (enabled ? " 已启用并加入 Jolt 求解。" : " 已停用：保留但不施加约束。");
                ImGui::PopID();
                break;
            }
            ImGui::SameLine();
            const char* kindText = connection.kind == PaintedConnectionKind::RigidLink
                ? "刚性连杆" : connection.kind == PaintedConnectionKind::Spring
                    ? "弹簧" : (connection.partB == 0 ? "机架铰链" : "两体铰链");
            ImGui::Text("#%d %s · %s", connection.id, kindText,
                connection.kind != PaintedConnectionKind::Hinge
                    ? ("零件#" + std::to_string(connection.partA) + "端点#" + std::to_string(connection.endpointA)
                        + " ↔ 零件#" + std::to_string(connection.partB) + "端点#" + std::to_string(connection.endpointB)
                        + (connection.kind == PaintedConnectionKind::Spring ? "" : "  L=" + std::to_string(connection.restLength))).c_str()
                    : PaintEndpointLabel(connection.partA, connection.endpointA).c_str());
            if (connection.kind == PaintedConnectionKind::Spring)
            {
                ImGui::SameLine();
                ImGui::PushItemWidth(92.0f);
                float rest = connection.restLength;
                float stiffness = connection.stiffness;
                float damping = connection.damping;
                bool springChanged = false;
                springChanged |= ImGui::DragFloat("L0##spring", &rest, 0.002f, 0.005f, 2.0f, "%.3f");
                ImGui::SameLine();
                springChanged |= ImGui::DragFloat("k N/m##spring", &stiffness, 2.0f, 0.0f, 5000.0f, "%.0f");
                ImGui::SameLine();
                springChanged |= ImGui::DragFloat("c##spring", &damping, 0.1f, 0.0f, 200.0f, "%.1f");
                ImGui::PopItemWidth();
                if (springChanged)
                {
                    (void)paint.UpdateSpring(connection.id, rest, stiffness, damping);
                    paintNotice = "弹簧 #" + std::to_string(connection.id) + " 已更新：L0="
                        + std::to_string(rest) + " k=" + std::to_string(stiffness)
                        + " c=" + std::to_string(damping) + "，下一步求解立即生效。";
                    ImGui::PopID();
                    break;
                }
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("删连接"))
            {
                (void)paint.RemoveConnection(connection.id);
                paintNotice = "已删除连接 #" + std::to_string(connection.id) + " 并重建求解。";
                ImGui::PopID();
                break;
            }
            if (connection.kind == PaintedConnectionKind::Hinge && connection.partB != 0)
            {
                ImGui::SameLine();
                ImGui::TextDisabled("↔ %s", PaintEndpointLabel(connection.partB, connection.endpointB).c_str());
            }
            ImGui::PopID();
        }
        ImGui::EndChild();
        ImGui::Separator();
        ImGui::TextColored({1.0f, 0.78f, 0.36f, 1.0f}, "从当前蓝图零件直接烘焙扳机行为包（物理解算）");
        ImGui::TextDisabled("当前选中零件即扳机：需要“机架铰链”作枢轴 + 启用的回位弹簧；离枢轴最远的端点作为指尖按压点。");
        ImGui::PushItemWidth(130.0f);
        ImGui::DragFloat("扣压角°", &blueprintTriggerPullDegrees, 1.0f, 5.0f, 80.0f, "%.0f");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("扳机从静止到扣到底的总旋转行程；默认20°。不是Break角，Break由下面的进度决定。");
        ImGui::SameLine();
        ImGui::DragFloat("Break进度", &blueprintTriggerBreakProgress, 0.005f, 0.06f, 0.94f, "%.2f");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("释放击锤发生在总行程的百分比；默认0.35=走到7°(20°×35%)时Break。");
        ImGui::SameLine();
        ImGui::DragFloat("指尖力 N", &blueprintTriggerFingerForce, 0.5f, 1.0f, 100.0f, "%.1f");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("烘焙时施加在离枢轴最远端点的切向力；不足会自动按2/4/8/16/32倍重试。");
        ImGui::PopItemWidth();
        auto bakeCanvasTrigger = [&](const bool applyToPrototype) {
            if (paint.IsRunning())
            {
                blueprintTriggerNotice = "请先暂停并“重置零件姿态”，让扳机处于静止设计姿态后再烘焙。";
                return;
            }
            if (paintActivePart == 0)
            {
                blueprintTriggerNotice = "请先选择一个蓝图零件作为扳机片。";
                return;
            }
            TriggerDesign profile = MakeBlueprintTriggerDesign();
            std::string bakeError;
            std::optional<TriggerBehaviorPackage> baked;
            float usedFingerForce = blueprintTriggerFingerForce;
            for (const float multiplier : {1.0f, 2.0f, 4.0f, 8.0f, 16.0f, 32.0f})
            {
                usedFingerForce = blueprintTriggerFingerForce * multiplier;
                baked = BakeBlueprintTriggerBehaviorFromAssembly(paint, paintActivePart, 0,
                    blueprintTriggerPullDegrees * 3.14159265f / 180.0f,
                    blueprintTriggerBreakProgress, usedFingerForce, &profile, &bakeError);
                if (baked) break;
            }
            if (!baked)
            {
                blueprintTriggerNotice = "蓝图扳机烘焙失败：" + bakeError;
                return;
            }
            triggerDesign = profile;
            triggerPackage = std::move(*baked);
            triggerDirty = false;
            lastBakeOk = true;
            lastBakeMessage = "蓝图扳机物理烘焙成功 · " + HexHash(triggerPackage->designHash)
                + " · " + std::to_string(triggerPackage->frames.size()) + " 帧";
            blueprintTriggerNotice = "烘焙成功：零件 #" + std::to_string(paintActivePart)
                + " → " + std::to_string(triggerPackage->frames.size()) + " 帧，"
                + std::to_string(triggerPackage->durationSeconds) + " s，"
                + std::to_string(triggerPackage->events.size()) + " 个事件，实际指尖力 "
                + std::to_string(usedFingerForce) + " N。"
                + (applyToPrototype ? " 正在替换原型扳机。" : " 可在“扳机”页预览/导出，或点右侧按钮替换原型。");
            if (applyToPrototype) pendingBlueprintCommand = PackageStudioCommand::ApplyTriggerPackage;
        };
        if (ImGui::Button("烘焙蓝图扳机包", {160.0f, 26.0f})) bakeCanvasTrigger(false);
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, {0.15f, 0.42f, 0.29f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, {0.20f, 0.56f, 0.38f, 1.0f});
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, {0.25f, 0.64f, 0.44f, 1.0f});
        if (ImGui::Button("烘焙并替换原型扳机", {190.0f, 26.0f})) bakeCanvasTrigger(true);
        ImGui::PopStyleColor(3);
        if (!blueprintTriggerNotice.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored({0.95f, 0.80f, 0.45f, 1.0f}, "%s", blueprintTriggerNotice.c_str());
            ImGui::PopTextWrapPos();
        }
        if (!exportMessage.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored(exportOk ? ImVec4{0.55f, 0.86f, 0.64f, 1.0f}
                                        : ImVec4{1.0f, 0.55f, 0.42f, 1.0f},
                "%s", exportMessage.c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::Separator();
        ImGui::TextColored({1.0f, 0.78f, 0.36f, 1.0f}, "从当前蓝图零件直接烘焙击锤行为包（物理解算）");
        ImGui::TextDisabled("当前选中零件即击锤片：需要机架铰链作枢轴；离枢轴最远的端点作为击锤头/撞击点。");
        ImGui::PushItemWidth(105.0f);
        ImGui::DragFloat("击锤弹簧刚度 N·m/rad", &blueprintHammerStiffness, 0.1f, 0.2f, 30.0f, "%.2f");
        ImGui::SameLine();
        ImGui::DragFloat("阻尼", &blueprintHammerDamping, 0.02f, 0.0f, 5.0f, "%.2f");
        ImGui::SameLine();
        ImGui::DragFloat("待击行程°", &blueprintHammerSweepDegrees, 1.0f, 12.0f, 178.0f, "%.0f");
        ImGui::DragFloat("保持 s", &blueprintHammerHoldSeconds, 0.01f, 0.0f, 1.0f, "%.2f");
        ImGui::SameLine();
        ImGui::DragFloat("稳定 s", &blueprintHammerSettleSeconds, 0.01f, 0.0f, 2.0f, "%.2f");
        ImGui::PopItemWidth();
        auto bakeCanvasHammer = [&](const bool applyToPrototype) {
            if (paint.IsRunning())
            {
                blueprintHammerNotice = "请先暂停并“重置零件姿态”，让击锤处于静止设计姿态后再烘焙。";
                return;
            }
            if (paintActivePart == 0)
            {
                blueprintHammerNotice = "请先选择一个蓝图零件作为击锤片。";
                return;
            }
            HammerDesign profile = hammerDesign;
            std::string bakeError;
            auto baked = BakeBlueprintHammerBehaviorFromAssembly(paint, paintActivePart,
                blueprintHammerStiffness, blueprintHammerDamping,
                blueprintHammerSweepDegrees * 3.14159265f / 180.0f,
                blueprintHammerHoldSeconds, blueprintHammerSettleSeconds, &profile, &bakeError);
            if (!baked)
            {
                blueprintHammerNotice = "蓝图击锤烘焙失败：" + bakeError;
                return;
            }
            hammerDesign = profile;
            hammerPackage = std::move(*baked);
            hammerDirty = false;
            lastBakeOk = true;
            lastBakeMessage = "蓝图击锤物理烘焙成功 · " + HexHash(hammerPackage->designHash)
                + " · " + std::to_string(hammerPackage->frames.size()) + " 帧";
            blueprintHammerNotice = "击锤烘焙成功：零件 #" + std::to_string(paintActivePart)
                + " → " + std::to_string(hammerPackage->frames.size()) + " 帧，"
                + std::to_string(hammerPackage->durationSeconds) + " s。"
                + (applyToPrototype ? " 正在替换原型击锤。" : " 可到“击锤”页预览。");
            if (applyToPrototype) pendingBlueprintCommand = PackageStudioCommand::ApplyHammerPackage;
        };
        if (ImGui::Button("烘焙蓝图击锤包", {160.0f, 26.0f})) bakeCanvasHammer(false);
        ImGui::SameLine();
        if (ImGui::Button("烘焙并替换原型击锤", {190.0f, 26.0f})) bakeCanvasHammer(true);
        if (!blueprintHammerNotice.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored({0.95f, 0.80f, 0.45f, 1.0f}, "%s", blueprintHammerNotice.c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("%s", paintNotice.c_str());
        ImGui::PopTextWrapPos();
    }

    void DrawPreview(const ImVec2 canvasPosition, const ImVec2 canvasSize)
    {
        if (kind == Kind::Linkage)
        {
            DrawPaintPreview(canvasPosition, canvasSize);
            return;
        }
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

            if (package.usesBlueprintShape)
            {
                const float delta = pose->angle - package.design.restAngle;
                const float cosine = std::cos(delta);
                const float sine = std::sin(delta);
                auto authoredToWorld = [&](const float x, const float y) {
                    const float dx = x - package.blueprintPivotX;
                    const float dy = y - package.blueprintPivotY;
                    return ImVec2{package.blueprintPivotX + cosine * dx - sine * dy,
                        package.blueprintPivotY + sine * dx + cosine * dy};
                };
                const CollisionBox pinProbe = MakeHammerFiringPinProbe(package.design);
                bool pinContact = false;
                for (const PaintCollisionBox& authored : package.blueprintBoxes)
                {
                    const ImVec2 center = authoredToWorld(authored.centerX, authored.centerY);
                    CollisionBox posed{};
                    posed.centerX = center.x; posed.centerY = center.y;
                    posed.halfX = authored.halfWidth; posed.halfY = authored.halfHeight;
                    posed.halfZ = package.design.halfDepth; posed.rotationZ = delta;
                    pinContact = pinContact || CollisionBoxesOverlap(posed, pinProbe);
                    DrawBox2D(drawList, map, posed,
                        pinContact ? kColorRedFill : kColorBlueFill,
                        pinContact ? kColorRed : kColorBlue, 2.0f);
                }
                for (const BlueprintShape& shape : package.blueprintShapes)
                {
                    const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                    auto sp = [&](const float x, const float y) {
                        const ImVec2 w = authoredToWorld(x, y);
                        return map.ToScreen(w.x, w.y);
                    };
                    if (shape.type == BlueprintShapeType::Line)
                    {
                        drawList->AddLine(sp(shape.startX, shape.startY), sp(shape.endX, shape.endY),
                            IM_COL32(255, 222, 133, 255), 2.6f);
                    }
                    else if (shape.type == BlueprintShapeType::Rectangle)
                    {
                        const ImVec2 q[4] = {sp(shape.startX, shape.startY), sp(shape.endX, shape.startY),
                            sp(shape.endX, shape.endY), sp(shape.startX, shape.endY)};
                        drawList->AddConvexPolyFilled(q, 4, IM_COL32(255, 205, 100, 24));
                        drawList->AddPolyline(q, 4, IM_COL32(255, 222, 133, 255), ImDrawFlags_Closed, 2.6f);
                    }
                    else
                    {
                        const float start = shape.type == BlueprintShapeType::Circle
                            ? 0.0f : std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                        const float sweep = shape.type == BlueprintShapeType::Circle
                            ? 6.2831853f : shape.sweepAngle;
                        const int segments = std::clamp(
                            static_cast<int>(std::ceil(std::abs(sweep) / 0.12f)), 8, 56);
                        ImVec2 pts[57];
                        for (int i = 0; i <= segments; ++i)
                        {
                            const float a = start + sweep * static_cast<float>(i) / static_cast<float>(segments);
                            pts[i] = sp(shape.startX + radius * std::cos(a), shape.startY + radius * std::sin(a));
                        }
                        if (shape.type == BlueprintShapeType::Circle)
                            drawList->AddPolyline(pts, segments, IM_COL32(255, 222, 133, 255), ImDrawFlags_Closed, 2.6f);
                        else
                            drawList->AddPolyline(pts, segments + 1, IM_COL32(255, 222, 133, 255), 0, 2.6f);
                    }
                }
                DrawBox2D(drawList, map, pinProbe,
                    pinContact ? kColorRedFill : kColorOrangeFill,
                    pinContact ? kColorRed : kColorOrange, 2.0f);
                const ImVec2 pivot = map.ToScreen(package.design.pivotX, package.design.pivotY);
                drawList->AddCircleFilled(pivot, 5.0f, IM_COL32(220, 225, 235, 255));
                drawList->AddCircle(pivot, 7.0f, IM_COL32(90, 105, 125, 255));
                return;
            }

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
        if (package.usesBlueprintShape)
        {
            // 0.8.2: preview the actual designed trigger, not a procedural proxy.
            const float delta = angle - package.design.restAngle;
            const float cosine = std::cos(delta);
            const float sine = std::sin(delta);
            auto authoredToWorld = [&](const float x, const float y) {
                const float dx = x - package.blueprintPivotX;
                const float dy = y - package.blueprintPivotY;
                return ImVec2{
                    package.blueprintPivotX + cosine * dx - sine * dy,
                    package.blueprintPivotY + sine * dx + cosine * dy};
            };
            for (const PaintCollisionBox& authored : package.blueprintBoxes)
            {
                CollisionBox posed;
                const ImVec2 center = authoredToWorld(authored.centerX, authored.centerY);
                posed.centerX = center.x;
                posed.centerY = center.y;
                posed.halfX = authored.halfWidth;
                posed.halfY = authored.halfHeight;
                posed.halfZ = package.design.halfDepth;
                posed.rotationZ = delta;
                DrawBox2D(drawList, map, posed,
                    IM_COL32(88, 155, 230, 44), IM_COL32(112, 206, 255, 235), 2.0f);
            }
            for (const BlueprintShape& shape : package.blueprintShapes)
            {
                const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
                if (shape.type == BlueprintShapeType::Line)
                {
                    const ImVec2 a = map.ToScreen(authoredToWorld(shape.startX, shape.startY).x,
                        authoredToWorld(shape.startX, shape.startY).y);
                    const ImVec2 b = map.ToScreen(authoredToWorld(shape.endX, shape.endY).x,
                        authoredToWorld(shape.endX, shape.endY).y);
                    drawList->AddLine(a, b, IM_COL32(255, 222, 133, 255), 2.6f);
                }
                else if (shape.type == BlueprintShapeType::Rectangle)
                {
                    const ImVec2 corners[4] = {
                        authoredToWorld(shape.startX, shape.startY),
                        authoredToWorld(shape.endX, shape.startY),
                        authoredToWorld(shape.endX, shape.endY),
                        authoredToWorld(shape.startX, shape.endY)};
                    ImVec2 screen[4];
                    for (int i = 0; i < 4; ++i) screen[i] = map.ToScreen(corners[i].x, corners[i].y);
                    drawList->AddConvexPolyFilled(screen, 4, IM_COL32(255, 205, 100, 24));
                    drawList->AddPolyline(screen, 4, IM_COL32(255, 222, 133, 255), ImDrawFlags_Closed, 2.6f);
                }
                else
                {
                    const float startAngle = shape.type == BlueprintShapeType::Circle
                        ? 0.0f : std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                    const float sweep = shape.type == BlueprintShapeType::Circle
                        ? 6.2831853f : shape.sweepAngle;
                    const int segments = std::clamp(
                        static_cast<int>(std::ceil(std::abs(sweep) / 0.12f)), 8, 56);
                    ImVec2 points[57];
                    for (int i = 0; i <= segments; ++i)
                    {
                        const float t = static_cast<float>(i) / static_cast<float>(segments);
                        const float a = startAngle + sweep * t;
                        const ImVec2 world = authoredToWorld(
                            shape.startX + radius * std::cos(a), shape.startY + radius * std::sin(a));
                        points[i] = map.ToScreen(world.x, world.y);
                    }
                    if (shape.type == BlueprintShapeType::Circle)
                    {
                        drawList->AddConvexPolyFilled(points, segments, IM_COL32(255, 205, 100, 22));
                        drawList->AddPolyline(points, segments, IM_COL32(255, 222, 133, 255), ImDrawFlags_Closed, 2.6f);
                    }
                    else
                    {
                        drawList->AddPolyline(points, segments + 1, IM_COL32(255, 222, 133, 255), 0, 2.6f);
                    }
                }
            }
            drawList->AddCircleFilled(map.ToScreen(package.blueprintPivotX, package.blueprintPivotY),
                5.0f, IM_COL32(220, 225, 235, 255));
            drawList->AddCircle(map.ToScreen(package.blueprintPivotX, package.blueprintPivotY),
                7.0f, IM_COL32(90, 105, 125, 255));
            return;
        }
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
        if (ImGui::Button(kind == Kind::Linkage ? "二维蓝图 · 实时求解中"
                : (kind == Kind::Blueprint3D ? "三维蓝图 · 仅模型" : "应用并返回原型"),
                {applyButtonWidth, 28.0f}))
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
        if (ImGui::Selectable("二维蓝图 · 物理设计（兼容）", kind == Kind::Linkage, 0,
                {ImGui::GetContentRegionAvail().x, 30.0f}))
        {
            SwitchKind(Kind::Linkage);
        }
        if (ImGui::Selectable("三维蓝图 · 真实三角网格", kind == Kind::Blueprint3D, 0,
                {ImGui::GetContentRegionAvail().x, 30.0f}))
        {
            SwitchKind(Kind::Blueprint3D);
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
        else if (kind == Kind::Linkage)
        {
            moduleDescription = "旧二维蓝图（兼容）：直线/矩形/圆/圆弧 + 端点/碰撞箱/弹簧 + 实时 Jolt";
        }
        else if (kind == Kind::Blueprint3D)
        {
            moduleDescription = "三维蓝图：固定 XY/XZ 双轮廓 + BlueprintSolid3D 封闭三角网格实时重建";
        }
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("%s", moduleDescription);
        ImGui::PopTextWrapPos();
        ImGui::Separator();

        ImGui::BeginChild("params_scroll", {0.0f, -100.0f}, false);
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
        else if (kind == Kind::Linkage)
        {
            changed = DrawPaintParams();
        }
        else if (kind == Kind::Blueprint3D)
        {
            changed = blueprint3D.DrawParams();
        }
        else
        {
            changed = DrawBulletParams();
        }
        ImGui::EndChild();

        if (changed && kind != Kind::Blueprint3D)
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

        if (kind == Kind::Linkage)
        {
            ImGui::TextColored(paint.IsRunning()
                    ? ImVec4{0.47f, 0.89f, 0.64f, 1.0f} : ImVec4{0.95f, 0.74f, 0.38f, 1.0f},
                paint.IsRunning() ? "手绘零件实时物理解算运行中" : "手绘零件求解已暂停（可编辑）");
            ImGui::TextDisabled("蓝图图元 + 端点/碰撞箱/弹簧 → Jolt 480 Hz · 无需烘焙");
            if (ImGui::Button("恢复示例蓝图零件", {-1.0f, 30.0f}))
            {
                RestorePaintDefaults();
            }
            ImGui::EndChild();
        }
        else if (kind == Kind::Blueprint3D)
        {
            ImGui::TextColored({0.47f, 0.90f, 0.67f, 1.0f}, "● 轮廓 → 三角网格实时同步");
            ImGui::TextDisabled("独立三维实体，不替换旧二维蓝图 / 物理包");
            if (ImGui::Button("恢复示例：三叉机匣卡座", {-1.0f, 30.0f}))
            {
                blueprint3D.ResetDefault();
            }
            ImGui::EndChild();
        }
        else
        {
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
        }

        // ------------------------------------------------------------ right
        ImGui::SameLine();
        const ImGuiWindowFlags rightFlags = kind == Kind::Blueprint3D
            ? (ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)
            : ImGuiWindowFlags_None;
        ImGui::BeginChild("studio_right", {0.0f, bodySize.y}, false, rightFlags);
        if (kind == Kind::Blueprint3D)
        {
            blueprint3D.DrawWorkspace(bodySize.y);
            ConsumeBlueprint3DBakeEvents();
            if (pendingBlueprintCommand != PackageStudioCommand::None)
            {
                command = pendingBlueprintCommand;
                pendingBlueprintCommand = PackageStudioCommand::None;
            }
            ImGui::EndChild();
            ImGui::End();
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
            rlImGuiEnd();
            return command;
        }
        const float previewHeight = kind == Kind::Linkage
            ? std::clamp(bodySize.y * 0.58f, 290.0f, 400.0f)
            : std::clamp(bodySize.y * 0.45f, 220.0f, 320.0f);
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

        if (kind == Kind::Linkage)
        {
            DrawPaintControls();
            if (pendingBlueprintCommand != PackageStudioCommand::None)
            {
                command = pendingBlueprintCommand;
                pendingBlueprintCommand = PackageStudioCommand::None;
            }
            ImGui::EndChild();
            ImGui::End();
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
            rlImGuiEnd();
            return command;
        }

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
    std::snprintf(impl_->blueprintFileName.data(), impl_->blueprintFileName.size(),
        "%s", "my-trigger.gfblueprint");
    impl_->SetDefaultName();
    (void)impl_->EnsureLinkage();
    (void)impl_->EnsurePaint();
    impl_->blueprint3D.Initialize();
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

void PackageStudio::OpenBlueprint3D()
{
    if (impl_ == nullptr || !impl_->initialized)
    {
        return;
    }
    impl_->SwitchKind(Impl::Kind::Blueprint3D);
    impl_->blueprint3D.Initialize();
}

void PackageStudio::RunBlueprint3DCaptureScenario(const std::string& scenario)
{
    if (impl_ == nullptr || !impl_->initialized)
    {
        return;
    }
    if (scenario == "legacy2d")
    {
        impl_->SwitchKind(Impl::Kind::Linkage);
        return;
    }
    if (impl_->kind != Impl::Kind::Blueprint3D)
    {
        impl_->SwitchKind(Impl::Kind::Blueprint3D);
    }
    impl_->blueprint3D.Initialize();
    impl_->blueprint3D.ApplyCaptureScenario(scenario);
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

void PackageStudio::OpenBlueprint3D()
{
}

void PackageStudio::RunBlueprint3DCaptureScenario(const std::string& scenario)
{
    (void)scenario;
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
