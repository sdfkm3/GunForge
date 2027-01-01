#include "workbench/Blueprint3DWorkbench.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "modules/Blueprint3DPhysics.hpp"
#include "modules/BlueprintSolid3D.hpp"
#include "modules/PaintedPartAssembly.hpp"
#include "raylib.h"

#if GUNFORGE_ENABLE_IMGUI
#include "imgui.h"
#endif

namespace gunforge
{

#if GUNFORGE_ENABLE_IMGUI
namespace
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegree = kPi / 180.0f;

constexpr float kTopMinX = 0.0f;
constexpr float kTopMaxX = 0.42f;
constexpr float kTopMinY = 0.0f;
constexpr float kTopMaxY = 0.33f;
constexpr float kZMin = -0.08f;
constexpr float kZMax = 0.08f;

struct ViewDomain
{
    float minX = 0.0f;
    float maxX = 1.0f;
    float minA = 0.0f;
    float maxA = 1.0f;
};

constexpr ViewDomain kTopDomain{-0.01f, 0.43f, -0.01f, 0.34f};
constexpr ViewDomain kFrontDomain{-0.01f, 0.43f, -0.085f, 0.085f};

struct V3
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

[[nodiscard]] V3 operator+(const V3 a, const V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
[[nodiscard]] V3 operator-(const V3 a, const V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
[[nodiscard]] V3 operator*(const V3 a, const float s) { return {a.x * s, a.y * s, a.z * s}; }
[[nodiscard]] V3 operator*(const float s, const V3 a) { return a * s; }
[[nodiscard]] float Dot(const V3 a, const V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
[[nodiscard]] V3 Cross(const V3 a, const V3 b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] float Length(const V3 v) { return std::sqrt(Dot(v, v)); }
[[nodiscard]] V3 Normalize(const V3 v)
{
    const float length = Length(v);
    return length > 1.0e-8f ? v * (1.0f / length) : V3{};
}
[[nodiscard]] V3 ToV3(const BlueprintPoint3D& p) { return {p.x, p.y, p.z}; }
[[nodiscard]] BlueprintPoint3D ToPoint(const V3 p) { return {p.x, p.y, p.z}; }
[[nodiscard]] bool FinitePoint(const BlueprintPoint3D& p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

[[nodiscard]] ImU32 Rgba(const int r, const int g, const int b, const int a = 255)
{
    return IM_COL32(
        std::clamp(r, 0, 255), std::clamp(g, 0, 255),
        std::clamp(b, 0, 255), std::clamp(a, 0, 255));
}

[[nodiscard]] ImU32 ScaleColor(const ImU32 color, const float factor, const int alpha = -1)
{
    const int r = static_cast<int>(((color >> IM_COL32_R_SHIFT) & 0xFF) * factor);
    const int g = static_cast<int>(((color >> IM_COL32_G_SHIFT) & 0xFF) * factor);
    const int b = static_cast<int>(((color >> IM_COL32_B_SHIFT) & 0xFF) * factor);
    const int a = alpha >= 0 ? alpha : static_cast<int>((color >> IM_COL32_A_SHIFT) & 0xFF);
    return Rgba(r, g, b, a);
}

[[nodiscard]] float SnapValue(const float value, const bool enabled, const float step)
{
    return enabled && step > 0.0f ? std::round(value / step) * step : value;
}

[[nodiscard]] float SignedArea(const std::vector<BlueprintPoint3D>& points)
{
    double twice = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        const BlueprintPoint3D& a = points[i];
        const BlueprintPoint3D& b = points[(i + 1) % points.size()];
        twice += static_cast<double>(a.x) * b.y - static_cast<double>(b.x) * a.y;
    }
    return static_cast<float>(twice * 0.5);
}

[[nodiscard]] bool MeshBounds(const BlueprintMesh3D& mesh, V3& lo, V3& hi)
{
    if (mesh.vertices.empty()) return false;
    lo = {1.0e9f, 1.0e9f, 1.0e9f};
    hi = {-1.0e9f, -1.0e9f, -1.0e9f};
    for (const BlueprintPoint3D& point : mesh.vertices)
    {
        lo.x = std::min(lo.x, point.x); lo.y = std::min(lo.y, point.y); lo.z = std::min(lo.z, point.z);
        hi.x = std::max(hi.x, point.x); hi.y = std::max(hi.y, point.y); hi.z = std::max(hi.z, point.z);
    }
    return true;
}

[[nodiscard]] float PointSegmentDistance(
    const ImVec2 p, const ImVec2 a, const ImVec2 b, float* outT = nullptr)
{
    const float dx = b.x - a.x;
    const float dy = b.y - a.y;
    const float length2 = dx * dx + dy * dy;
    const float t = length2 > 0.0001f
        ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length2, 0.0f, 1.0f)
        : 0.0f;
    if (outT != nullptr) *outT = t;
    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

[[nodiscard]] std::string SanitizeSolidFileName(const std::string& raw)
{
    std::string clean;
    for (const unsigned char character : raw)
    {
        if (std::isalnum(character) != 0 || character == '_' || character == '-'
            || character == '.')
        {
            clean.push_back(static_cast<char>(character));
        }
        else if (!std::isspace(character))
        {
            clean.push_back('_');
        }
    }
    while (!clean.empty() && (clean.front() == '.' || clean.front() == ' '))
    {
        clean.erase(clean.begin());
    }
    while (!clean.empty() && (clean.back() == '.' || clean.back() == ' '))
    {
        clean.pop_back();
    }
    if (clean.empty() || clean == "." || clean == "..") clean = "my-solid3d";
    if (clean.find('.') == std::string::npos) clean += ".gfsolid";
    return clean;
}

struct CameraView
{
    V3 position{};
    V3 target{};
    V3 forward{};
    V3 right{};
    V3 up{};
    float focal = 400.0f;
    ImVec2 center{};

    [[nodiscard]] bool Project(const V3 p, ImVec2& screen, float* outDepth = nullptr) const
    {
        const V3 relative = p - position;
        const float depth = Dot(relative, forward);
        if (depth <= 0.025f) return false;
        const float invDepth = focal / depth;
        screen = {center.x + Dot(relative, right) * invDepth,
            center.y - Dot(relative, up) * invDepth};
        if (outDepth != nullptr) *outDepth = depth;
        return true;
    }
};

[[nodiscard]] bool BuildCameraBounds(const V3 lo, const V3 hi, const ImVec2 pos,
    const ImVec2 size, const float yawDegrees, const float pitchDegrees,
    const float zoom, CameraView& camera)
{
    const V3 center{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
    const float radius = std::max(0.16f, 0.5f * Length(hi - lo));
    const float fov = 38.0f * kDegree;
    const float halfFov = fov * 0.5f;
    camera.target = center;
    camera.center = {pos.x + size.x * 0.5f, pos.y + size.y * 0.5f};
    camera.focal = 0.5f * std::max(120.0f, std::min(size.x, size.y) - 18.0f)
        / std::tan(halfFov);
    const float distance = radius / std::sin(halfFov) * 0.94f / std::max(0.5f, zoom);
    const float yaw = yawDegrees * kDegree;
    const float pitch = std::clamp(pitchDegrees, 0.7f, 89.0f) * kDegree;
    const V3 direction{
        std::cos(pitch) * std::cos(yaw),
        std::cos(pitch) * std::sin(yaw),
        std::sin(pitch)};
    camera.position = center + direction * distance;
    camera.forward = Normalize(center - camera.position);
    V3 right = Cross(camera.forward, V3{0.0f, 0.0f, 1.0f});
    if (Length(right) < 1.0e-5f)
    {
        right = {1.0f, 0.0f, 0.0f};
    }
    camera.right = Normalize(right);
    camera.up = Cross(camera.right, camera.forward);
    return true;
}

[[nodiscard]] bool BuildCamera(const BlueprintMesh3D& mesh, const ImVec2 pos,
    const ImVec2 size, const float yawDegrees, const float pitchDegrees,
    const float zoom, CameraView& camera)
{
    V3 lo{}, hi{};
    if (!MeshBounds(mesh, lo, hi)) return false;
    return BuildCameraBounds(lo, hi, pos, size, yawDegrees, pitchDegrees, zoom, camera);
}

[[nodiscard]] V3 RotateQuaternion(
    const float qx, const float qy, const float qz, const float qw, const V3 v)
{
    const float norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (norm < 1.0e-7f) return v;
    const V3 u{qx / norm, qy / norm, qz / norm};
    const float w = qw / norm;
    return u * (2.0f * Dot(u, v)) + v * (w * w - Dot(u, u)) + Cross(u, v) * (2.0f * w);
}

[[nodiscard]] V3 PosePoint(const Blueprint3DPhysicsPose& pose, const V3 centroid,
    const BlueprintPoint3D& authoredPoint)
{
    if (!pose.valid) return ToV3(authoredPoint);
    const V3 local = ToV3(authoredPoint) - centroid;
    return ToV3(pose.position) + RotateQuaternion(
        pose.quaternionX, pose.quaternionY, pose.quaternionZ, pose.quaternionW, local);
}

[[nodiscard]] V3 PosePoint(const Blueprint3DPhysicsPose& pose, const V3 centroid, const V3 authoredPoint)
{
    return PosePoint(pose, centroid, ToPoint(authoredPoint));
}

struct OrthoView
{
    ImVec2 plotMin{};
    ImVec2 plotMax{};
    ViewDomain domain{};
    float scale = 1.0f;
    ImVec2 worldCenter{};

    [[nodiscard]] ImVec2 Map(const float x, const float a) const
    {
        const ImVec2 pixelCenter{
            (plotMin.x + plotMax.x) * 0.5f, (plotMin.y + plotMax.y) * 0.5f};
        return {pixelCenter.x + (x - worldCenter.x) * scale,
            pixelCenter.y - (a - worldCenter.y) * scale};
    }

    [[nodiscard]] void Unmap(const ImVec2 screen, float& x, float& a) const
    {
        const ImVec2 pixelCenter{
            (plotMin.x + plotMax.x) * 0.5f, (plotMin.y + plotMax.y) * 0.5f};
        x = worldCenter.x + (screen.x - pixelCenter.x) / scale;
        a = worldCenter.y - (screen.y - pixelCenter.y) / scale;
    }
};

[[nodiscard]] OrthoView MakeOrthoView(
    const ImVec2 pos, const ImVec2 size, const ViewDomain domain)
{
    OrthoView view;
    view.domain = domain;
    view.plotMin = {pos.x + 38.0f, pos.y + 48.0f};
    view.plotMax = {pos.x + size.x - 14.0f, pos.y + size.y - 36.0f};
    view.worldCenter = {
        (domain.minX + domain.maxX) * 0.5f, (domain.minA + domain.maxA) * 0.5f};
    const float plotWidth = std::max(24.0f, view.plotMax.x - view.plotMin.x);
    const float plotHeight = std::max(24.0f, view.plotMax.y - view.plotMin.y);
    view.scale = std::min(plotWidth / (domain.maxX - domain.minX),
        plotHeight / (domain.maxA - domain.minA));
    return view;
}

[[nodiscard]] float TextWidth(ImFont* font, const float size, const char* text)
{
    return font->CalcTextSizeA(size, 1000.0f, 0.0f, text).x;
}

void DrawRightAlignedText(ImDrawList* draw, ImFont* font, const float size,
    const float rightX, const float y, const ImU32 color, const char* text)
{
    draw->AddText(font, size,
        {rightX - TextWidth(font, size, text), y}, color, text);
}

struct PostedPoint3D
{
    ImVec2 screen{};
    float depth = 0.0f;
    V3 world{};
};

} // namespace

struct Blueprint3DWorkbench::Impl
{
    struct PartRecord
    {
        BlueprintSolid3D solid;
        Blueprint3DMechanism mechanism;
    };

    bool initialized = false;
    BlueprintSolid3D solid;
    std::optional<BlueprintMesh3D> mesh;
    std::string meshError;
    int meshRevision = 0;
    int presetIndex = 0;
    int blankPartSerial = 0;

    int selectedView = 0; // 0 = top XY, 1 = front XZ
    int selectedPoint = 0;
    int hoveredView = -1;
    int hoveredPoint = -1;
    int dragView = -1;
    int dragPoint = -1;

    bool snapEnabled = true;
    float snapStep = 0.005f;
    bool showWireframe = true;
    bool showVertices = true;

    float orbitYawDegrees = -55.0f;
    float orbitPitchDegrees = 30.0f;
    float orbitZoom = 1.10f;

    std::array<char, 128> nameBuffer{};
    std::array<char, 128> fileNameBuffer{};
    std::filesystem::path solidFolder;
    std::string fileNotice;
    bool fileNoticeOk = false;
    bool pointerDemoActive = false;
    int pointerDemoStage = 0;
    int pointerDemoView = 0;
    ImVec2 pointerDemoStart{};
    ImVec2 pointerDemoTarget{};

    Blueprint3DMechanism mechanism;
    Blueprint3DPhysicsAssembly physics;
    std::vector<PartRecord> parts;
    int activePartIndex = 0;
    bool physicsRunning = false;
    bool physicsWorldReady = false;
    bool physicsGravityEnabled = true;
    float physicsGravityScale = 1.0f;
    bool showPhysicsOverlay = true;
    bool autoCollisionBoxes = true;
    float collisionCellSize = 0.0125f;
    float autoCollisionCellActual = 0.0125f;
    int autoCollisionBoxCount = 0;
    int selectedBoxId = 0;
    int selectedEndpointId = 0;
    int selectedConnectionId = 0;
    int newConnectionKind = 2;
    int newConnectionAxis = 0;
    int newConnectionTargetPartIndex = -1; // -1 = static machine frame
    int newConnectionTargetEndpointId = 0;
    BlueprintPoint3D newConnectionAnchor{};
    int anchorEndpointId = 0;
    float newSpringRestLength = 0.12f;
    float newSpringStiffness = 24.0f;
    float newSpringDamping = 1.2f;
    std::string physicsNotice;
    bool bakePanelOpen = false;
    bool scrollToBakeNext = false;
    bool scrollToPhysicsPanel = false;
    float bakeTriggerPullDegrees = 20.0f;
    float bakeTriggerBreakProgress = 0.35f;
    float bakeTriggerFingerForce = 16.0f;
    float bakeHammerStiffness = 4.0f;
    float bakeHammerDamping = 0.45f;
    float bakeHammerSweepDegrees = 140.0f;
    float bakeHammerHoldSeconds = 0.08f;
    float bakeHammerSettleSeconds = 0.50f;
    std::string bakeTriggerNotice;
    std::string bakeHammerNotice;
    std::optional<TriggerBehaviorPackage> pendingTriggerPackage;
    std::optional<HammerBehaviorPackage> pendingHammerPackage;
    bool pendingApplyTrigger = false;
    bool pendingApplyHammer = false;
    std::string pendingBakeMessage;
    bool pendingBakeSuccess = false;
    struct TriggerBakeAttempt
    {
        float fingerForce = 0.0f;
        bool success = false;
        std::string error;
        TriggerBakeDiagnostics diagnostics;
    };
    struct TriggerBakeVisual
    {
        bool projectionOk = false;
        std::string projectionError;
        TriggerBakeDiagnostics preflight;
        std::vector<TriggerBakeAttempt> attempts;
    };
    TriggerBakeVisual triggerBakeVisual;
    bool scrollToBakeDiagnosticsNext = false;
    bool scrollToBakeChartNext = false;

    void EnsureInitialized()
    {
        if (initialized) return;
        initialized = true;
        std::error_code error;
        const std::filesystem::path current = std::filesystem::current_path(error);
        solidFolder = (error ? std::filesystem::path(".") : current) / "exports" / "solids";
        std::snprintf(fileNameBuffer.data(), fileNameBuffer.size(), "%s", "my-solid3d.gfsolid");
        ResetDefault();
    }

    void CopyNameToBuffer()
    {
        std::snprintf(nameBuffer.data(), nameBuffer.size(), "%s", solid.name.c_str());
    }

    [[nodiscard]] bool ReadTopBounds(
        float& minX, float& maxX, float& minY, float& maxY) const
    {
        if (solid.topXY.empty()) return false;
        minX = minY = 1.0e9f;
        maxX = maxY = -1.0e9f;
        for (const BlueprintPoint3D& point : solid.topXY)
        {
            minX = std::min(minX, point.x); maxX = std::max(maxX, point.x);
            minY = std::min(minY, point.y); maxY = std::max(maxY, point.y);
        }
        return true;
    }

    [[nodiscard]] bool ReadZExtents(float& zMin, float& zMax) const
    {
        if (solid.frontXZ.empty()) return false;
        zMin = 1.0e9f;
        zMax = -1.0e9f;
        for (const BlueprintPoint3D& point : solid.frontXZ)
        {
            zMin = std::min(zMin, point.z); zMax = std::max(zMax, point.z);
        }
        return true;
    }

    [[nodiscard]] bool ReadZExtents(const BlueprintSolid3D& source, float& zMin, float& zMax) const
    {
        if (source.frontXZ.empty()) return false;
        zMin = 1.0e9f;
        zMax = -1.0e9f;
        for (const BlueprintPoint3D& point : source.frontXZ)
        {
            zMin = std::min(zMin, point.z); zMax = std::max(zMax, point.z);
        }
        return true;
    }

    void SyncFrontExtentsFor(BlueprintSolid3D& target, const float zMin, const float zMax) const
    {
        float minX = 0.03f, maxX = 0.39f, minY = 0.0f, maxY = 0.0f;
        if (!target.topXY.empty())
        {
            minX = minY = 1.0e9f;
            maxX = maxY = -1.0e9f;
            for (const BlueprintPoint3D& point : target.topXY)
            {
                minX = std::min(minX, point.x); maxX = std::max(maxX, point.x);
                minY = std::min(minY, point.y); maxY = std::max(maxY, point.y);
            }
        }
        target.frontXZ = {
            {minX, 0.0f, zMin},
            {maxX, 0.0f, zMin},
            {maxX, 0.0f, zMax},
            {minX, 0.0f, zMax}};
    }

    void SyncFrontExtents(const float zMin, const float zMax)
    {
        SyncFrontExtentsFor(solid, zMin, zMax);
    }

    void SyncFrontXFromTop()
    {
        float zMin = -0.045f, zMax = 0.055f;
        if (!ReadZExtents(zMin, zMax)) return;
        SyncFrontExtents(zMin, zMax);
    }

    void RebuildMesh()
    {
        std::string error;
        std::optional<BlueprintMesh3D> next = BuildExtrudedBlueprintMesh(solid, &error);
        ++meshRevision;
        if (next)
        {
            mesh = std::move(next);
            meshError.clear();
        }
        else
        {
            mesh.reset();
            meshError = error.empty() ? "三维网格重建失败" : error;
        }
        physicsRunning = false;
        physicsWorldReady = false;
        physics.SetRunning(false);
        physicsNotice = "设计已修改：求解已暂停，下次运行时重建 Jolt 世界。";
    }

    void MarkPhysicsDesignChanged()
    {
        physicsRunning = false;
        physicsWorldReady = false;
        physics.SetRunning(false);
        physicsNotice = "设计已修改：求解已暂停，下次运行时重建 Jolt 世界。";
    }

    void SeedMechanismForMesh(const bool withDemo)
    {
        mechanism = Blueprint3DMechanism{};
        selectedBoxId = selectedEndpointId = selectedConnectionId = 0;
        anchorEndpointId = 0;
        if (!mesh)
        {
            MarkPhysicsDesignChanged();
            return;
        }
        V3 lo{}, hi{};
        (void)MeshBounds(*mesh, lo, hi);
        if (withDemo)
        {
            const float zMid = (lo.z + hi.z) * 0.5f;
            const BlueprintPoint3D hingePoint{lo.x + 0.045f, lo.y + 0.065f, zMid};
            const BlueprintPoint3D springPoint{
                lo.x + (hi.x - lo.x) * 0.82f, lo.y + (hi.y - lo.y) * 0.50f, zMid};
            mechanism.endpoints.push_back({1, hingePoint});
            mechanism.endpoints.push_back({2, springPoint});
            mechanism.connections.push_back({1, Blueprint3DConnectionKind::Hinge, 1,
                hingePoint, 0, 0.0f, 0.0f, 0.0f, true});
            const V3 anchor{springPoint.x + 0.05f, springPoint.y + 0.025f, hi.z + 0.105f};
            const float distance = Length(anchor - ToV3(springPoint));
            const float rest = std::max(0.05f, distance * 0.62f);
            mechanism.connections.push_back({2, Blueprint3DConnectionKind::Spring, 2,
                ToPoint(anchor), 2, rest, 24.0f, 1.5f, true});
            selectedEndpointId = 1;
            selectedConnectionId = 1;
            newConnectionAnchor = ToPoint(anchor);
            anchorEndpointId = 2;
            newSpringRestLength = rest;
            newSpringStiffness = 24.0f;
            newSpringDamping = 1.5f;
        }
        if (autoCollisionBoxes)
        {
            (void)GenerateAutoCollisionBoxes(collisionCellSize);
        }
        else
        {
            BlueprintCollisionBox3D box;
            box.id = 1;
            box.center = {(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
            box.halfExtents = {
                std::max(0.01f, (hi.x - lo.x) * 0.5f),
                std::max(0.01f, (hi.y - lo.y) * 0.5f),
                std::max(0.01f, (hi.z - lo.z) * 0.5f)};
            mechanism.boxes.push_back(box);
            selectedBoxId = box.id;
        }
        InvalidatePhysics();
        physicsNotice.clear();
    }

    void InvalidatePhysics()
    {
        physicsRunning = false;
        physicsWorldReady = false;
        physics.SetRunning(false);
    }

    void SyncActivePartToParts()
    {
        if (parts.empty())
        {
            parts.push_back({solid, mechanism});
            activePartIndex = 0;
            return;
        }
        activePartIndex = std::clamp(activePartIndex, 0, static_cast<int>(parts.size()) - 1);
        parts[static_cast<std::size_t>(activePartIndex)].solid = solid;
        parts[static_cast<std::size_t>(activePartIndex)].mechanism = mechanism;
    }

    void SetAssemblyFromActive()
    {
        parts.clear();
        parts.push_back({solid, mechanism});
        activePartIndex = 0;
    }

    [[nodiscard]] int FindPartIndexById(const int partId) const
    {
        for (int i = 0; i < static_cast<int>(parts.size()); ++i)
        {
            if (parts[static_cast<std::size_t>(i)].solid.id == partId) return i;
        }
        return -1;
    }

    [[nodiscard]] std::vector<Blueprint3DPhysicsBody> CollectPhysicsBodies()
    {
        SyncActivePartToParts();
        std::vector<Blueprint3DPhysicsBody> bodies;
        bodies.reserve(parts.size());
        for (const PartRecord& part : parts)
        {
            bodies.push_back({part.solid.id, part.solid, part.mechanism});
        }
        return bodies;
    }

    void SwitchActivePart(const int index)
    {
        if (index < 0 || index >= static_cast<int>(parts.size()) || index == activePartIndex) return;
        SyncActivePartToParts();
        activePartIndex = index;
        solid = parts[static_cast<std::size_t>(activePartIndex)].solid;
        mechanism = parts[static_cast<std::size_t>(activePartIndex)].mechanism;
        CopyNameToBuffer();
        presetIndex = -1;
        selectedView = 0;
        selectedPoint = 0;
        hoveredView = hoveredPoint = -1;
        dragView = dragPoint = -1;
        selectedBoxId = mechanism.boxes.empty() ? 0 : mechanism.boxes.front().id;
        selectedEndpointId = mechanism.endpoints.empty() ? 0 : mechanism.endpoints.front().id;
        selectedConnectionId = mechanism.connections.empty()
            ? 0 : mechanism.connections.front().id;
        anchorEndpointId = selectedEndpointId;
        DefaultAnchorForEndpoint();
        RebuildMesh();
        physicsNotice = "已切换到零件 #" + std::to_string(solid.id)
            + "：" + solid.name + "；物理世界将在下次运行时重建。";
    }

    void DeletePart(const int index)
    {
        if (parts.size() <= 1 || index < 0 || index >= static_cast<int>(parts.size()))
        {
            physicsNotice = "至少保留一个三维零件，不能删除最后一个。";
            return;
        }
        SyncActivePartToParts();
        const int removedId = parts[static_cast<std::size_t>(index)].solid.id;
        parts.erase(parts.begin() + index);
        for (PartRecord& part : parts)
        {
            auto& connections = part.mechanism.connections;
            connections.erase(std::remove_if(connections.begin(), connections.end(),
                [removedId](const Blueprint3DConnection& connection) {
                    return connection.targetPartId == removedId;
                }), connections.end());
        }
        if (activePartIndex > index) --activePartIndex;
        activePartIndex = std::clamp(activePartIndex, 0, static_cast<int>(parts.size()) - 1);
        solid = parts[static_cast<std::size_t>(activePartIndex)].solid;
        mechanism = parts[static_cast<std::size_t>(activePartIndex)].mechanism;
        CopyNameToBuffer();
        presetIndex = -1;
        selectedView = 0;
        selectedPoint = 0;
        hoveredView = hoveredPoint = -1;
        dragView = dragPoint = -1;
        selectedBoxId = mechanism.boxes.empty() ? 0 : mechanism.boxes.front().id;
        selectedEndpointId = mechanism.endpoints.empty() ? 0 : mechanism.endpoints.front().id;
        selectedConnectionId = mechanism.connections.empty()
            ? 0 : mechanism.connections.front().id;
        anchorEndpointId = selectedEndpointId;
        DefaultAnchorForEndpoint();
        RebuildMesh();
        physicsNotice = "已删除零件 #" + std::to_string(removedId)
            + " 及其跨零件连接；装配剩余 " + std::to_string(parts.size()) + " 个零件。";
    }

    bool StartPhysics()
    {
        std::string error;
        physicsNotice.clear();
        if (physicsWorldReady)
        {
            physics.SetGravityScale(physicsGravityEnabled ? physicsGravityScale : 0.0f);
            physics.SetRunning(true);
            physicsRunning = true;
            return true;
        }
        if (!physics.Initialize(&error) || !physics.Rebuild(CollectPhysicsBodies(), &error))
        {
            physicsWorldReady = false;
            physicsRunning = false;
            physicsNotice = "无法运行 Jolt：" + error;
            return false;
        }
        physicsWorldReady = true;
        physics.SetGravityScale(physicsGravityEnabled ? physicsGravityScale : 0.0f);
        physics.SetRunning(true);
        physicsRunning = true;
        return true;
    }

    [[nodiscard]] Blueprint3DPhysicsPose RenderPose() const
    {
        if (physicsWorldReady)
        {
            const int activeId = parts.empty() ? solid.id
                : parts[static_cast<std::size_t>(activePartIndex)].solid.id;
            const Blueprint3DPhysicsPose pose = physics.GetPoseForPart(activeId);
            if (pose.valid) return pose;
        }
        return {};
    }

    [[nodiscard]] BlueprintCollisionBox3D* FindBox(const int id)
    {
        for (BlueprintCollisionBox3D& box : mechanism.boxes)
        {
            if (box.id == id) return &box;
        }
        return nullptr;
    }

    [[nodiscard]] Blueprint3DEndpoint* FindEndpoint(const int id)
    {
        for (Blueprint3DEndpoint& endpoint : mechanism.endpoints)
        {
            if (endpoint.id == id) return &endpoint;
        }
        return nullptr;
    }

    [[nodiscard]] Blueprint3DConnection* FindConnection(const int id)
    {
        for (Blueprint3DConnection& connection : mechanism.connections)
        {
            if (connection.id == id) return &connection;
        }
        return nullptr;
    }

    [[nodiscard]] int NextBoxId() const
    {
        int id = 1;
        for (const BlueprintCollisionBox3D& box : mechanism.boxes) id = std::max(id, box.id + 1);
        return id;
    }

    [[nodiscard]] int NextEndpointId() const
    {
        int id = 1;
        for (const Blueprint3DEndpoint& endpoint : mechanism.endpoints)
        {
            id = std::max(id, endpoint.id + 1);
        }
        return id;
    }

    [[nodiscard]] int NextConnectionId() const
    {
        int id = 1;
        for (const Blueprint3DConnection& connection : mechanism.connections)
        {
            id = std::max(id, connection.id + 1);
        }
        return id;
    }

    int GenerateAutoCollisionBoxes(const float requestedCell)
    {
        autoCollisionBoxCount = 0;
        float usedCell = requestedCell;
        std::vector<BlueprintCollisionBox3D> boxes = DecomposeExtrudedBlueprintCollisionBoxes(
            solid, requestedCell, 96, &usedCell);
        if (boxes.empty())
        {
            autoCollisionBoxes = false;
            return 0;
        }
        mechanism.boxes = std::move(boxes);
        autoCollisionBoxCount = static_cast<int>(mechanism.boxes.size());
        autoCollisionCellActual = usedCell;
        selectedBoxId = mechanism.boxes.front().id;
        return autoCollisionBoxCount;
    }

    void RefreshAutoCollisionBoxes()
    {
        if (!autoCollisionBoxes) return;
        (void)GenerateAutoCollisionBoxes(collisionCellSize);
    }

    void DefaultAnchorForEndpoint()
    {
        const Blueprint3DEndpoint* endpoint = FindEndpoint(anchorEndpointId);
        if (endpoint == nullptr) return;
        newConnectionAnchor = {endpoint->position.x + 0.04f, endpoint->position.y + 0.02f,
            endpoint->position.z + 0.105f};
        const float distance = std::sqrt(0.04f * 0.04f + 0.02f * 0.02f + 0.105f * 0.105f);
        newSpringRestLength = std::max(0.04f, distance * 0.70f);
    }

    void ResetOrbit()
    {
        orbitYawDegrees = -55.0f;
        orbitPitchDegrees = 30.0f;
        orbitZoom = 1.10f;
    }

    void FinishPreset(const int index, const float zMin, const float zMax,
        const float mass, const char* name)
    {
        presetIndex = index;
        solid.mass = mass;
        solid.name = name;
        SyncFrontExtents(zMin, zMax);
        CopyNameToBuffer();
        selectedView = 0;
        selectedPoint = std::clamp(4, 0, static_cast<int>(solid.topXY.size()) - 1);
        dragView = dragPoint = -1;
        ResetOrbit();
        fileNotice.clear();
        fileNoticeOk = false;
        autoCollisionBoxes = true;
        collisionCellSize = index == 4 ? 0.010f : 0.0125f;
        RebuildMesh();
        SeedMechanismForMesh(false);
    }

    void ResetDefault()
    {
        EnsureInitialized();
        solid = BlueprintSolid3D{};
        solid.id = 3001;
        auto top = [this](const float x, const float y) {
            solid.topXY.push_back({x, y, 0.0f});
        };
        // A concave, three-prong receiver cradle. Every point is authored in
        // the same 0..0.42 m top-view drafting frame shown by the XY editor.
        top(0.030f, 0.020f);
        top(0.390f, 0.020f);
        top(0.390f, 0.250f);
        top(0.340f, 0.300f);
        top(0.290f, 0.300f);
        top(0.290f, 0.115f);
        top(0.245f, 0.115f);
        top(0.245f, 0.180f);
        top(0.175f, 0.180f);
        top(0.175f, 0.115f);
        top(0.130f, 0.115f);
        top(0.130f, 0.300f);
        top(0.080f, 0.300f);
        top(0.030f, 0.250f);
        FinishPreset(0, -0.045f, 0.055f, 3.20f, "三叉机匣卡座（示例）");
        SeedMechanismForMesh(true);
        SetAssemblyFromActive();
        hoveredView = hoveredPoint = -1;
    }

    void LoadPreset(const int index)
    {
        if (index == 0)
        {
            ResetDefault();
            return;
        }
        solid = BlueprintSolid3D{};
        solid.id = 3001 + index;
        auto top = [this](const float x, const float y) {
            solid.topXY.push_back({x, y, 0.0f});
        };
        if (index == 1)
        {
            top(0.045f, 0.035f);
            top(0.355f, 0.035f);
            top(0.355f, 0.135f);
            top(0.175f, 0.135f);
            top(0.175f, 0.295f);
            top(0.045f, 0.295f);
            FinishPreset(1, -0.032f, 0.032f, 1.40f, "L 形安装支架");
        }
        else if (index == 2)
        {
            top(0.045f, 0.065f);
            top(0.245f, 0.065f);
            top(0.345f, 0.135f);
            top(0.245f, 0.225f);
            top(0.045f, 0.225f);
            FinishPreset(2, -0.045f, 0.045f, 1.80f, "燕尾卡榫");
        }
        else if (index == 3)
        {
            top(0.055f, 0.070f);
            top(0.315f, 0.070f);
            top(0.375f, 0.135f);
            top(0.375f, 0.205f);
            top(0.315f, 0.270f);
            top(0.055f, 0.270f);
            top(0.035f, 0.225f);
            top(0.035f, 0.120f);
            FinishPreset(3, -0.045f, 0.040f, 2.60f, "梯形枪机滑块");
        }
        else
        {
            // A slim S-curved trigger blade, authored as a CCW XY polygon and
            // extruded along Z. The hinge sits near the top, the press point on
            // the lower toe, and the return spring runs to an off-body anchor.
            top(0.115f, 0.060f);
            top(0.155f, 0.075f);
            top(0.135f, 0.105f);
            top(0.115f, 0.145f);
            top(0.112f, 0.185f);
            top(0.130f, 0.225f);
            top(0.158f, 0.260f);
            top(0.155f, 0.300f);
            top(0.085f, 0.290f);
            top(0.085f, 0.255f);
            top(0.110f, 0.220f);
            top(0.100f, 0.175f);
            top(0.083f, 0.125f);
            top(0.080f, 0.080f);
            FinishPreset(4, -0.035f, 0.035f, 0.35f, "简易三维扳机（示例）");
            collisionCellSize = 0.010f;
            (void)GenerateAutoCollisionBoxes(collisionCellSize);

            const BlueprintPoint3D hingePoint{0.120f, 0.282f, 0.0f};
            const BlueprintPoint3D pressPoint{0.135f, 0.078f, 0.0f};
            const BlueprintPoint3D anchor{0.225f, 0.210f, 0.055f};
            const float springRest = std::sqrt(
                (anchor.x - pressPoint.x) * (anchor.x - pressPoint.x)
                + (anchor.y - pressPoint.y) * (anchor.y - pressPoint.y)
                + (anchor.z - pressPoint.z) * (anchor.z - pressPoint.z));
            mechanism.endpoints = {{1, hingePoint}, {2, pressPoint}};
            mechanism.connections = {
                {1, Blueprint3DConnectionKind::Hinge, 1, hingePoint, 2,
                    0.0f, 0.0f, 0.0f, true},
                {2, Blueprint3DConnectionKind::Spring, 2, anchor, 2,
                    springRest, 20.0f, 1.2f, true}};
            selectedView = 0;
            selectedPoint = 1;
            selectedEndpointId = 2;
            selectedConnectionId = 2;
            selectedBoxId = mechanism.boxes.empty() ? 0 : mechanism.boxes.front().id;
            newConnectionAnchor = anchor;
            anchorEndpointId = 2;
            newSpringRestLength = springRest;
            newSpringStiffness = 20.0f;
            newSpringDamping = 1.2f;
            InvalidatePhysics();
            physicsNotice.clear();
        }
        if (index != 0) SetAssemblyFromActive();
    }

    void NewBlankSolid()
    {
        // A clean, editable billet: a 160 x 140 x 50 mm rectangular profile
        // with four XY handles and no preset endpoints/connections. It gives
        // the user a valid starting solid instead of an invalid empty sketch.
        SyncActivePartToParts();
        int newId = 0;
        do
        {
            ++blankPartSerial;
            newId = 4000 + blankPartSerial;
        } while (FindPartIndexById(newId) >= 0);
        solid = BlueprintSolid3D{};
        solid.id = newId;
        solid.name = "未命名三维零件 #" + std::to_string(blankPartSerial);
        solid.mass = 1.0f;
        solid.topXY = {
            {0.130f, 0.100f, 0.0f},
            {0.290f, 0.100f, 0.0f},
            {0.290f, 0.240f, 0.0f},
            {0.130f, 0.240f, 0.0f}};
        SyncFrontExtents(-0.025f, 0.025f);
        CopyNameToBuffer();
        presetIndex = -1;
        selectedView = 0;
        selectedPoint = 0;
        hoveredView = hoveredPoint = -1;
        dragView = dragPoint = -1;
        collisionCellSize = 0.0125f;
        autoCollisionBoxes = true;
        physicsGravityEnabled = true;
        physicsGravityScale = 1.0f;
        showPhysicsOverlay = true;
        ResetOrbit();
        fileNotice.clear();
        fileNoticeOk = false;
        bakeTriggerNotice.clear();
        bakeHammerNotice.clear();
        RebuildMesh();
        SeedMechanismForMesh(false);
        parts.push_back({solid, mechanism});
        activePartIndex = static_cast<int>(parts.size()) - 1;
        physicsNotice = "已新建并追加空白三维零件 #" + std::to_string(solid.id)
            + "：从 4 个 XY 手柄开始改形，双击轮廓边可插入顶点。";
    }

    [[nodiscard]] bool SetTopPoint(const int index, const float x, const float y)
    {
        if (index < 0 || index >= static_cast<int>(solid.topXY.size())) return false;
        const float newX = std::clamp(x, kTopMinX, kTopMaxX);
        const float newY = std::clamp(y, kTopMinY, kTopMaxY);
        BlueprintPoint3D& point = solid.topXY[static_cast<std::size_t>(index)];
        if (std::abs(point.x - newX) < 1.0e-6f && std::abs(point.y - newY) < 1.0e-6f)
        {
            return false;
        }
        point.x = newX;
        point.y = newY;
        point.z = 0.0f;
        SyncFrontXFromTop();
        presetIndex = -1;
        RebuildMesh();
        RefreshAutoCollisionBoxes();
        return true;
    }

    [[nodiscard]] bool SetZExtents(const float zMin, const float zMax)
    {
        float oldMin = 0.0f, oldMax = 0.0f;
        (void)ReadZExtents(oldMin, oldMax);
        const float newMin = std::clamp(zMin, kZMin, kZMax - 0.005f);
        const float newMax = std::clamp(zMax, kZMin + 0.005f, kZMax);
        if (newMax - newMin < 0.005f) return false;
        if (std::abs(oldMin - newMin) < 1.0e-6f && std::abs(oldMax - newMax) < 1.0e-6f)
        {
            return false;
        }
        SyncFrontExtents(newMin, newMax);
        presetIndex = -1;
        RebuildMesh();
        RefreshAutoCollisionBoxes();
        return true;
    }

    bool InsertTopPointAfter(const int index)
    {
        const int count = static_cast<int>(solid.topXY.size());
        if (index < 0 || index >= count) return false;
        const int next = (index + 1) % count;
        const BlueprintPoint3D a = solid.topXY[static_cast<std::size_t>(index)];
        const BlueprintPoint3D b = solid.topXY[static_cast<std::size_t>(next)];
        if (std::hypot(b.x - a.x, b.y - a.y) < 0.006f) return false;
        BlueprintPoint3D inserted{
            (a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f, 0.0f};
        inserted.x = SnapValue(inserted.x, snapEnabled, snapStep);
        inserted.y = SnapValue(inserted.y, snapEnabled, snapStep);
        solid.topXY.insert(solid.topXY.begin() + index + 1, inserted);
        selectedView = 0;
        selectedPoint = index + 1;
        SyncFrontXFromTop();
        presetIndex = -1;
        RebuildMesh();
        RefreshAutoCollisionBoxes();
        return true;
    }

    bool DeleteTopPoint(const int index)
    {
        if (index < 0 || index >= static_cast<int>(solid.topXY.size())
            || solid.topXY.size() <= 3)
        {
            return false;
        }
        solid.topXY.erase(solid.topXY.begin() + index);
        selectedView = 0;
        selectedPoint = std::min(index, static_cast<int>(solid.topXY.size()) - 1);
        SyncFrontXFromTop();
        presetIndex = -1;
        RebuildMesh();
        RefreshAutoCollisionBoxes();
        return true;
    }

    void SelectOrbitPreset(const int preset)
    {
        if (preset == 0)
        {
            ResetOrbit();
        }
        else if (preset == 1)
        {
            orbitYawDegrees = -90.0f;
            orbitPitchDegrees = 89.0f;
            orbitZoom = 1.08f;
        }
        else
        {
            orbitYawDegrees = -90.0f;
            orbitPitchDegrees = 1.0f;
            orbitZoom = 1.12f;
        }
    }

    bool DrawParams();
    void DrawPhysicsDesignPanel(bool& changed);
    void DrawBakePanel();
    void DrawTriggerBakeDiagnostics();
    void BakeTriggerFromCurrent(bool applyToPrototype);
    void BakeHammerFromCurrent(bool applyToPrototype);
    void SetupTriggerAnchorDemo();
    void DrawSimulationBar();
    void DrawWorkspace();
    void DrawSolidViewport(ImVec2 pos, ImVec2 size);
    void DrawContourEditor(ImVec2 pos, ImVec2 size, bool topView);
    void DrawFooter(ImVec2 pos, float width);
    void ApplyCaptureScenario(const std::string& scenario);
};

bool Blueprint3DWorkbench::Impl::DrawParams()
{
    EnsureInitialized();
    SyncActivePartToParts();
    bool changed = false;
    ImGui::TextColored({0.95f, 0.76f, 0.34f, 1.0f}, "三维蓝图 · 截面拉伸实体");
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled(
        "固定上视图 XY 决定截面，前视图 XZ 决定 Z 高度。拖动任一轮廓手柄时立即调用 "
        "BlueprintSolid3D 重建封闭三角网格。");
    ImGui::PopTextWrapPos();
    ImGui::Separator();

    ImGui::TextColored({0.46f, 0.82f, 0.96f, 1.0f}, "实体与示例");
    ImGui::TextColored({0.93f, 0.76f, 0.35f, 1.0f}, "三维零件装配 · %zu 个零件",
        parts.size());
    const std::vector<PartRecord> partRows = parts;
    for (int index = 0; index < static_cast<int>(partRows.size()); ++index)
    {
        const PartRecord& part = partRows[static_cast<std::size_t>(index)];
        ImGui::PushID(part.solid.id * 2131 + 17);
        char label[112];
        std::snprintf(label, sizeof(label), "#%d %s%s", part.solid.id,
            part.solid.name.c_str(), part.mechanism.fixed ? " · 固定" : "");
        if (ImGui::Selectable(label, index == activePartIndex, 0, {236.0f, 21.0f}))
        {
            SwitchActivePart(index);
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("删零件"))
        {
            const int removeIndex = index;
            ImGui::PopID();
            DeletePart(removeIndex);
            changed = true;
            break;
        }
        ImGui::PopID();
    }
    if (ImGui::Button("＋ 新建空白三维零件", {-1.0f, 28.0f}))
    {
        NewBlankSolid();
        changed = true;
    }
    ImGui::TextDisabled("追加到装配，不替换现有零件：160×140×50 mm 毛坯，4 个 XY 手柄，无预设连接");
    const char* presetItems[] = {
        "三叉机匣卡座", "L 形安装支架", "燕尾卡榫", "梯形枪机滑块",
        "简易三维扳机", "自定义（当前）"};
    int comboIndex = presetIndex >= 0 && presetIndex < 5 ? presetIndex : 5;
    ImGui::SetNextItemWidth(180.0f);
    if (ImGui::Combo("示例轮廓", &comboIndex, presetItems, 6))
    {
        presetIndex = comboIndex < 5 ? comboIndex : -1;
    }
    ImGui::SameLine();
    if (presetIndex < 0) ImGui::BeginDisabled();
    if (ImGui::Button("载入", {58.0f, 26.0f}))
    {
        LoadPreset(presetIndex);
        changed = true;
    }
    if (presetIndex < 0) ImGui::EndDisabled();

    ImGui::PushItemWidth(-1.0f);
    if (ImGui::InputText("##solid3d_name", nameBuffer.data(), nameBuffer.size()))
    {
        solid.name = nameBuffer.data();
        changed = true;
    }
    ImGui::PopItemWidth();
    ImGui::TextDisabled("实体名称（显示在上方名称栏与文件说明中）");

    ImGui::PushItemWidth(124.0f);
    if (ImGui::DragFloat("质量 kg", &solid.mass, 0.05f, 0.05f, 50.0f, "%.2f"))
    {
        MarkPhysicsDesignChanged();
        changed = true;
    }
    ImGui::PopItemWidth();

    ImGui::Separator();
    ImGui::TextColored({0.46f, 0.82f, 0.96f, 1.0f}, "轮廓吸附与选择");
    if (ImGui::Checkbox("吸附到 5 mm 网格", &snapEnabled)) changed = true;
    ImGui::SameLine();
    ImGui::TextDisabled("拖动时生效");

    if (selectedView == 0)
    {
        if (solid.topXY.empty()) return changed;
        selectedPoint = std::clamp(selectedPoint, 0, static_cast<int>(solid.topXY.size()) - 1);
        ImGui::TextColored({1.0f, 0.81f, 0.43f, 1.0f}, "当前编辑点 · 上视图 P%d / %d",
            selectedPoint, static_cast<int>(solid.topXY.size()) - 1);
        const BlueprintPoint3D point = solid.topXY[static_cast<std::size_t>(selectedPoint)];
        float pointX = point.x;
        float pointY = point.y;
        ImGui::PushItemWidth(116.0f);
        if (ImGui::DragFloat("X（向右）m", &pointX, 0.001f,
                kTopMinX, kTopMaxX, "%.3f"))
        {
            changed |= SetTopPoint(selectedPoint, pointX, pointY);
        }
        if (ImGui::DragFloat("Y（向上）m", &pointY, 0.001f,
                kTopMinY, kTopMaxY, "%.3f"))
        {
            changed |= SetTopPoint(selectedPoint, pointX, pointY);
        }
        ImGui::PopItemWidth();
        if (ImGui::Button("＋ 在选中点后插入顶点", {178.0f, 26.0f}))
        {
            changed |= InsertTopPointAfter(selectedPoint);
        }
        ImGui::SameLine();
        if (solid.topXY.size() <= 3) ImGui::BeginDisabled();
        if (ImGui::Button("删除点", {68.0f, 26.0f}))
        {
            changed |= DeleteTopPoint(selectedPoint);
        }
        if (solid.topXY.size() <= 3) ImGui::EndDisabled();
        ImGui::TextDisabled("画布：拖黄色手柄；双击轮廓边可插入点。");
    }
    else
    {
        float zMin = 0.0f, zMax = 0.0f;
        (void)ReadZExtents(zMin, zMax);
        ImGui::TextColored({0.46f, 0.82f, 0.96f, 1.0f}, "当前编辑 · 前视图 Z 高度");
        ImGui::PushItemWidth(116.0f);
        float newMin = zMin;
        float newMax = zMax;
        if (ImGui::DragFloat("底 Z（min）m", &newMin, 0.001f, kZMin, kZMax - 0.005f, "%.3f"))
        {
            if (newMin > newMax - 0.005f) newMin = newMax - 0.005f;
            changed |= SetZExtents(newMin, newMax);
        }
        if (ImGui::DragFloat("顶 Z（max）m", &newMax, 0.001f, kZMin + 0.005f, kZMax, "%.3f"))
        {
            if (newMax < newMin + 0.005f) newMax = newMin + 0.005f;
            changed |= SetZExtents(newMin, newMax);
        }
        ImGui::PopItemWidth();
        ImGui::TextDisabled("X 自动对齐上视图边界；上下边决定真实拉伸厚度。");
    }

    DrawPhysicsDesignPanel(changed);
    DrawBakePanel();

    ImGui::Separator();
    if (ImGui::CollapsingHeader("保存 / 导入三维装配 · v3 多零件"))
    {
        ImGui::PushItemWidth(-1.0f);
        ImGui::InputText("##solid3d_filename", fileNameBuffer.data(), fileNameBuffer.size());
        ImGui::PopItemWidth();
        if (ImGui::Button("保存实体", {92.0f, 27.0f}))
        {
            const std::string clean = SanitizeSolidFileName(fileNameBuffer.data());
            std::snprintf(fileNameBuffer.data(), fileNameBuffer.size(), "%s", clean.c_str());
            const std::filesystem::path target = solidFolder / clean;
            std::string error;
            SyncActivePartToParts();
            Blueprint3DWorkbenchDocument document;
            document.activePartId = parts[static_cast<std::size_t>(activePartIndex)].solid.id;
            for (const PartRecord& part : parts)
            {
                document.parts.push_back({part.solid.id, part.solid, part.mechanism});
            }
            if (SaveBlueprint3DWorkbenchDocumentFile(document, target, &error))
            {
                fileNotice = "已保存装配（" + std::to_string(parts.size()) + " 个零件）："
                    + target.filename().string();
                fileNoticeOk = true;
            }
            else
            {
                fileNotice = "保存实体失败：" + error;
                fileNoticeOk = false;
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("导入实体", {92.0f, 27.0f}))
        {
            const std::string clean = SanitizeSolidFileName(fileNameBuffer.data());
            std::snprintf(fileNameBuffer.data(), fileNameBuffer.size(), "%s", clean.c_str());
            const std::filesystem::path target = solidFolder / clean;
            Blueprint3DWorkbenchDocument document;
            std::string error;
            if (LoadBlueprint3DWorkbenchDocumentFile(document, target, &error))
            {
                parts.clear();
                for (Blueprint3DPhysicsBody& body : document.parts)
                {
                    float zMin = 0.0f, zMax = 0.0f;
                    (void)ReadZExtents(body.solid, zMin, zMax);
                    SyncFrontExtentsFor(body.solid, zMin, zMax);
                    parts.push_back({body.solid, body.mechanism});
                    blankPartSerial = std::max(blankPartSerial, body.id - 4000);
                }
                activePartIndex = FindPartIndexById(document.activePartId);
                if (activePartIndex < 0) activePartIndex = 0;
                solid = parts[static_cast<std::size_t>(activePartIndex)].solid;
                mechanism = parts[static_cast<std::size_t>(activePartIndex)].mechanism;
                CopyNameToBuffer();
                presetIndex = -1;
                selectedView = 0;
                selectedPoint = 0;
                dragView = dragPoint = -1;
                selectedBoxId = mechanism.boxes.empty() ? 0 : mechanism.boxes.front().id;
                selectedEndpointId = mechanism.endpoints.empty() ? 0 : mechanism.endpoints.front().id;
                selectedConnectionId = mechanism.connections.empty()
                    ? 0 : mechanism.connections.front().id;
                anchorEndpointId = selectedEndpointId;
                DefaultAnchorForEndpoint();
                ResetOrbit();
                autoCollisionBoxes = false;
                RebuildMesh();
                InvalidatePhysics();
                physicsNotice.clear();
                fileNotice = "已导入三维装配（" + std::to_string(parts.size()) + " 个零件）："
                    + target.filename().string();
                fileNoticeOk = true;
                changed = true;
            }
            else
            {
                fileNotice = "导入实体失败：" + error;
                fileNoticeOk = false;
            }
        }
        ImGui::TextDisabled("exports/solids/ · GUNFORGE_SOLID3D 3 多零件（兼容 v1/v2）");
        if (!fileNotice.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored(fileNoticeOk ? ImVec4{0.55f, 0.88f, 0.70f, 1.0f}
                                           : ImVec4{1.0f, 0.50f, 0.43f, 1.0f},
                "%s", fileNotice.c_str());
            ImGui::PopTextWrapPos();
        }
    }
    return changed;
}

void Blueprint3DWorkbench::Impl::DrawPhysicsDesignPanel(bool& changed)
{
    ImGui::Separator();
    ImGui::TextColored({0.43f, 0.93f, 0.67f, 1.0f}, "物理设计 · 3D 碰撞箱 / 端点 / 机架连接");
    if (scrollToPhysicsPanel)
    {
        ImGui::SetScrollHereY(0.02f);
        scrollToPhysicsPanel = false;
    }
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled(
        "三角网格实体接入真实 Jolt 世界：碰撞箱组成 3D 复合刚体，端点通过三维机架铰链、"
        "刚性杆或弹簧/阻尼器连接到静态机架。");
    ImGui::PopTextWrapPos();

    bool fixed = mechanism.fixed;
    if (ImGui::Checkbox("固定机架（静态体，不运动）", &fixed))
    {
        mechanism.fixed = fixed;
        MarkPhysicsDesignChanged();
        changed = true;
    }
    ImGui::SameLine();
    ImGui::TextDisabled("%s", mechanism.fixed ? "STATIC" : "DYNAMIC");

    ImGui::Separator();
    ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "碰撞箱（真实 Jolt 3D 复合形状）");
    if (ImGui::Checkbox("轮廓改形时自动细分碰撞箱", &autoCollisionBoxes))
    {
        if (autoCollisionBoxes && mesh)
        {
            (void)GenerateAutoCollisionBoxes(collisionCellSize);
            MarkPhysicsDesignChanged();
            physicsNotice = "已启用自动细分：碰撞箱随 XY/XZ 轮廓同步重建。";
        }
        else if (!autoCollisionBoxes)
        {
            autoCollisionBoxCount = 0;
            physicsNotice = "已切换为手动碰撞箱：当前箱子保持不变，可逐箱编辑。";
        }
        changed = true;
    }
    if (autoCollisionBoxes)
    {
        float cellMillimeters = collisionCellSize * 1000.0f;
        ImGui::SetNextItemWidth(96.0f);
        if (ImGui::DragFloat("细分间距 mm", &cellMillimeters, 0.5f, 5.0f, 30.0f, "%.1f mm"))
        {
            collisionCellSize = std::clamp(cellMillimeters * 0.001f, 0.005f, 0.030f);
            (void)GenerateAutoCollisionBoxes(collisionCellSize);
            MarkPhysicsDesignChanged();
            physicsNotice = "自动碰撞箱已按新的细分间距重建。";
            changed = true;
        }
        ImGui::SameLine();
        ImGui::TextDisabled("实际 %.1f mm · %d 箱", static_cast<double>(autoCollisionCellActual * 1000.0f),
            autoCollisionBoxCount);
        ImGui::TextDisabled("修改 XY 轮廓或 Z 高度时同步重建；每箱覆盖多边形内部的矩形单元。");
    }
    else
    {
        ImGui::TextDisabled("手动模式：%d 个碰撞箱；启用自动细分可随轮廓同步生成。",
            static_cast<int>(mechanism.boxes.size()));
    }
    if (ImGui::Button("仅用单个包围箱", {124.0f, 24.0f}) && mesh)
    {
        autoCollisionBoxes = false;
        autoCollisionBoxCount = 0;
        V3 lo{}, hi{};
        (void)MeshBounds(*mesh, lo, hi);
        BlueprintCollisionBox3D box;
        box.id = NextBoxId();
        box.center = {(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
        box.halfExtents = {
            std::max(0.01f, (hi.x - lo.x) * 0.5f),
            std::max(0.01f, (hi.y - lo.y) * 0.5f),
            std::max(0.01f, (hi.z - lo.z) * 0.5f)};
        mechanism.boxes.clear();
        mechanism.boxes.push_back(box);
        selectedBoxId = box.id;
        MarkPhysicsDesignChanged();
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("＋ 小箱", {62.0f, 24.0f}) && mesh)
    {
        autoCollisionBoxes = false;
        autoCollisionBoxCount = 0;
        V3 lo{}, hi{};
        (void)MeshBounds(*mesh, lo, hi);
        BlueprintCollisionBox3D box;
        box.id = NextBoxId();
        box.center = mesh->centroid;
        box.halfExtents = {
            std::max(0.008f, (hi.x - lo.x) * 0.25f),
            std::max(0.008f, (hi.y - lo.y) * 0.25f),
            std::max(0.006f, (hi.z - lo.z) * 0.35f)};
        mechanism.boxes.push_back(box);
        selectedBoxId = box.id;
        MarkPhysicsDesignChanged();
        changed = true;
    }
    if (mechanism.boxes.empty())
    {
        ImGui::TextColored({1.0f, 0.65f, 0.42f, 1.0f}, "没有碰撞箱 → 实体不能参与 Jolt 求解");
    }
    const std::vector<BlueprintCollisionBox3D> boxes = mechanism.boxes;
    for (const BlueprintCollisionBox3D& copy : boxes)
    {
        ImGui::PushID(copy.id * 7919 + 3);
        char label[96];
        std::snprintf(label, sizeof(label), "箱 #%d  %.3f × %.3f × %.3f",
            copy.id, static_cast<double>(copy.halfExtents.x * 2.0f),
            static_cast<double>(copy.halfExtents.y * 2.0f),
            static_cast<double>(copy.halfExtents.z * 2.0f));
        if (ImGui::Selectable(label, selectedBoxId == copy.id, 0, {218.0f, 21.0f}))
        {
            selectedBoxId = copy.id;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("删"))
        {
            autoCollisionBoxes = false;
            autoCollisionBoxCount = 0;
            for (auto it = mechanism.boxes.begin(); it != mechanism.boxes.end(); ++it)
            {
                if (it->id == copy.id)
                {
                    mechanism.boxes.erase(it);
                    break;
                }
            }
            if (selectedBoxId == copy.id) selectedBoxId = 0;
            MarkPhysicsDesignChanged();
            changed = true;
            ImGui::PopID();
            break;
        }
        if (selectedBoxId == copy.id)
        {
            BlueprintCollisionBox3D* box = FindBox(copy.id);
            if (box != nullptr)
            {
                float cx = box->center.x, cy = box->center.y, cz = box->center.z;
                float hx = box->halfExtents.x, hy = box->halfExtents.y, hz = box->halfExtents.z;
                bool localChanged = false;
                ImGui::PushItemWidth(70.0f);
                localChanged |= ImGui::DragFloat("X##boxCX", &cx, 0.002f, -0.6f, 0.9f, "%.3f");
                ImGui::SameLine();
                localChanged |= ImGui::DragFloat("Y##boxCY", &cy, 0.002f, -0.6f, 0.9f, "%.3f");
                ImGui::SameLine();
                localChanged |= ImGui::DragFloat("Z##boxCZ", &cz, 0.002f, -0.4f, 0.4f, "%.3f");
                localChanged |= ImGui::DragFloat("HX##boxHX", &hx, 0.002f, 0.004f, 0.60f, "%.3f");
                ImGui::SameLine();
                localChanged |= ImGui::DragFloat("HY##boxHY", &hy, 0.002f, 0.004f, 0.60f, "%.3f");
                ImGui::SameLine();
                localChanged |= ImGui::DragFloat("HZ##boxHZ", &hz, 0.002f, 0.004f, 0.40f, "%.3f");
                ImGui::PopItemWidth();
                if (localChanged)
                {
                    autoCollisionBoxes = false;
                    autoCollisionBoxCount = 0;
                    box->center = {std::clamp(cx, -0.6f, 0.9f), std::clamp(cy, -0.6f, 0.9f),
                        std::clamp(cz, -0.4f, 0.4f)};
                    box->halfExtents = {std::clamp(hx, 0.004f, 0.60f),
                        std::clamp(hy, 0.004f, 0.60f), std::clamp(hz, 0.004f, 0.40f)};
                    MarkPhysicsDesignChanged();
                    changed = true;
                }
            }
        }
        ImGui::PopID();
    }

    ImGui::Separator();
    ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "端点（三维铰链 / 连接位置）");
    if (ImGui::Button("＋ 添加端点（网格中心）", {180.0f, 24.0f}) && mesh)
    {
        Blueprint3DEndpoint endpoint;
        endpoint.id = NextEndpointId();
        endpoint.position = mesh->centroid;
        mechanism.endpoints.push_back(endpoint);
        selectedEndpointId = endpoint.id;
        anchorEndpointId = endpoint.id;
        DefaultAnchorForEndpoint();
        MarkPhysicsDesignChanged();
        changed = true;
    }
    if (mechanism.endpoints.empty())
    {
        ImGui::TextDisabled("还没有端点：添加后可建立机架铰链、刚性杆或弹簧。");
    }
    const std::vector<Blueprint3DEndpoint> endpoints = mechanism.endpoints;
    for (const Blueprint3DEndpoint& copy : endpoints)
    {
        ImGui::PushID(copy.id * 3571 + 11);
        char label[96];
        std::snprintf(label, sizeof(label), "端点 #%d  (%.3f, %.3f, %.3f)",
            copy.id, static_cast<double>(copy.position.x),
            static_cast<double>(copy.position.y), static_cast<double>(copy.position.z));
        if (ImGui::Selectable(label, selectedEndpointId == copy.id, 0, {246.0f, 21.0f}))
        {
            selectedEndpointId = copy.id;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("删端"))
        {
            for (auto it = mechanism.endpoints.begin(); it != mechanism.endpoints.end(); ++it)
            {
                if (it->id == copy.id)
                {
                    mechanism.endpoints.erase(it);
                    break;
                }
            }
            for (auto it = mechanism.connections.begin(); it != mechanism.connections.end();)
            {
                if (it->endpointId == copy.id) it = mechanism.connections.erase(it);
                else ++it;
            }
            if (selectedEndpointId == copy.id) selectedEndpointId = 0;
            if (anchorEndpointId == copy.id) anchorEndpointId = 0;
            if (selectedConnectionId != 0 && FindConnection(selectedConnectionId) == nullptr)
            {
                selectedConnectionId = 0;
            }
            MarkPhysicsDesignChanged();
            changed = true;
            ImGui::PopID();
            break;
        }
        if (selectedEndpointId == copy.id)
        {
            Blueprint3DEndpoint* endpoint = FindEndpoint(copy.id);
            if (endpoint != nullptr)
            {
                float ex = endpoint->position.x, ey = endpoint->position.y, ez = endpoint->position.z;
                bool localChanged = false;
                ImGui::PushItemWidth(70.0f);
                localChanged |= ImGui::DragFloat("X##epX", &ex, 0.002f, -0.05f, 0.45f, "%.3f");
                ImGui::SameLine();
                localChanged |= ImGui::DragFloat("Y##epY", &ey, 0.002f, -0.05f, 0.36f, "%.3f");
                ImGui::SameLine();
                localChanged |= ImGui::DragFloat("Z##epZ", &ez, 0.002f, -0.12f, 0.28f, "%.3f");
                ImGui::PopItemWidth();
                if (localChanged)
                {
                    endpoint->position = {std::clamp(ex, -0.05f, 0.45f),
                        std::clamp(ey, -0.05f, 0.36f), std::clamp(ez, -0.12f, 0.28f)};
                    MarkPhysicsDesignChanged();
                    changed = true;
                }
            }
        }
        ImGui::PopID();
    }

    ImGui::Separator();
    ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f},
        "新建装配连接（选中端点 → 静态机架或另一三维零件）");
    if (mechanism.endpoints.empty())
    {
        ImGui::TextDisabled("先添加端点，再创建机架连接。");
    }
    else
    {
        if (FindEndpoint(selectedEndpointId) == nullptr)
        {
            selectedEndpointId = mechanism.endpoints.front().id;
        }
        if (anchorEndpointId != selectedEndpointId)
        {
            anchorEndpointId = selectedEndpointId;
            DefaultAnchorForEndpoint();
        }
        const Blueprint3DEndpoint* selectedEndpoint = FindEndpoint(selectedEndpointId);
        if (selectedEndpoint != nullptr)
        {
            ImGui::TextDisabled("起点：零件 #%d 端点 #%d  (%.3f, %.3f, %.3f)", solid.id,
                selectedEndpoint->id,
                static_cast<double>(selectedEndpoint->position.x),
                static_cast<double>(selectedEndpoint->position.y),
                static_cast<double>(selectedEndpoint->position.z));
            if (newConnectionTargetPartIndex == activePartIndex
                || newConnectionTargetPartIndex >= static_cast<int>(parts.size()))
            {
                newConnectionTargetPartIndex = -1;
                newConnectionTargetEndpointId = 0;
            }
            const bool hasTarget = newConnectionTargetPartIndex >= 0;
            char targetLabel[112] = "静态机架";
            if (hasTarget)
            {
                const PartRecord& target = parts[static_cast<std::size_t>(newConnectionTargetPartIndex)];
                std::snprintf(targetLabel, sizeof(targetLabel), "#%d %s",
                    target.solid.id, target.solid.name.c_str());
            }
            ImGui::SetNextItemWidth(180.0f);
            if (ImGui::BeginCombo("连接目标##newConnTarget", targetLabel))
            {
                if (ImGui::Selectable("静态机架", !hasTarget))
                {
                    newConnectionTargetPartIndex = -1;
                    newConnectionTargetEndpointId = 0;
                }
                for (int index = 0; index < static_cast<int>(parts.size()); ++index)
                {
                    if (index == activePartIndex) continue;
                    const PartRecord& candidate = parts[static_cast<std::size_t>(index)];
                    char candidateLabel[112];
                    std::snprintf(candidateLabel, sizeof(candidateLabel), "#%d %s",
                        candidate.solid.id, candidate.solid.name.c_str());
                    ImGui::PushID(candidate.solid.id);
                    if (ImGui::Selectable(candidateLabel,
                            newConnectionTargetPartIndex == index))
                    {
                        newConnectionTargetPartIndex = index;
                        newConnectionTargetEndpointId = candidate.mechanism.endpoints.empty()
                            ? 0 : candidate.mechanism.endpoints.front().id;
                    }
                    ImGui::PopID();
                }
                ImGui::EndCombo();
            }
            ImGui::SetNextItemWidth(180.0f);
            (void)ImGui::Combo("类型##newConnKind", &newConnectionKind,
                "铰链\0刚性杆\0弹簧\0");
            if (newConnectionKind == 0)
            {
                ImGui::SetNextItemWidth(138.0f);
                (void)ImGui::Combo("铰链轴##newConnAxis", &newConnectionAxis,
                    "绕 X 轴\0绕 Y 轴\0绕 Z 轴\0");
            }

            const Blueprint3DEndpoint* targetEndpoint = nullptr;
            bool targetUsable = hasTarget;
            if (hasTarget)
            {
                PartRecord& target = parts[static_cast<std::size_t>(newConnectionTargetPartIndex)];
                ImGui::TextDisabled("目标：零件 #%d %s", target.solid.id, target.solid.name.c_str());
                if (!target.mechanism.endpoints.empty())
                {
                    bool endpointFound = false;
                    for (const Blueprint3DEndpoint& endpoint : target.mechanism.endpoints)
                    {
                        if (endpoint.id == newConnectionTargetEndpointId)
                        {
                            targetEndpoint = &endpoint;
                            endpointFound = true;
                            break;
                        }
                    }
                    if (!endpointFound)
                    {
                        newConnectionTargetEndpointId = target.mechanism.endpoints.front().id;
                        targetEndpoint = &target.mechanism.endpoints.front();
                    }
                    char endpointLabel[64];
                    std::snprintf(endpointLabel, sizeof(endpointLabel), "E%d  (%.3f, %.3f, %.3f)",
                        targetEndpoint->id, static_cast<double>(targetEndpoint->position.x),
                        static_cast<double>(targetEndpoint->position.y),
                        static_cast<double>(targetEndpoint->position.z));
                    ImGui::SetNextItemWidth(180.0f);
                    if (ImGui::BeginCombo("目标端点##newConnTargetEndpoint", endpointLabel))
                    {
                        for (const Blueprint3DEndpoint& endpoint : target.mechanism.endpoints)
                        {
                            char option[64];
                            std::snprintf(option, sizeof(option), "E%d  (%.3f, %.3f, %.3f)",
                                endpoint.id, static_cast<double>(endpoint.position.x),
                                static_cast<double>(endpoint.position.y),
                                static_cast<double>(endpoint.position.z));
                            if (ImGui::Selectable(option,
                                    endpoint.id == newConnectionTargetEndpointId))
                            {
                                newConnectionTargetEndpointId = endpoint.id;
                            }
                        }
                        ImGui::EndCombo();
                    }
                }
                else
                {
                    ImGui::TextColored({1.0f, 0.65f, 0.42f, 1.0f},
                        "目标零件还没有端点：先点下方镜像按钮，或切换零件添加端点。");
                }
                if (ImGui::SmallButton("＋ 在目标零件镜像源端点"))
                {
                    SyncActivePartToParts();
                    PartRecord& syncTarget = parts[static_cast<std::size_t>(
                        newConnectionTargetPartIndex)];
                    int mirroredId = 1;
                    for (const Blueprint3DEndpoint& endpoint : syncTarget.mechanism.endpoints)
                    {
                        mirroredId = std::max(mirroredId, endpoint.id + 1);
                    }
                    syncTarget.mechanism.endpoints.push_back(
                        {mirroredId, selectedEndpoint->position});
                    newConnectionTargetEndpointId = mirroredId;
                    targetEndpoint = &syncTarget.mechanism.endpoints.back();
                    targetUsable = true;
                    MarkPhysicsDesignChanged();
                    physicsNotice = "已在目标零件 #" + std::to_string(syncTarget.solid.id)
                        + " 镜像端点 E" + std::to_string(mirroredId)
                        + "：与源端点坐标完全一致。";
                    changed = true;
                }
                if (!target.mechanism.endpoints.empty()) targetUsable = true;
            }

            if (!hasTarget)
            {
                if (newConnectionKind != 0)
                {
                    ImGui::PushItemWidth(70.0f);
                    (void)ImGui::DragFloat("X##newAnchorX", &newConnectionAnchor.x, 0.002f,
                        -0.2f, 0.8f, "%.3f");
                    ImGui::SameLine();
                    (void)ImGui::DragFloat("Y##newAnchorY", &newConnectionAnchor.y, 0.002f,
                        -0.2f, 0.8f, "%.3f");
                    ImGui::SameLine();
                    (void)ImGui::DragFloat("Z##newAnchorZ", &newConnectionAnchor.z, 0.002f,
                        -0.15f, 0.55f, "%.3f");
                    ImGui::PopItemWidth();
                    ImGui::TextDisabled("机架锚点世界坐标（X / Y / Z）");
                }
                else
                {
                    ImGui::TextDisabled("端点即机架销轴；重力沿 -Z，绕 X/Y 轴会摆动，Z 轴为竖直回转。");
                }
            }
            else if (newConnectionKind == 0 && targetEndpoint != nullptr)
            {
                const float separation = Length(
                    ToV3(targetEndpoint->position) - ToV3(selectedEndpoint->position));
                ImGui::TextColored(separation <= 0.015f
                        ? ImVec4{0.55f, 0.88f, 0.70f, 1.0f}
                        : ImVec4{1.0f, 0.65f, 0.42f, 1.0f},
                    "跨零件铰链需要两端点重合：当前相距 %.3f m%s",
                    static_cast<double>(separation),
                    separation <= 0.015f ? "" : "（请镜像源端点）");
            }
            if (newConnectionKind != 0)
            {
                if (newConnectionKind == 2)
                {
                    ImGui::PushItemWidth(76.0f);
                    (void)ImGui::DragFloat("L0##newSpringRest", &newSpringRestLength, 0.002f,
                        0.01f, 0.8f, "%.3f");
                    ImGui::SameLine();
                    (void)ImGui::DragFloat("k##newSpringK", &newSpringStiffness, 0.5f,
                        0.0f, 500.0f, "%.1f");
                    ImGui::SameLine();
                    (void)ImGui::DragFloat("c##newSpringC", &newSpringDamping, 0.1f,
                        0.0f, 50.0f, "%.2f");
                    ImGui::PopItemWidth();
                    ImGui::TextDisabled("L0 自然长度 / k N·m⁻¹ / c N·s·m⁻¹");
                }
                else if (hasTarget)
                {
                    ImGui::TextDisabled("跨零件刚性杆长度在创建时按 3D 两端点距离确定。");
                }
            }
            if (ImGui::Button("＋ 创建连接", {112.0f, 26.0f}))
            {
                Blueprint3DConnection connection;
                connection.id = NextConnectionId();
                connection.kind = static_cast<Blueprint3DConnectionKind>(newConnectionKind);
                connection.endpointId = selectedEndpoint->id;
                connection.axis = newConnectionAxis;
                V3 endPosition = ToV3(newConnectionAnchor);
                bool crossPartOk = true;
                if (hasTarget)
                {
                    if (!targetUsable || targetEndpoint == nullptr)
                    {
                        crossPartOk = false;
                        physicsNotice = "创建失败：目标零件没有可用端点。";
                    }
                    else
                    {
                        connection.targetPartId =
                            parts[static_cast<std::size_t>(newConnectionTargetPartIndex)].solid.id;
                        connection.targetEndpointId = targetEndpoint->id;
                        endPosition = ToV3(targetEndpoint->position);
                    }
                }
                if (crossPartOk)
                {
                    if (connection.kind == Blueprint3DConnectionKind::Hinge)
                    {
                        if (hasTarget && Length(endPosition
                                - ToV3(selectedEndpoint->position)) > 0.015f)
                        {
                            crossPartOk = false;
                            physicsNotice = "创建失败：跨零件铰链两端点必须重合；请点“镜像源端点”。";
                        }
                        connection.anchor = ToPoint(endPosition);
                        connection.restLength = 0.0f;
                        connection.stiffness = 0.0f;
                        connection.damping = 0.0f;
                    }
                    else if (connection.kind == Blueprint3DConnectionKind::RigidLink)
                    {
                        connection.anchor = ToPoint(endPosition);
                        connection.restLength = Length(
                            endPosition - ToV3(selectedEndpoint->position));
                        connection.stiffness = 0.0f;
                        connection.damping = 0.0f;
                    }
                    else
                    {
                        connection.anchor = ToPoint(endPosition);
                        connection.restLength = std::clamp(newSpringRestLength, 0.01f, 0.80f);
                        connection.stiffness = std::clamp(newSpringStiffness, 0.0f, 500.0f);
                        connection.damping = std::clamp(newSpringDamping, 0.0f, 50.0f);
                    }
                    if (connection.kind != Blueprint3DConnectionKind::Hinge
                        && !(connection.restLength > 0.005f))
                    {
                        crossPartOk = false;
                        physicsNotice = "创建失败：刚性杆/弹簧的锚点不能与起点重合。";
                    }
                }
                if (!crossPartOk)
                {
                    // physicsNotice already explains the rejected connection.
                }
                else
                {
                    mechanism.connections.push_back(connection);
                    selectedConnectionId = connection.id;
                    MarkPhysicsDesignChanged();
                    physicsNotice = "已创建 " + std::string(ToString(connection.kind))
                        + " #" + std::to_string(connection.id)
                        + (connection.targetPartId == 0 ? " → 静态机架"
                            : " → 零件 #" + std::to_string(connection.targetPartId)
                                + ":E" + std::to_string(connection.targetEndpointId));
                    changed = true;
                }
            }
        }
    }

    ImGui::Separator();
    ImGui::TextColored({0.62f, 0.80f, 0.96f, 1.0f}, "机架连接列表（启用 / 参数）");
    if (mechanism.connections.empty())
    {
        ImGui::TextDisabled("还没有连接：上面的端点可以固定为铰链，或连接到带参数的机架锚点。");
    }
    const std::vector<Blueprint3DConnection> connections = mechanism.connections;
    for (const Blueprint3DConnection& copy : connections)
    {
        ImGui::PushID(copy.id * 8123 + 5);
        bool enabled = copy.enabled;
        if (ImGui::Checkbox("##connEnabled", &enabled))
        {
            if (Blueprint3DConnection* connection = FindConnection(copy.id))
            {
                connection->enabled = enabled;
                MarkPhysicsDesignChanged();
                changed = true;
            }
        }
        ImGui::SameLine();
        char label[128];
        if (copy.targetPartId == 0)
        {
            std::snprintf(label, sizeof(label), "%s #%d · E%d → 机架",
                ToString(copy.kind), copy.id, copy.endpointId);
        }
        else
        {
            std::snprintf(label, sizeof(label), "%s #%d · E%d → #%d:E%d",
                ToString(copy.kind), copy.id, copy.endpointId,
                copy.targetPartId, copy.targetEndpointId);
        }
        if (ImGui::Selectable(label, selectedConnectionId == copy.id, 0, {186.0f, 21.0f}))
        {
            selectedConnectionId = copy.id;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("删连接"))
        {
            for (auto it = mechanism.connections.begin(); it != mechanism.connections.end(); ++it)
            {
                if (it->id == copy.id)
                {
                    mechanism.connections.erase(it);
                    break;
                }
            }
            if (selectedConnectionId == copy.id) selectedConnectionId = 0;
            MarkPhysicsDesignChanged();
            changed = true;
            ImGui::PopID();
            break;
        }
        if (selectedConnectionId == copy.id)
        {
            Blueprint3DConnection* connection = FindConnection(copy.id);
            if (connection != nullptr)
            {
                bool localChanged = false;
                if (connection->kind == Blueprint3DConnectionKind::Hinge)
                {
                    int axis = connection->axis;
                    ImGui::SetNextItemWidth(128.0f);
                    if (ImGui::Combo("轴##connAxis", &axis, "X 轴\0Y 轴\0Z 轴\0"))
                    {
                        connection->axis = std::clamp(axis, 0, 2);
                        localChanged = true;
                    }
                }
                else
                {
                    if (connection->targetPartId == 0)
                    {
                        float ax = connection->anchor.x, ay = connection->anchor.y,
                            az = connection->anchor.z;
                        ImGui::PushItemWidth(70.0f);
                        localChanged |= ImGui::DragFloat("X##connAX", &ax, 0.002f,
                            -0.2f, 0.8f, "%.3f");
                        ImGui::SameLine();
                        localChanged |= ImGui::DragFloat("Y##connAY", &ay, 0.002f,
                            -0.2f, 0.8f, "%.3f");
                        ImGui::SameLine();
                        localChanged |= ImGui::DragFloat("Z##connAZ", &az, 0.002f,
                            -0.15f, 0.55f, "%.3f");
                        ImGui::PopItemWidth();
                        if (localChanged)
                        {
                            connection->anchor = {std::clamp(ax, -0.2f, 0.8f),
                                std::clamp(ay, -0.2f, 0.8f), std::clamp(az, -0.15f, 0.55f)};
                        }
                    }
                    else
                    {
                        ImGui::TextDisabled("跨零件连接 → 零件 #%d 端点 E%d；位置由两端点决定。",
                            connection->targetPartId, connection->targetEndpointId);
                    }
                    if (connection->kind == Blueprint3DConnectionKind::RigidLink)
                    {
                        float length = connection->restLength;
                        ImGui::PushItemWidth(96.0f);
                        if (ImGui::DragFloat("杆长 L##connLen", &length, 0.002f,
                                0.005f, 0.80f, "%.3f"))
                        {
                            connection->restLength = std::clamp(length, 0.005f, 0.80f);
                            localChanged = true;
                        }
                        ImGui::PopItemWidth();
                    }
                    else
                    {
                        float rest = connection->restLength;
                        float stiffness = connection->stiffness;
                        float damping = connection->damping;
                        ImGui::PushItemWidth(76.0f);
                        bool springChanged = false;
                        springChanged |= ImGui::DragFloat("L0##connRest", &rest, 0.002f,
                            0.005f, 0.8f, "%.3f");
                        ImGui::SameLine();
                        springChanged |= ImGui::DragFloat("k##connK", &stiffness, 0.5f,
                            0.0f, 500.0f, "%.1f");
                        ImGui::SameLine();
                        springChanged |= ImGui::DragFloat("c##connC", &damping, 0.1f,
                            0.0f, 50.0f, "%.2f");
                        ImGui::PopItemWidth();
                        if (springChanged)
                        {
                            connection->restLength = std::clamp(rest, 0.005f, 0.80f);
                            connection->stiffness = std::clamp(stiffness, 0.0f, 500.0f);
                            connection->damping = std::clamp(damping, 0.0f, 50.0f);
                            localChanged = true;
                        }
                    }
                }
                if (localChanged)
                {
                    MarkPhysicsDesignChanged();
                    changed = true;
                }
            }
        }
        ImGui::PopID();
    }

    if (!physicsNotice.empty())
    {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored({0.95f, 0.80f, 0.45f, 1.0f}, "%s", physicsNotice.c_str());
        ImGui::PopTextWrapPos();
    }
    ImGui::TextDisabled("Jolt 480 Hz · 真实 3D 复合碰撞刚体 / 铰链 / 距离约束 / 端部弹簧力");
}

void Blueprint3DWorkbench::Impl::BakeTriggerFromCurrent(const bool applyToPrototype)
{
    bakeTriggerNotice.clear();
    triggerBakeVisual = TriggerBakeVisual{};
    physicsRunning = false;
    physicsWorldReady = false;
    physics.SetRunning(false);
    SyncActivePartToParts();
    const int activePartId = parts[static_cast<std::size_t>(activePartIndex)].solid.id;
    const std::vector<Blueprint3DPhysicsBody> bodies = CollectPhysicsBodies();
    PaintedPartAssembly projected;
    Blueprint3DPlanarProjection projection;
    std::string error;
    if (!BuildPlanarized2DAssembly(bodies, projected, projection, &error))
    {
        triggerBakeVisual.projectionOk = false;
        triggerBakeVisual.projectionError = error;
        bakeTriggerNotice = "扳机烘焙失败：" + error;
        return;
    }
    const auto projectedPart = projection.partIds.find(activePartId);
    if (projectedPart == projection.partIds.end())
    {
        triggerBakeVisual.projectionOk = false;
        triggerBakeVisual.projectionError = "当前零件未生成二维投影";
        bakeTriggerNotice = "扳机烘焙失败：当前零件未生成二维投影";
        return;
    }
    triggerBakeVisual.projectionOk = true;
    const int projectedPartId = projectedPart->second;
    TriggerDesign profile = MakeBlueprintTriggerDesign();
    std::optional<TriggerBehaviorPackage> baked;
    float usedForce = bakeTriggerFingerForce;
    for (const float multiplier : {1.0f, 2.0f, 4.0f, 8.0f, 16.0f, 32.0f})
    {
        usedForce = bakeTriggerFingerForce * multiplier;
        TriggerBakeDiagnostics diagnostics;
        baked = BakeBlueprintTriggerBehaviorFromAssembly(projected, projectedPartId, 0,
            bakeTriggerPullDegrees * 3.14159265f / 180.0f,
            bakeTriggerBreakProgress, usedForce, &profile, &error, &diagnostics);
        triggerBakeVisual.preflight = diagnostics;
        const bool readyToSimulate = diagnostics.readyToSimulate;
        if (readyToSimulate)
        {
            TriggerBakeAttempt attempt;
            attempt.fingerForce = usedForce;
            attempt.success = baked.has_value();
            attempt.error = baked.has_value() ? std::string{} : error;
            attempt.diagnostics = diagnostics;
            triggerBakeVisual.attempts.push_back(std::move(attempt));
        }
        if (baked) break;
        if (!readyToSimulate) break;
    }
    if (!baked)
    {
        bakeTriggerNotice = "投影扳机烘焙失败：" + error;
        return;
    }
    char message[256];
    std::snprintf(message, sizeof(message),
        "投影扳机烘焙成功 · 0x%08X · %zu 帧 / %.3f s · 指尖力 %.1f N",
        baked->designHash, baked->frames.size(),
        static_cast<double>(baked->durationSeconds), static_cast<double>(usedForce));
    bakeTriggerNotice = message;
    pendingTriggerPackage = *baked;
    pendingApplyTrigger = applyToPrototype;
    pendingBakeMessage = bakeTriggerNotice;
    pendingBakeSuccess = true;
    bakeTriggerNotice += applyToPrototype
        ? " · 将替换原型扳机" : " · 已写入扳机页可预览/导出";
}

void Blueprint3DWorkbench::Impl::BakeHammerFromCurrent(const bool applyToPrototype)
{
    bakeHammerNotice.clear();
    physicsRunning = false;
    physicsWorldReady = false;
    physics.SetRunning(false);
    SyncActivePartToParts();
    const int activePartId = parts[static_cast<std::size_t>(activePartIndex)].solid.id;
    const std::vector<Blueprint3DPhysicsBody> bodies = CollectPhysicsBodies();
    PaintedPartAssembly projected;
    Blueprint3DPlanarProjection projection;
    std::string error;
    if (!BuildPlanarized2DAssembly(bodies, projected, projection, &error))
    {
        bakeHammerNotice = "击锤烘焙失败：" + error;
        return;
    }
    const auto projectedPart = projection.partIds.find(activePartId);
    if (projectedPart == projection.partIds.end())
    {
        bakeHammerNotice = "击锤烘焙失败：当前零件未生成二维投影";
        return;
    }
    const int projectedPartId = projectedPart->second;
    HammerDesign profile{};
    auto baked = BakeBlueprintHammerBehaviorFromAssembly(projected, projectedPartId,
        bakeHammerStiffness, bakeHammerDamping,
        bakeHammerSweepDegrees * 3.14159265f / 180.0f,
        bakeHammerHoldSeconds, bakeHammerSettleSeconds, &profile, &error);
    if (!baked)
    {
        bakeHammerNotice = "投影击锤烘焙失败：" + error;
        return;
    }
    char message[256];
    std::snprintf(message, sizeof(message),
        "投影击锤烘焙成功 · 0x%08X · %zu 帧 / %.3f s",
        baked->designHash, baked->frames.size(),
        static_cast<double>(baked->durationSeconds));
    bakeHammerNotice = message;
    pendingHammerPackage = *baked;
    pendingApplyHammer = applyToPrototype;
    pendingBakeMessage = bakeHammerNotice;
    pendingBakeSuccess = true;
    bakeHammerNotice += applyToPrototype
        ? " · 将替换原型击锤" : " · 已写入击锤页可预览/导出";
}

void Blueprint3DWorkbench::Impl::DrawTriggerBakeDiagnostics()
{
    const TriggerBakeVisual& visual = triggerBakeVisual;
    const TriggerBakeDiagnostics& d = visual.preflight;
    const bool hasData = visual.projectionOk || !visual.projectionError.empty()
        || d.triggerPartId != 0 || !visual.attempts.empty();
    if (!hasData) return;

    ImGui::Separator();
    ImGui::TextColored({0.58f, 0.86f, 1.0f, 1.0f}, "烘焙诊断 · 可视化");
    if (scrollToBakeDiagnosticsNext)
    {
        ImGui::SetScrollHereY(0.02f);
        scrollToBakeDiagnosticsNext = false;
    }

    if (!visual.projectionOk)
    {
        ImGui::TextColored({1.0f, 0.55f, 0.45f, 1.0f},
            "✗ 三维装配 → XY 投影失败");
        if (!visual.projectionError.empty())
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextDisabled("%s", visual.projectionError.c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::TextDisabled("先修正投影错误（常见：某零件无有效网格/碰撞箱，或跨零件弹簧在 XY 投影长度为 0）。");
        return;
    }

    ImGui::TextColored({0.55f, 0.89f, 0.68f, 1.0f},
        "✓ 三维装配 → XY 投影成功（%zu 个零件）", parts.size());
    bool blocked = false;
    const auto issueRow = [&](const bool ok, const char* label) {
        if (blocked)
        {
            ImGui::TextDisabled("· %s — 未检查（先修复上方）", label);
            return;
        }
        if (ok)
        {
            ImGui::TextColored({0.55f, 0.89f, 0.68f, 1.0f}, "✓ %s", label);
        }
        else
        {
            ImGui::TextColored({1.0f, 0.52f, 0.43f, 1.0f}, "✗ %s ← 先修这里", label);
            blocked = true;
        }
    };
    issueRow(d.triggerPartFound, "找到当前选中的烘焙零件");
    issueRow(d.hasCollisionBoxes, "当前零件有碰撞箱");
    issueRow(d.triggerMovable, "当前零件不是固定件（可转动）");
    issueRow(d.hasFrameHinge, "存在启用的机架铰链 → 枢轴");
    issueRow(d.hasReturnSpring, "存在启用的回位弹簧（任一端接当前零件）");
    issueRow(d.restPoseValid, "初始姿态角约 0（无残余转动）");
    issueRow(d.pressEndpointValid, "按压端点有效：非枢轴且离枢轴 ≥ 0.05 m");
    issueRow(d.profileValid, "设计参数有效（扣压角 / Break / 指尖力范围）");

    const char* advice = nullptr;
    if (!d.triggerPartFound) advice = "确认当前选中的实体确实生成了二维投影零件。";
    else if (!d.hasCollisionBoxes) advice = "在“三维碰撞箱”区域添加或自动细分出至少一个碰撞箱。";
    else if (!d.triggerMovable) advice = "取消当前扳机零件的“固定机架”勾选；可以只把新加的固定座保持为固定。";
    else if (!d.hasFrameHinge) advice = "回到端点/连接构建器：创建铰链，连接目标选“静态机架”。这个铰链端点就是枢轴。";
    else if (!d.hasReturnSpring) advice = "创建启用的弹簧，并让弹簧的任一端连接当前扳机零件；另一端接静态机架或固定零件。";
    else if (!d.restPoseValid) advice = "运行松解后先点“重置姿态”，让扳机回到设计初始角度再烘焙，避免带残余转动角度。";
    else if (!d.pressEndpointValid) advice = "在当前扳机上添加端点并把它放在按压面，确保它离枢轴至少 0.05 m；有多个非枢轴端点时，烘焙器选离枢轴最远的那个。";
    else if (!d.profileValid) advice = "检查烘焙面板参数：扣压角需在 5..80°，Break 在 0.06..0.94，指尖力 > 0。";
    if (advice != nullptr)
    {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored({0.96f, 0.76f, 0.38f, 1.0f}, "下一步：%s", advice);
        ImGui::PopTextWrapPos();
    }

    if (d.pressEndpointValid)
    {
        ImGui::TextDisabled("枢轴 E%d (%.3f, %.3f) → 按压 E%d (%.3f, %.3f) · 杠杆 %.3f m",
            d.pivotEndpointId, static_cast<double>(d.pivotX), static_cast<double>(d.pivotY),
            d.pressEndpointId, static_cast<double>(d.pressX), static_cast<double>(d.pressY),
            static_cast<double>(d.leverLength));
        const float canvasWidth = std::max(180.0f, ImGui::GetContentRegionAvail().x);
        const float canvasHeight = 122.0f;
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        ImGui::Dummy({canvasWidth, canvasHeight});
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(origin, {origin.x + canvasWidth, origin.y + canvasHeight},
            Rgba(7, 15, 26, 235), 4.0f);
        draw->AddRect(origin, {origin.x + canvasWidth, origin.y + canvasHeight},
            Rgba(47, 77, 102, 160), 4.0f);
        const ImVec2 pivot{origin.x + canvasWidth * 0.67f, origin.y + canvasHeight * 0.30f};
        const float radius = std::min(canvasWidth * 0.30f, canvasHeight * 0.57f);
        const auto pointAt = [&](const float angle, const float scale) {
            return ImVec2{pivot.x + std::cos(angle) * radius * scale,
                          pivot.y - std::sin(angle) * radius * scale};
        };
        const float rest = d.restAngle;
        const float pulled = d.pulledAngle;
        ImVec2 arc[25]{};
        for (int i = 0; i <= 24; ++i)
        {
            const float t = static_cast<float>(i) / 24.0f;
            arc[i] = pointAt(rest + (pulled - rest) * t, 1.0f);
        }
        draw->AddPolyline(arc, 25, Rgba(86, 196, 246, 210), 0, 1.8f);
        draw->AddLine(pivot, pointAt(rest, 1.08f), Rgba(255, 181, 98, 190), 1.3f);
        draw->AddLine(pivot, pointAt(d.breakAngle, 1.22f), Rgba(248, 207, 105, 220), 1.5f);
        draw->AddLine(pivot, pointAt(pulled, 1.0f), Rgba(255, 171, 85, 210), 1.8f);
        draw->AddCircleFilled(pivot, 5.0f, Rgba(229, 120, 255, 255), 16);
        draw->AddCircle(pivot, 7.0f, Rgba(255, 239, 190, 240), 18, 1.4f);
        draw->AddCircleFilled(pointAt(rest, 1.0f), 4.5f, Rgba(255, 173, 83, 255), 16);
        draw->AddCircle(pointAt(pulled, 1.0f), 5.0f, Rgba(255, 213, 135, 250), 18, 1.6f);
        if (ImGui::GetFont() != nullptr)
        {
            draw->AddText(ImGui::GetFont(), 11.0f, {pivot.x + 9.0f, pivot.y - 16.0f},
                Rgba(244, 183, 255, 245),
                ("枢轴 E" + std::to_string(d.pivotEndpointId)).c_str());
            draw->AddText(ImGui::GetFont(), 11.0f,
                {pointAt(rest, 1.0f).x + 8.0f, pointAt(rest, 1.0f).y - 10.0f},
                Rgba(255, 199, 140, 245),
                ("按压 E" + std::to_string(d.pressEndpointId)).c_str());
            draw->AddText(ImGui::GetFont(), 10.0f,
                {pointAt(pulled, 1.0f).x - 26.0f, pointAt(pulled, 1.0f).y + 9.0f},
                Rgba(255, 224, 160, 235), "目标角");
            const ImVec2 breakPoint = pointAt(d.breakAngle, 1.22f);
            draw->AddText(ImGui::GetFont(), 10.0f, {breakPoint.x - 10.0f, breakPoint.y - 15.0f},
                Rgba(244, 208, 120, 230), "Break");
        }
        ImGui::TextDisabled("静止角 %.1f° → 目标角 %.1f°（扣压 %.1f°）· Break %.1f°（%.0f%%）",
            static_cast<double>(rest * 180.0f / 3.14159265f),
            static_cast<double>(pulled * 180.0f / 3.14159265f),
            static_cast<double>((rest - pulled) * 180.0f / 3.14159265f),
            static_cast<double>((rest - d.breakAngle) * 180.0f / 3.14159265f),
            static_cast<double>(bakeTriggerBreakProgress * 100.0f));
    }

    if (blocked || visual.attempts.empty())
    {
        if (!blocked)
        {
            ImGui::TextDisabled("完成预检后点击“烘焙扳机包”，这里会画出指尖力扫描的角度-时间曲线。");
        }
        return;
    }

    int bestAttempt = 0;
    float bestRotation = -1.0f;
    for (int i = 0; i < static_cast<int>(visual.attempts.size()); ++i)
    {
        const TriggerBakeAttempt& attempt = visual.attempts[static_cast<std::size_t>(i)];
        const float rotation = attempt.diagnostics.restAngle
            - attempt.diagnostics.deepestAngle;
        if (attempt.success || rotation > bestRotation)
        {
            bestAttempt = i;
            bestRotation = rotation;
            if (attempt.success) break;
        }
    }
    const TriggerBakeAttempt& attempt = visual.attempts[static_cast<std::size_t>(bestAttempt)];
    const TriggerBakeDiagnostics& trace = attempt.diagnostics;
    ImGui::TextColored({0.58f, 0.86f, 1.0f, 1.0f},
        "扣压角度 – 时间扫描 · 最佳尝试 %.3g N", static_cast<double>(attempt.fingerForce));
    if (scrollToBakeChartNext)
    {
        ImGui::SetScrollHereY(0.04f);
        scrollToBakeChartNext = false;
    }
    const float chartWidth = std::max(180.0f, ImGui::GetContentRegionAvail().x);
    const float chartHeight = 144.0f;
    const ImVec2 chartOrigin = ImGui::GetCursorScreenPos();
    ImGui::Dummy({chartWidth, chartHeight});
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(chartOrigin, {chartOrigin.x + chartWidth, chartOrigin.y + chartHeight},
        Rgba(7, 15, 26, 235), 4.0f);
    draw->AddRect(chartOrigin, {chartOrigin.x + chartWidth, chartOrigin.y + chartHeight},
        Rgba(47, 77, 102, 160), 4.0f);
    const float left = chartOrigin.x + 34.0f;
    const float right = chartOrigin.x + chartWidth - 8.0f;
    const float top = chartOrigin.y + 12.0f;
    const float bottom = chartOrigin.y + chartHeight - 20.0f;
    const float targetDeg = (trace.restAngle - trace.pulledAngle) * 180.0f / 3.14159265f;
    const float breakDeg = (trace.restAngle - trace.breakAngle) * 180.0f / 3.14159265f;
    float pullTimeMax = 0.0f;
    float maxPullRotation = 0.0f;
    float maxPullTime = 0.0f;
    for (const TriggerBakeSample& sample : trace.samples)
    {
        if (sample.returning) break;
        const float rotation = (trace.restAngle - sample.angle) * 180.0f / 3.14159265f;
        pullTimeMax = std::max(pullTimeMax, sample.timeSeconds);
        if (rotation > maxPullRotation)
        {
            maxPullRotation = rotation;
            maxPullTime = sample.timeSeconds;
        }
    }
    pullTimeMax = std::max(pullTimeMax, 0.01f);
    const float yMax = std::max({targetDeg * 1.22f, maxPullRotation * 1.12f, 1.0f});
    const auto chartPoint = [&](const float time, const float rotationDegrees) {
        const float t = std::clamp(time / pullTimeMax, 0.0f, 1.0f);
        const float r = std::clamp(rotationDegrees / yMax, 0.0f, 1.05f);
        return ImVec2{left + (right - left) * t, bottom - (bottom - top) * r};
    };
    const auto horizontal = [&](const float degrees, const ImU32 color, const char* label) {
        const ImVec2 p = chartPoint(0.0f, degrees);
        draw->AddLine({left, p.y}, {right, p.y}, color, 1.0f);
        draw->AddText(ImGui::GetFont(), 10.0f, {chartOrigin.x + 4.0f, p.y - 6.0f}, color, label);
    };
    horizontal(0.0f, Rgba(118, 143, 164, 180), "0°");
    horizontal(targetDeg, Rgba(255, 172, 86, 220), "目标");
    if (breakDeg > 0.5f) horizontal(breakDeg, Rgba(242, 206, 104, 210), "Break");
    draw->AddLine({left, top}, {left, bottom}, Rgba(82, 108, 132, 180), 1.0f);
    draw->AddLine({left, bottom}, {right, bottom}, Rgba(82, 108, 132, 180), 1.0f);
    if (!trace.samples.empty())
    {
        const std::size_t stride = std::max<std::size_t>(1, trace.samples.size() / 360);
        ImVec2 previous{};
        bool hasPrevious = false;
        for (std::size_t i = 0; i < trace.samples.size(); i += stride)
        {
            const TriggerBakeSample& sample = trace.samples[i];
            if (sample.returning) break;
            const float rotationDegrees = (trace.restAngle - sample.angle) * 180.0f / 3.14159265f;
            const ImVec2 point = chartPoint(sample.timeSeconds, rotationDegrees);
            if (hasPrevious)
            {
                draw->AddLine(previous, point, Rgba(96, 190, 255, 245), 1.8f);
            }
            previous = point;
            hasPrevious = true;
        }
    }
    const ImVec2 maxPoint = chartPoint(maxPullTime, maxPullRotation);
    draw->AddCircle(maxPoint, 3.5f, Rgba(255, 225, 159, 255), 12, 1.6f);
    ImGui::TextDisabled("横轴：扣压时间 0..%.3f s · 纵轴：从静止角起的扣压角度（回位段单独统计）",
        static_cast<double>(pullTimeMax));

    float returnFirst = 0.0f;
    float returnLast = 0.0f;
    float maxReturnRotation = 0.0f;
    bool hasReturnSample = false;
    for (const TriggerBakeSample& sample : trace.samples)
    {
        if (!sample.returning) continue;
        const float rotation = (trace.restAngle - sample.angle) * 180.0f / 3.14159265f;
        if (!hasReturnSample) returnFirst = sample.timeSeconds;
        hasReturnSample = true;
        returnLast = sample.timeSeconds;
        maxReturnRotation = std::max(maxReturnRotation, rotation);
    }
    if (hasReturnSample)
    {
        const float returnSpan = std::max(0.01f, returnLast - returnFirst);
        const float returnMax = std::max(maxReturnRotation * 1.08f, 1.0f);
        const float returnHeight = 86.0f;
        const ImVec2 returnOrigin = ImGui::GetCursorScreenPos();
        ImGui::Dummy({chartWidth, returnHeight});
        draw->AddRectFilled(returnOrigin,
            {returnOrigin.x + chartWidth, returnOrigin.y + returnHeight},
            Rgba(7, 15, 26, 235), 4.0f);
        draw->AddRect(returnOrigin,
            {returnOrigin.x + chartWidth, returnOrigin.y + returnHeight},
            Rgba(47, 77, 102, 160), 4.0f);
        const float left2 = returnOrigin.x + 34.0f;
        const float right2 = returnOrigin.x + chartWidth - 8.0f;
        const float top2 = returnOrigin.y + 8.0f;
        const float bottom2 = returnOrigin.y + returnHeight - 14.0f;
        const float zeroY = bottom2;
        draw->AddLine({left2, zeroY}, {right2, zeroY}, Rgba(118, 143, 164, 180), 1.0f);
        draw->AddText(ImGui::GetFont(), 10.0f, {returnOrigin.x + 4.0f, zeroY - 6.0f},
            Rgba(118, 143, 164, 180), "0°");
        ImVec2 previous{};
        bool hasPrevious = false;
        const std::size_t stride = std::max<std::size_t>(1, trace.samples.size() / 360);
        for (std::size_t i = 0; i < trace.samples.size(); i += stride)
        {
            const TriggerBakeSample& sample = trace.samples[i];
            if (!sample.returning) continue;
            const float rotation = (trace.restAngle - sample.angle) * 180.0f / 3.14159265f;
            const float tx = std::clamp((sample.timeSeconds - returnFirst) / returnSpan, 0.0f, 1.0f);
            const float ry = std::clamp(rotation / returnMax, 0.0f, 1.05f);
            const ImVec2 point{left2 + (right2 - left2) * tx,
                               bottom2 - (bottom2 - top2) * ry};
            if (hasPrevious)
            {
                draw->AddLine(previous, point, Rgba(97, 220, 166, 245), 1.8f);
            }
            previous = point;
            hasPrevious = true;
        }
        ImGui::TextDisabled("回位角度–时间扫描（松指后 %.3f s，峰 %.1f°，目标回到 0°）",
            static_cast<double>(returnSpan), static_cast<double>(maxReturnRotation));
    }

    for (int i = 0; i < static_cast<int>(visual.attempts.size()); ++i)
    {
        const TriggerBakeAttempt& current = visual.attempts[static_cast<std::size_t>(i)];
        const TriggerBakeDiagnostics& ad = current.diagnostics;
        const float rotation = (ad.restAngle - ad.deepestAngle) * 180.0f / 3.14159265f;
        const bool selected = i == bestAttempt;
        ImVec4 color{0.98f, 0.58f, 0.47f, 1.0f};
        char label[192];
        if (current.success)
        {
            color = {0.55f, 0.89f, 0.68f, 1.0f};
            std::snprintf(label, sizeof(label), "%s%.3g N → 最大 %.1f° · ✓ 成功（扣压 %.3f s / 回位 %.3f s）",
                selected ? "▶ " : "  ", static_cast<double>(current.fingerForce),
                static_cast<double>(rotation),
                static_cast<double>(ad.pullDurationSeconds),
                static_cast<double>(ad.returnDurationSeconds));
        }
        else if (!ad.crossedBreak)
        {
            std::snprintf(label, sizeof(label), "%s%.3g N → 最大 %.1f° · ✗ 未跨过 Break %.1f°",
                selected ? "▶ " : "  ", static_cast<double>(current.fingerForce),
                static_cast<double>(rotation), static_cast<double>(breakDeg));
        }
        else if (!ad.reachedPulled)
        {
            std::snprintf(label, sizeof(label), "%s%.3g N → 最大 %.1f° · ✗ 未到目标角 %.1f°",
                selected ? "▶ " : "  ", static_cast<double>(current.fingerForce),
                static_cast<double>(rotation), static_cast<double>(targetDeg));
        }
        else
        {
            std::snprintf(label, sizeof(label), "%s%.3g N → 最大 %.1f° · ✗ 释放后未回到静止角",
                selected ? "▶ " : "  ", static_cast<double>(current.fingerForce),
                static_cast<double>(rotation));
        }
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(color, "%s", label);
        ImGui::PopTextWrapPos();
    }

    if (!attempt.success)
    {
        const char* advice = nullptr;
        if (!trace.crossedBreak)
        {
            advice = "连 Break 角都没跨过：先增大指尖力，或降低回位弹簧刚度/预紧、减小扣压角；若曲线中途变平，检查是否有另一块零件或固定座挡住了扳机。";
        }
        else if (!trace.reachedPulled)
        {
            advice = "已经跨过 Break，但还没扣到目标角：继续增大指尖力、降低回位弹簧刚度/阻尼，或减小扣压角。";
        }
        else
        {
            advice = "已经扣到目标角，但松指后不能回到静止角：增大回位弹簧刚度、减小阻尼，并检查弹簧座或固定座是否与扳机碰撞。";
        }
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored({0.96f, 0.76f, 0.38f, 1.0f}, "下一步：%s", advice);
        ImGui::PopTextWrapPos();
    }
}

void Blueprint3DWorkbench::Impl::DrawBakePanel()
{
    ImGui::Separator();
    if (scrollToBakeNext)
    {
        ImGui::SetNextItemOpen(true, ImGuiCond_Always);
    }
    if (!ImGui::CollapsingHeader("行为包烘焙 · 三维装配 → XY 物理投影"))
    {
        bakePanelOpen = false;
        scrollToBakeNext = false;
        return;
    }
    bakePanelOpen = true;
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled(
        "把当前三维装配的全部零件/碰撞箱/端点/铰链与弹簧投影到隔离的 PaintedPartAssembly，"
        "再以当前选中的零件作为扳机/击锤烘焙对象。XY 投影把机架铰链视为平面 Z 轴枢轴，"
        "弹簧自然长度按平面端点距离重标定。");
    ImGui::PopTextWrapPos();
    if (!parts.empty())
    {
        SyncActivePartToParts();
        const PartRecord& active = parts[static_cast<std::size_t>(activePartIndex)];
        ImGui::TextColored({0.55f, 0.85f, 0.98f, 1.0f}, "当前烘焙零件：#%d %s · 装配 %zu 件",
            active.solid.id, active.solid.name.c_str(), parts.size());
    }

    ImGui::TextColored({0.95f, 0.76f, 0.34f, 1.0f}, "投影扳机行为包");
    ImGui::PushItemWidth(76.0f);
    ImGui::DragFloat("扣压角°##bakeTrig", &bakeTriggerPullDegrees, 1.0f, 5.0f, 80.0f, "%.0f");
    ImGui::SameLine();
    ImGui::DragFloat("Break##bakeTrig", &bakeTriggerBreakProgress, 0.005f, 0.06f, 0.94f, "%.2f");
    ImGui::SameLine();
    ImGui::DragFloat("指尖力##bakeTrig", &bakeTriggerFingerForce, 0.5f, 1.0f, 100.0f, "%.1f");
    ImGui::PopItemWidth();
    if (ImGui::Button("烘焙扳机包", {136.0f, 26.0f}))
    {
        BakeTriggerFromCurrent(false);
    }
    ImGui::SameLine();
    if (ImGui::Button("烘焙并替换原型", {150.0f, 26.0f}))
    {
        BakeTriggerFromCurrent(true);
    }
    if (!bakeTriggerNotice.empty())
    {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(bakeTriggerNotice.rfind("投影扳机烘焙成功", 0) == 0
                ? ImVec4{0.55f, 0.89f, 0.68f, 1.0f} : ImVec4{1.0f, 0.52f, 0.43f, 1.0f},
            "%s", bakeTriggerNotice.c_str());
        ImGui::PopTextWrapPos();
    }
    const bool scrollToDiagnostics = scrollToBakeDiagnosticsNext || scrollToBakeChartNext;
    DrawTriggerBakeDiagnostics();

    ImGui::Separator();
    ImGui::TextColored({0.95f, 0.76f, 0.34f, 1.0f}, "投影击锤行为包");
    ImGui::PushItemWidth(76.0f);
    ImGui::DragFloat("刚度##bakeHam", &bakeHammerStiffness, 0.1f, 0.2f, 30.0f, "%.2f");
    ImGui::SameLine();
    ImGui::DragFloat("阻尼##bakeHam", &bakeHammerDamping, 0.02f, 0.0f, 5.0f, "%.2f");
    ImGui::SameLine();
    ImGui::DragFloat("行程°##bakeHam", &bakeHammerSweepDegrees, 1.0f, 12.0f, 178.0f, "%.0f");
    ImGui::DragFloat("保持##bakeHam", &bakeHammerHoldSeconds, 0.01f, 0.0f, 1.0f, "%.2f");
    ImGui::SameLine();
    ImGui::DragFloat("稳定##bakeHam", &bakeHammerSettleSeconds, 0.01f, 0.0f, 2.0f, "%.2f");
    ImGui::PopItemWidth();
    if (ImGui::Button("烘焙击锤包", {136.0f, 26.0f}))
    {
        BakeHammerFromCurrent(false);
    }
    ImGui::SameLine();
    if (ImGui::Button("烘焙并替换原型", {150.0f, 26.0f}))
    {
        BakeHammerFromCurrent(true);
    }
    if (!bakeHammerNotice.empty())
    {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(bakeHammerNotice.rfind("投影击锤烘焙成功", 0) == 0
                ? ImVec4{0.55f, 0.89f, 0.68f, 1.0f} : ImVec4{1.0f, 0.52f, 0.43f, 1.0f},
            "%s", bakeHammerNotice.c_str());
        ImGui::PopTextWrapPos();
    }
    ImGui::TextDisabled("需要：至少一个启用的机架铰链作为枢轴；扳机还需启用的机架弹簧。");
    if (scrollToBakeNext)
    {
        if (!scrollToDiagnostics) ImGui::SetScrollHereY(0.18f);
        scrollToBakeNext = false;
    }
}

void Blueprint3DWorkbench::Impl::DrawSolidViewport(const ImVec2 pos, const ImVec2 size)
{
    ImDrawList* draw = ImGui::GetWindowDrawList();
    ImGui::SetCursorScreenPos(pos);
    ImGui::InvisibleButton("##solid3d_view", size, ImGuiButtonFlags_MouseButtonLeft);
    const bool hovered = ImGui::IsItemHovered();
    const bool active = ImGui::IsItemActive();
    ImGuiIO& io = ImGui::GetIO();

    if (hovered && io.MouseWheel != 0.0f)
    {
        orbitZoom = std::clamp(orbitZoom + io.MouseWheel * 0.09f, 0.68f, 2.0f);
    }
    if (active && ImGui::IsMouseDown(0))
    {
        orbitYawDegrees -= io.MouseDelta.x * 0.24f;
        orbitPitchDegrees = std::clamp(
            orbitPitchDegrees + io.MouseDelta.y * 0.22f, 0.7f, 89.0f);
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
    }

    draw->PushClipRect(pos, {pos.x + size.x, pos.y + size.y}, true);
    draw->AddRectFilledMultiColor(pos, {pos.x + size.x, pos.y + size.y},
        Rgba(9, 18, 29), Rgba(14, 32, 46), Rgba(8, 17, 27), Rgba(7, 13, 22));
    const ImVec2 glowCenter{pos.x + size.x * 0.68f, pos.y + size.y * 0.43f};
    const float glowRadius = std::min(size.x, size.y) * 0.58f;
    draw->AddCircleFilled(glowCenter, glowRadius, Rgba(36, 125, 166, 11), 48);
    draw->AddCircleFilled(glowCenter, glowRadius * 0.64f, Rgba(42, 150, 183, 12), 40);

    struct RenderPart
    {
        const BlueprintSolid3D* solid = nullptr;
        const Blueprint3DMechanism* mechanism = nullptr;
        BlueprintMesh3D mesh;
        Blueprint3DPhysicsPose pose{};
        V3 centroid{};
        V3 restLo{}, restHi{};
        std::vector<V3> worldVertices;
        bool active = false;
    };
    CameraView camera;
    std::vector<RenderPart> renderParts;
    const int activeSolidId = solid.id;
    for (const PartRecord& part : parts)
    {
        std::string partMeshError;
        const auto built = BuildExtrudedBlueprintMesh(part.solid, &partMeshError);
        if (!built) continue;
        RenderPart view;
        view.solid = &part.solid;
        view.mechanism = &part.mechanism;
        view.mesh = *built;
        view.pose = physicsWorldReady ? physics.GetPoseForPart(part.solid.id)
                                      : Blueprint3DPhysicsPose{};
        view.centroid = ToV3(view.mesh.centroid);
        view.restLo = {1.0e9f, 1.0e9f, 1.0e9f};
        view.restHi = {-1.0e9f, -1.0e9f, -1.0e9f};
        view.worldVertices.reserve(view.mesh.vertices.size());
        for (const BlueprintPoint3D& point : view.mesh.vertices)
        {
            view.restLo.x = std::min(view.restLo.x, point.x);
            view.restLo.y = std::min(view.restLo.y, point.y);
            view.restLo.z = std::min(view.restLo.z, point.z);
            view.restHi.x = std::max(view.restHi.x, point.x);
            view.restHi.y = std::max(view.restHi.y, point.y);
            view.restHi.z = std::max(view.restHi.z, point.z);
            view.worldVertices.push_back(PosePoint(view.pose, view.centroid, point));
        }
        view.active = part.solid.id == activeSolidId && part.solid.id ==
            parts[static_cast<std::size_t>(activePartIndex)].solid.id;
        renderParts.push_back(std::move(view));
    }
    int activeRenderIndex = -1;
    V3 lo{1.0e9f, 1.0e9f, 1.0e9f};
    V3 hi{-1.0e9f, -1.0e9f, -1.0e9f};
    float globalFloorZ = 0.0f;
    for (int index = 0; index < static_cast<int>(renderParts.size()); ++index)
    {
        const RenderPart& view = renderParts[static_cast<std::size_t>(index)];
        if (view.active) activeRenderIndex = index;
        for (const V3 world : view.worldVertices)
        {
            lo.x = std::min(lo.x, world.x); lo.y = std::min(lo.y, world.y);
            lo.z = std::min(lo.z, world.z);
            hi.x = std::max(hi.x, world.x); hi.y = std::max(hi.y, world.y);
            hi.z = std::max(hi.z, world.z);
        }
        if (index == 0) globalFloorZ = view.restLo.z - 0.035f;
        else globalFloorZ = std::min(globalFloorZ, view.restLo.z - 0.035f);
        for (const Blueprint3DEndpoint& endpoint : view.mechanism->endpoints)
        {
            if (!FinitePoint(endpoint.position)) continue;
            lo.x = std::min(lo.x, endpoint.position.x); hi.x = std::max(hi.x, endpoint.position.x);
            lo.y = std::min(lo.y, endpoint.position.y); hi.y = std::max(hi.y, endpoint.position.y);
            lo.z = std::min(lo.z, endpoint.position.z); hi.z = std::max(hi.z, endpoint.position.z);
        }
        for (const Blueprint3DConnection& connection : view.mechanism->connections)
        {
            if (connection.targetPartId != 0 || !FinitePoint(connection.anchor)) continue;
            lo.x = std::min(lo.x, connection.anchor.x); hi.x = std::max(hi.x, connection.anchor.x);
            lo.y = std::min(lo.y, connection.anchor.y); hi.y = std::max(hi.y, connection.anchor.y);
            lo.z = std::min(lo.z, connection.anchor.z); hi.z = std::max(hi.z, connection.anchor.z);
        }
    }
    lo.z = std::min(lo.z, globalFloorZ);
    const bool hasRestMesh = activeRenderIndex >= 0 && !renderParts.empty();
    const bool canDrawMesh = hasRestMesh
        && BuildCameraBounds(lo, hi, pos, size, orbitYawDegrees, orbitPitchDegrees, orbitZoom, camera);
    if (canDrawMesh)
    {
        const RenderPart& activePart = renderParts[static_cast<std::size_t>(activeRenderIndex)];
        const float zGround = globalFloorZ;
        const float gridStep = 0.025f;
        const int gridCount = 18;
        const float gridExtent = gridStep * static_cast<float>(gridCount);
        V3 floorQuadWorld[4] = {
            {camera.target.x - gridExtent, camera.target.y - gridExtent, zGround},
            {camera.target.x + gridExtent, camera.target.y - gridExtent, zGround},
            {camera.target.x + gridExtent, camera.target.y + gridExtent, zGround},
            {camera.target.x - gridExtent, camera.target.y + gridExtent, zGround}};
        ImVec2 floorQuad[4]{};
        bool floorVisible = true;
        for (int i = 0; i < 4; ++i)
        {
            floorVisible = camera.Project(floorQuadWorld[i], floorQuad[static_cast<std::size_t>(i)])
                && floorVisible;
        }
        if (floorVisible) draw->AddQuadFilled(floorQuad[0], floorQuad[1], floorQuad[2], floorQuad[3],
            Rgba(20, 53, 72, 86));

        for (int i = -gridCount; i <= gridCount; ++i)
        {
            const bool major = (i % 4) == 0;
            const ImU32 gridColor = major ? Rgba(82, 148, 176, 58) : Rgba(56, 106, 132, 25);
            const float offset = gridStep * static_cast<float>(i);
            V3 p0{}, p1{};
            ImVec2 s0{}, s1{};
            p0 = {camera.target.x + offset, camera.target.y - gridExtent, zGround};
            p1 = {camera.target.x + offset, camera.target.y + gridExtent, zGround};
            if (camera.Project(p0, s0) && camera.Project(p1, s1))
            {
                draw->AddLine(s0, s1, gridColor, major ? 1.15f : 1.0f);
            }
            p0 = {camera.target.x - gridExtent, camera.target.y + offset, zGround};
            p1 = {camera.target.x + gridExtent, camera.target.y + offset, zGround};
            if (camera.Project(p0, s0) && camera.Project(p1, s1))
            {
                draw->AddLine(s0, s1, gridColor, major ? 1.15f : 1.0f);
            }
        }

        // Real projected silhouette on the static Jolt floor for every body.
        for (const RenderPart& partView : renderParts)
        {
            for (const std::array<int, 3>& triangle : partView.mesh.triangles)
            {
                const V3 a = partView.worldVertices[static_cast<std::size_t>(triangle[0])];
                const V3 b = partView.worldVertices[static_cast<std::size_t>(triangle[1])];
                const V3 c = partView.worldVertices[static_cast<std::size_t>(triangle[2])];
                ImVec2 shadow[3]{};
                const V3 sa{a.x + 0.018f, a.y - 0.012f, zGround - 0.001f};
                const V3 sb{b.x + 0.018f, b.y - 0.012f, zGround - 0.001f};
                const V3 sc{c.x + 0.018f, c.y - 0.012f, zGround - 0.001f};
                if (camera.Project(sa, shadow[0]) && camera.Project(sb, shadow[1])
                    && camera.Project(sc, shadow[2]))
                {
                    draw->AddTriangleFilled(shadow[0], shadow[1], shadow[2], Rgba(1, 7, 12, 56));
                }
            }
        }

        struct SortableTriangle
        {
            ImVec2 screen[3]{};
            V3 normal{};
            V3 view{};
            float depth = 0.0f;
            float diffuse = 0.0f;
            int faceKind = 1;
            bool activePart = true;
        };
        std::vector<SortableTriangle> triangles;
        const V3 lightDirection = Normalize(V3{-0.38f, -0.52f, 0.76f});
        for (const RenderPart& partView : renderParts)
        {
            for (const std::array<int, 3>& indices : partView.mesh.triangles)
            {
                const V3 a = partView.worldVertices[static_cast<std::size_t>(indices[0])];
                const V3 b = partView.worldVertices[static_cast<std::size_t>(indices[1])];
                const V3 c = partView.worldVertices[static_cast<std::size_t>(indices[2])];
                const V3 normal = Normalize(Cross(b - a, c - a));
                if (Length(normal) < 0.5f) continue;
                const V3 triangleCenter = (a + b + c) * (1.0f / 3.0f);
                const V3 view = Normalize(camera.position - triangleCenter);
                const float facing = Dot(normal, view);
                if (facing <= 0.002f) continue;
                SortableTriangle tri;
                tri.normal = normal;
                tri.view = view;
                tri.depth = Dot(triangleCenter - camera.position, camera.forward);
                tri.diffuse = std::max(0.0f, Dot(normal, lightDirection));
                tri.faceKind = normal.z > 0.55f ? 0 : (normal.z < -0.55f ? 2 : 1);
                tri.activePart = partView.active;
                if (!camera.Project(a, tri.screen[0]) || !camera.Project(b, tri.screen[1])
                    || !camera.Project(c, tri.screen[2]))
                {
                    continue;
                }
                triangles.push_back(tri);
            }
        }
        std::sort(triangles.begin(), triangles.end(),
            [](const SortableTriangle& left, const SortableTriangle& right) {
                return left.depth > right.depth;
            });

        for (const SortableTriangle& tri : triangles)
        {
            int red = 45, green = 133, blue = 164;
            if (tri.faceKind == 0)
            {
                red = 80; green = 196; blue = 216;
            }
            else if (tri.faceKind == 2)
            {
                red = 20; green = 48; blue = 72;
            }
            else
            {
                red = 43 + static_cast<int>(18.0f * std::max(0.0f, tri.normal.x));
                green = 117 + static_cast<int>(28.0f * std::max(0.0f, -tri.normal.y));
                blue = 148 + static_cast<int>(22.0f * std::max(0.0f, tri.normal.x));
            }
            if (!tri.activePart)
            {
                // Non-active assembly parts use a cooler violet-steel palette
                // so the active editable solid stays visually distinct.
                if (tri.faceKind == 0) { red = 122; green = 137; blue = 216; }
                else if (tri.faceKind == 2) { red = 34; green = 39; blue = 75; }
                else { red = 75; green = 88; blue = 154; }
            }
            const float lightFactor = 0.60f + 0.52f * tri.diffuse;
            const V3 halfVector = Normalize(lightDirection + tri.view);
            const float specular = std::pow(std::max(0.0f, Dot(tri.normal, halfVector)), 24.0f) * 32.0f;
            const ImU32 fill = Rgba(
                static_cast<int>(red * lightFactor + specular),
                static_cast<int>(green * lightFactor + specular),
                static_cast<int>(blue * lightFactor + specular), 255);
            draw->AddTriangleFilled(tri.screen[0], tri.screen[1], tri.screen[2], fill);
            if (showWireframe)
            {
                const ImU32 edgeColor = tri.activePart
                    ? (tri.faceKind == 0 ? Rgba(255, 220, 134, 72)
                                         : Rgba(156, 228, 247, 42))
                    : Rgba(193, 199, 255, 44);
                draw->AddPolyline(tri.screen, 3, edgeColor, ImDrawFlags_Closed, 1.0f);
            }
        }

        auto posedTopPoint = [&](const BlueprintPoint3D& point) {
            return PosePoint(activePart.pose, activePart.centroid,
                BlueprintPoint3D{point.x, point.y, activePart.restHi.z});
        };
        const bool topVisible = camera.position.z > hi.z + 0.002f;
        if (topVisible && !solid.topXY.empty())
        {
            std::vector<ImVec2> outline;
            outline.reserve(solid.topXY.size());
            bool outlineVisible = true;
            for (const BlueprintPoint3D& point : solid.topXY)
            {
                ImVec2 screen{};
                outlineVisible = camera.Project(posedTopPoint(point), screen) && outlineVisible;
                outline.push_back(screen);
            }
            if (outlineVisible && outline.size() >= 3)
            {
                draw->AddPolyline(outline.data(), static_cast<int>(outline.size()),
                    Rgba(255, 204, 97, 36), ImDrawFlags_Closed, 5.0f);
                draw->AddPolyline(outline.data(), static_cast<int>(outline.size()),
                    Rgba(255, 214, 112, 238), ImDrawFlags_Closed, 2.15f);
            }
        }

        if (showVertices && topVisible)
        {
            for (int i = 0; i < static_cast<int>(solid.topXY.size()); ++i)
            {
                const BlueprintPoint3D& point = solid.topXY[static_cast<std::size_t>(i)];
                ImVec2 screen{};
                if (!camera.Project(posedTopPoint(point), screen)) continue;
                const bool selected = selectedView == 0 && selectedPoint == i;
                const bool isHoveredPoint = hoveredView == 0 && hoveredPoint == i;
                if (selected || isHoveredPoint)
                {
                    draw->AddCircleFilled(screen, 10.0f,
                        selected ? Rgba(255, 203, 93, 42) : Rgba(126, 221, 255, 34), 20);
                }
                draw->AddCircleFilled(screen, selected ? 4.6f : 3.1f,
                    selected ? Rgba(255, 217, 115, 255) : Rgba(171, 236, 252, 235), 16);
                draw->AddCircle(screen, selected ? 7.0f : 5.0f,
                    selected ? Rgba(255, 240, 188, 235) : Rgba(13, 37, 52, 220), 18, 1.4f);
                if (selected || isHoveredPoint)
                {
                    char label[24];
                    std::snprintf(label, sizeof(label), "P%d", i);
                    const float labelWidth = TextWidth(ImGui::GetFont(), 12.0f, label);
                    const ImVec2 labelPos{screen.x + 10.0f, screen.y - 17.0f};
                    draw->AddRectFilled({labelPos.x - 4.0f, labelPos.y - 1.0f},
                        {labelPos.x + labelWidth + 4.0f, labelPos.y + 15.0f},
                        Rgba(8, 16, 25, 228), 3.0f);
                    draw->AddText(ImGui::GetFont(), 12.0f, labelPos,
                        selected ? Rgba(255, 223, 132, 255) : Rgba(163, 231, 250, 255), label);
                }
            }
        }

        const Blueprint3DPhysicsPose& pose = activePart.pose;
        const V3 meshCentroid = activePart.centroid;
        const Blueprint3DMechanism& mechanism = *activePart.mechanism;
        if (showPhysicsOverlay)
        {
            auto posed = [&](const BlueprintPoint3D& authored) {
                return PosePoint(pose, meshCentroid, authored);
            };
            auto projectWorld = [&](const V3 world, ImVec2& screen) {
                return camera.Project(world, screen);
            };
            auto drawLabel = [&](const ImVec2 screen, const char* text, const ImU32 color) {
                const float labelWidth = TextWidth(ImGui::GetFont(), 11.0f, text);
                const ImVec2 textPos{screen.x + 8.0f, screen.y - 18.0f};
                draw->AddRectFilled({textPos.x - 3.0f, textPos.y - 1.0f},
                    {textPos.x + labelWidth + 3.0f, textPos.y + 14.0f},
                    Rgba(8, 15, 24, 220), 3.0f);
                draw->AddText(ImGui::GetFont(), 11.0f, textPos, color, text);
            };

            // Editable XYZ collision boxes become visible as real Jolt proxies.
            for (const BlueprintCollisionBox3D& box : mechanism.boxes)
            {
                if (!FinitePoint(box.center) || !FinitePoint(box.halfExtents)) continue;
                ImVec2 corners[8]{};
                bool boxVisible = true;
                for (int corner = 0; corner < 8; ++corner)
                {
                    const float sx = (corner & 1) ? 1.0f : -1.0f;
                    const float sy = (corner & 2) ? 1.0f : -1.0f;
                    const float sz = (corner & 4) ? 1.0f : -1.0f;
                    const BlueprintPoint3D authored{
                        box.center.x + sx * box.halfExtents.x,
                        box.center.y + sy * box.halfExtents.y,
                        box.center.z + sz * box.halfExtents.z};
                    boxVisible = projectWorld(posed(authored), corners[corner]) && boxVisible;
                }
                if (!boxVisible) continue;
                const bool selected = box.id == selectedBoxId;
                const ImU32 color = selected ? Rgba(142, 255, 205, 242) : Rgba(87, 212, 154, 148);
                const int edges[12][2] = {
                    {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4},
                    {0, 4}, {1, 5}, {2, 6}, {3, 7}};
                for (const auto& edge : edges)
                {
                    draw->AddLine(corners[edge[0]], corners[edge[1]],
                        selected ? Rgba(104, 242, 184, 34) : Rgba(79, 211, 147, 20),
                        selected ? 4.0f : 3.4f);
                    draw->AddLine(corners[edge[0]], corners[edge[1]], color, selected ? 1.8f : 1.3f);
                }
                if (selected)
                {
                    char label[24];
                    std::snprintf(label, sizeof(label), "B%d", box.id);
                    drawLabel(corners[1], label, Rgba(174, 255, 216, 250));
                }
            }

            // Rigid-link and spring overlays are drawn first so the physical
            // endpoints glow above them.
            for (const Blueprint3DConnection& connection : mechanism.connections)
            {
                const Blueprint3DEndpoint* endpoint = nullptr;
                for (const Blueprint3DEndpoint& candidate : mechanism.endpoints)
                {
                    if (candidate.id == connection.endpointId) { endpoint = &candidate; break; }
                }
                if (endpoint == nullptr) continue;
                const V3 endpointWorld = posed(endpoint->position);
                ImVec2 endpointScreen{};
                if (!projectWorld(endpointWorld, endpointScreen)) continue;
                const bool selected = connection.id == selectedConnectionId;
                const float alphaScale = connection.enabled ? 1.0f : 0.35f;
                if (connection.kind == Blueprint3DConnectionKind::Hinge)
                {
                    V3 axis{0.0f, 0.0f, 1.0f};
                    if (connection.axis == 0) axis = {1.0f, 0.0f, 0.0f};
                    else if (connection.axis == 1) axis = {0.0f, 1.0f, 0.0f};
                    ImVec2 axisA{}, axisB{};
                    if (projectWorld(endpointWorld - axis * 0.055f, axisA)
                        && projectWorld(endpointWorld + axis * 0.055f, axisB))
                    {
                        const ImU32 axisColor = selected
                            ? Rgba(255, 205, 101, 240)
                            : Rgba(255, 166, 92, static_cast<int>(205.0f * alphaScale));
                        draw->AddLine(axisA, axisB, axisColor, selected ? 3.2f : 2.2f);
                        draw->AddCircleFilled(axisA, 2.6f, axisColor, 12);
                        draw->AddCircleFilled(axisB, 2.6f, axisColor, 12);
                    }
                    char label[24];
                    std::snprintf(label, sizeof(label), "H%d", connection.id);
                    if (selected) drawLabel(endpointScreen, label, Rgba(255, 222, 138, 250));
                    continue;
                }
                V3 connectionEndWorld = ToV3(connection.anchor);
                if (connection.targetPartId != 0)
                {
                    for (const RenderPart& targetView : renderParts)
                    {
                        if (targetView.solid->id != connection.targetPartId) continue;
                        for (const Blueprint3DEndpoint& targetEndpoint
                            : targetView.mechanism->endpoints)
                        {
                            if (targetEndpoint.id == connection.targetEndpointId)
                            {
                                connectionEndWorld = PosePoint(targetView.pose,
                                    targetView.centroid, targetEndpoint.position);
                                break;
                            }
                        }
                        break;
                    }
                }
                ImVec2 anchorScreen{};
                if (!projectWorld(connectionEndWorld, anchorScreen)) continue;
                const float length = std::hypot(anchorScreen.x - endpointScreen.x,
                    anchorScreen.y - endpointScreen.y);
                if (length < 2.0f) continue;
                if (connection.kind == Blueprint3DConnectionKind::RigidLink)
                {
                    const ImU32 color = selected
                        ? Rgba(255, 209, 108, 240)
                        : Rgba(122, 213, 246, static_cast<int>(215.0f * alphaScale));
                    draw->AddLine(endpointScreen, anchorScreen, color, selected ? 3.2f : 2.2f);
                }
                else
                {
                    const float ux = (anchorScreen.x - endpointScreen.x) / length;
                    const float uy = (anchorScreen.y - endpointScreen.y) / length;
                    const float amplitude = std::clamp(length * 0.08f, 3.2f, 7.0f);
                    const int segments = 18;
                    ImVec2 points[segments + 1]{};
                    points[0] = endpointScreen;
                    for (int i = 1; i < segments; ++i)
                    {
                        const float t = static_cast<float>(i) / static_cast<float>(segments);
                        const float wave = std::sin(t * 3.14159265f * 2.0f * 5.0f)
                            * amplitude * std::sin(t * 3.14159265f);
                        points[i] = {endpointScreen.x + (anchorScreen.x - endpointScreen.x) * t
                                - uy * wave,
                            endpointScreen.y + (anchorScreen.y - endpointScreen.y) * t
                                + ux * wave};
                    }
                    points[segments] = anchorScreen;
                    const ImU32 color = selected
                        ? Rgba(255, 204, 99, 245)
                        : Rgba(255, 159, 84, static_cast<int>(230.0f * alphaScale));
                    draw->AddPolyline(points, segments + 1, color, 0, selected ? 2.8f : 2.1f);
                }
                const ImU32 anchorColor = selected ? Rgba(255, 209, 108, 245)
                    : Rgba(255, 166, 92, static_cast<int>(215.0f * alphaScale));
                draw->AddRectFilled({anchorScreen.x - 3.5f, anchorScreen.y - 3.5f},
                    {anchorScreen.x + 3.5f, anchorScreen.y + 3.5f}, anchorColor, 1.0f);
                draw->AddRect({anchorScreen.x - 6.0f, anchorScreen.y - 6.0f},
                    {anchorScreen.x + 6.0f, anchorScreen.y + 6.0f},
                    Rgba(8, 18, 27, 220), 1.0f, 0, 1.0f);
                if (selected)
                {
                    char label[24];
                    std::snprintf(label, sizeof(label), "%c%d",
                        connection.kind == Blueprint3DConnectionKind::Spring ? 'S' : 'L',
                        connection.id);
                    drawLabel(endpointScreen, label, Rgba(255, 222, 138, 250));
                }
            }
            for (const Blueprint3DEndpoint& endpoint : mechanism.endpoints)
            {
                ImVec2 screen{};
                if (!projectWorld(posed(endpoint.position), screen)) continue;
                const bool selected = endpoint.id == selectedEndpointId;
                draw->AddCircleFilled(screen, selected ? 10.0f : 8.0f,
                    selected ? Rgba(226, 118, 255, 52) : Rgba(226, 118, 255, 30), 20);
                draw->AddCircleFilled(screen, 4.3f, Rgba(231, 132, 255, 255), 16);
                draw->AddCircle(screen, selected ? 7.2f : 6.1f,
                    selected ? Rgba(255, 239, 190, 245) : Rgba(35, 16, 46, 230), 18, 1.6f);
                char label[24];
                std::snprintf(label, sizeof(label), "E%d", endpoint.id);
                if (selected)
                {
                    drawLabel(screen, label, Rgba(244, 183, 255, 250));
                }
                else
                {
                    draw->AddText(ImGui::GetFont(), 10.0f,
                        {screen.x + 7.0f, screen.y + 2.0f},
                        Rgba(233, 155, 247, 210), label);
                }
            }
        }

        // Non-active assembly parts: lighter violet proxies so they remain
        // readable without competing with the active part's editing handles.
        if (showPhysicsOverlay)
        {
            auto projectWorld = [&](const V3 world, ImVec2& screen) {
                return camera.Project(world, screen);
            };
            for (const RenderPart& partView : renderParts)
            {
                if (partView.active) continue;
                auto posed = [&](const BlueprintPoint3D& authored) {
                    return PosePoint(partView.pose, partView.centroid, authored);
                };
                for (const BlueprintCollisionBox3D& box : partView.mechanism->boxes)
                {
                    if (!FinitePoint(box.center) || !FinitePoint(box.halfExtents)) continue;
                    ImVec2 corners[8]{};
                    bool visible = true;
                    for (int corner = 0; corner < 8; ++corner)
                    {
                        const float sx = (corner & 1) ? 1.0f : -1.0f;
                        const float sy = (corner & 2) ? 1.0f : -1.0f;
                        const float sz = (corner & 4) ? 1.0f : -1.0f;
                        visible = projectWorld(posed({
                            box.center.x + sx * box.halfExtents.x,
                            box.center.y + sy * box.halfExtents.y,
                            box.center.z + sz * box.halfExtents.z}), corners[corner]) && visible;
                    }
                    if (!visible) continue;
                    const int edges[12][2] = {
                        {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4},
                        {0, 4}, {1, 5}, {2, 6}, {3, 7}};
                    for (const auto& edge : edges)
                    {
                        draw->AddLine(corners[edge[0]], corners[edge[1]],
                            Rgba(139, 151, 244, 105), 1.15f);
                    }
                }
                for (const Blueprint3DConnection& connection : partView.mechanism->connections)
                {
                    if (!connection.enabled) continue;
                    const Blueprint3DEndpoint* endpoint = nullptr;
                    for (const Blueprint3DEndpoint& candidate : partView.mechanism->endpoints)
                    {
                        if (candidate.id == connection.endpointId) { endpoint = &candidate; break; }
                    }
                    if (endpoint == nullptr) continue;
                    V3 endWorld = ToV3(connection.anchor);
                    if (connection.targetPartId != 0)
                    {
                        for (const RenderPart& target : renderParts)
                        {
                            if (target.solid->id != connection.targetPartId) continue;
                            for (const Blueprint3DEndpoint& targetEndpoint
                                : target.mechanism->endpoints)
                            {
                                if (targetEndpoint.id == connection.targetEndpointId)
                                {
                                    endWorld = PosePoint(target.pose, target.centroid,
                                        targetEndpoint.position);
                                    break;
                                }
                            }
                            break;
                        }
                    }
                    ImVec2 a{}, b{};
                    if (!projectWorld(posed(endpoint->position), a) || !projectWorld(endWorld, b)) continue;
                    const bool spring = connection.kind == Blueprint3DConnectionKind::Spring;
                    const ImU32 color = spring ? Rgba(223, 151, 113, 150)
                                               : Rgba(139, 184, 244, 165);
                    if (!spring)
                    {
                        draw->AddLine(a, b, color, 1.55f);
                    }
                    else
                    {
                        const float dx = b.x - a.x, dy = b.y - a.y;
                        const float length = std::hypot(dx, dy);
                        if (length > 2.0f)
                        {
                            const float ux = dx / length, uy = dy / length;
                            const float amplitude = std::clamp(length * 0.07f, 2.4f, 5.4f);
                            ImVec2 points[15]{};
                            for (int i = 0; i <= 14; ++i)
                            {
                                const float t = static_cast<float>(i) / 14.0f;
                                const float wave = std::sin(t * 3.14159265f * 2.0f * 4.0f)
                                    * amplitude * std::sin(t * 3.14159265f);
                                points[i] = {a.x + dx * t - uy * wave, a.y + dy * t + ux * wave};
                            }
                            draw->AddPolyline(points, 15, color, 0, 1.5f);
                        }
                    }
                }
                for (const Blueprint3DEndpoint& endpoint : partView.mechanism->endpoints)
                {
                    ImVec2 screen{};
                    if (!projectWorld(posed(endpoint.position), screen)) continue;
                    draw->AddCircleFilled(screen, 3.6f, Rgba(196, 133, 232, 220), 14);
                    draw->AddCircle(screen, 5.2f, Rgba(231, 222, 255, 215), 16, 1.1f);
                }
                ImVec2 labelScreen{};
                const V3 labelWorld = partView.pose.valid
                    ? ToV3(partView.pose.position) : partView.centroid;
                if (camera.Project(labelWorld, labelScreen))
                {
                    char label[40];
                    std::snprintf(label, sizeof(label), "#%d", partView.solid->id);
                    const float width = TextWidth(ImGui::GetFont(), 11.0f, label);
                    draw->AddRectFilled({labelScreen.x - width * 0.5f - 5.0f,
                            labelScreen.y + 9.0f},
                        {labelScreen.x + width * 0.5f + 5.0f, labelScreen.y + 26.0f},
                        Rgba(9, 15, 24, 190), 3.0f);
                    draw->AddText(ImGui::GetFont(), 11.0f,
                        {labelScreen.x - width * 0.5f, labelScreen.y + 11.0f},
                        Rgba(191, 203, 255, 235), label);
                }
            }
        }
    }
    else
    {
        const char* title = "轮廓无效 · 无法生成三角网格";
        const float titleSize = 19.0f;
        const float titleWidth = TextWidth(ImGui::GetFont(), titleSize, title);
        draw->AddText(ImGui::GetFont(), titleSize,
            {pos.x + (size.x - titleWidth) * 0.5f, pos.y + size.y * 0.43f},
            Rgba(255, 143, 116, 255), title);
        const std::string reason = meshError.empty() ? "轮廓需为无自交的简单多边形" : meshError;
        const float reasonWidth = TextWidth(ImGui::GetFont(), 14.0f, reason.c_str());
        draw->AddText(ImGui::GetFont(), 14.0f,
            {pos.x + std::max(16.0f, (size.x - reasonWidth) * 0.5f), pos.y + size.y * 0.43f + 32.0f},
            Rgba(185, 200, 213, 230), reason.c_str());
        const char* hint = "修正左侧轮廓后自动重建";
        const float hintWidth = TextWidth(ImGui::GetFont(), 12.0f, hint);
        draw->AddText(ImGui::GetFont(), 12.0f,
            {pos.x + (size.x - hintWidth) * 0.5f, pos.y + size.y * 0.43f + 56.0f},
            Rgba(126, 151, 170, 230), hint);
    }

    // Overlay: live mesh badge and camera information.
    const bool live = canDrawMesh;
    draw->AddCircleFilled({pos.x + 22.0f, pos.y + 22.0f}, 4.5f,
        live ? Rgba(94, 238, 171, 255) : Rgba(255, 116, 98, 255), 16);
    draw->AddText(ImGui::GetFont(), 13.0f, {pos.x + 34.0f, pos.y + 13.0f},
        live ? Rgba(114, 236, 179, 255) : Rgba(255, 132, 112, 255),
        live ? "LIVE MESH · 实时三角网格" : "MESH ERROR");
    draw->AddText(ImGui::GetFont(), 18.0f, {pos.x + 20.0f, pos.y + 34.0f},
        Rgba(229, 240, 248, 250), "三维实体预览");
    if (canDrawMesh && physicsWorldReady)
    {
        char physicsLabel[128];
        std::snprintf(physicsLabel, sizeof(physicsLabel), "%s · JOLT 480 Hz · t %.3f s",
            physicsRunning ? "RUNNING" : "PAUSED",
            static_cast<double>(physics.GetTimeSeconds()));
        draw->AddText(ImGui::GetFont(), 12.0f, {pos.x + 20.0f, pos.y + 58.0f},
            physicsRunning ? Rgba(99, 233, 172, 245) : Rgba(250, 188, 96, 235), physicsLabel);
    }
    char cameraLabel[96];
    std::snprintf(cameraLabel, sizeof(cameraLabel), "透视 · AZ %.0f° / EL %.0f° · Z↑",
        static_cast<double>(orbitYawDegrees), static_cast<double>(orbitPitchDegrees));
    const float pillWidth = TextWidth(ImGui::GetFont(), 12.0f, cameraLabel) + 24.0f;
    const ImVec2 pillMin{pos.x + size.x - pillWidth - 16.0f, pos.y + 14.0f};
    draw->AddRectFilled(pillMin, {pillMin.x + pillWidth, pillMin.y + 24.0f},
        Rgba(7, 17, 26, 182), 12.0f);
    draw->AddRect(pillMin, {pillMin.x + pillWidth, pillMin.y + 24.0f},
        Rgba(70, 119, 145, 150), 12.0f, 0, 1.0f);
    draw->AddText(ImGui::GetFont(), 12.0f, {pillMin.x + 12.0f, pillMin.y + 4.0f},
        Rgba(172, 203, 219, 240), cameraLabel);

    // Compact axis gizmo.
    const ImVec2 gizmoOrigin{pos.x + 42.0f, pos.y + size.y - 40.0f};
    draw->AddCircleFilled(gizmoOrigin, 31.0f, Rgba(6, 15, 24, 180), 32);
    draw->AddCircle(gizmoOrigin, 31.0f, Rgba(63, 107, 132, 150), 32, 1.0f);
    if (canDrawMesh)
    {
        struct AxisEntry { V3 direction; ImU32 color; const char* name; };
        const AxisEntry axes[] = {
            {{1.0f, 0.0f, 0.0f}, Rgba(255, 132, 108, 255), "X"},
            {{0.0f, 1.0f, 0.0f}, Rgba(114, 232, 168, 255), "Y"},
            {{0.0f, 0.0f, 1.0f}, Rgba(102, 208, 255, 255), "Z"}};
        for (const AxisEntry& axis : axes)
        {
            const ImVec2 tip{gizmoOrigin.x + Dot(axis.direction, camera.right) * 23.0f,
                gizmoOrigin.y - Dot(axis.direction, camera.up) * 23.0f};
            draw->AddLine(gizmoOrigin, tip, axis.color, 2.0f);
            draw->AddCircleFilled(tip, 2.4f, axis.color, 12);
            const float labelX = gizmoOrigin.x + Dot(axis.direction, camera.right) * 32.0f - 3.0f;
            const float labelY = gizmoOrigin.y - Dot(axis.direction, camera.up) * 32.0f - 7.0f;
            draw->AddText(ImGui::GetFont(), 11.0f, {labelX, labelY}, axis.color, axis.name);
        }
    }
    const char* interaction = "左键拖动环绕 · 滚轮缩放";
    DrawRightAlignedText(draw, ImGui::GetFont(), 12.0f, pos.x + size.x - 16.0f,
        pos.y + size.y - 25.0f, Rgba(138, 173, 192, 210), interaction);
    draw->PopClipRect();
    draw->AddRect(pos, {pos.x + size.x, pos.y + size.y}, Rgba(54, 88, 111, 235), 8.0f, 0, 1.2f);
}

void Blueprint3DWorkbench::Impl::DrawContourEditor(
    const ImVec2 pos, const ImVec2 size, const bool topView)
{
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const int viewId = topView ? 0 : 1;
    ImGui::SetCursorScreenPos(pos);
    ImGui::InvisibleButton(topView ? "##solid3d_editor_xy" : "##solid3d_editor_xz",
        size, ImGuiButtonFlags_MouseButtonLeft);
    const bool hovered = ImGui::IsItemHovered();
    ImGuiIO& io = ImGui::GetIO();
    const ImVec2 mouse = io.MousePos;

    const ImU32 accent = topView ? Rgba(255, 204, 99, 255) : Rgba(104, 212, 245, 255);
    const ImU32 accentSoft = topView ? Rgba(255, 204, 99, 36) : Rgba(104, 212, 245, 36);
    const ImU32 accentBorder = topView ? Rgba(121, 94, 48, 220) : Rgba(43, 110, 138, 230);
    const ImU32 panelBackground = Rgba(11, 19, 28, 255);
    const OrthoView view = MakeOrthoView(pos, size, topView ? kTopDomain : kFrontDomain);

    auto handleScreen = [&](const int index) -> ImVec2 {
        const BlueprintPoint3D& point = topView
            ? solid.topXY[static_cast<std::size_t>(index)]
            : solid.frontXZ[static_cast<std::size_t>(index)];
        return topView ? view.Map(point.x, point.y) : view.Map(point.x, point.z);
    };
    const int handleCount = topView
        ? static_cast<int>(solid.topXY.size())
        : static_cast<int>(solid.frontXZ.size());
    auto pickHandle = [&]() {
        int best = -1;
        float bestDistance = 12.0f;
        for (int i = 0; i < handleCount; ++i)
        {
            const ImVec2 point = handleScreen(i);
            const float distance = std::hypot(mouse.x - point.x, mouse.y - point.y);
            if (distance < bestDistance)
            {
                bestDistance = distance;
                best = i;
            }
        }
        return best;
    };

    int hoveredIndex = -1;
    if (hovered || dragView == viewId)
    {
        const int picked = pickHandle();
        hoveredIndex = picked >= 0 ? picked : (dragView == viewId ? -1 : -1);
    }
    if (hovered && hoveredIndex >= 0)
    {
        hoveredView = viewId;
        hoveredPoint = hoveredIndex;
    }

    if (hovered && ImGui::IsMouseClicked(0))
    {
        const int hit = pickHandle();
        if (hit >= 0)
        {
            selectedView = viewId;
            selectedPoint = hit;
            dragView = viewId;
            dragPoint = hit;
        }
        else if (topView && ImGui::IsMouseDoubleClicked(0))
        {
            int bestEdge = -1;
            float bestDistance = 11.0f;
            float bestT = 0.0f;
            for (int i = 0; i < handleCount; ++i)
            {
                const ImVec2 a = handleScreen(i);
                const ImVec2 b = handleScreen((i + 1) % handleCount);
                float t = 0.0f;
                const float distance = PointSegmentDistance(mouse, a, b, &t);
                if (distance < bestDistance && t > 0.08f && t < 0.92f)
                {
                    bestDistance = distance;
                    bestEdge = i;
                    bestT = t;
                }
            }
            if (bestEdge >= 0)
            {
                const BlueprintPoint3D a = solid.topXY[static_cast<std::size_t>(bestEdge)];
                const BlueprintPoint3D b = solid.topXY[
                    static_cast<std::size_t>((bestEdge + 1) % handleCount)];
                const float newX = SnapValue(a.x + (b.x - a.x) * bestT, snapEnabled, snapStep);
                const float newY = SnapValue(a.y + (b.y - a.y) * bestT, snapEnabled, snapStep);
                if (std::hypot(newX - a.x, newY - a.y) > 0.005f
                    && std::hypot(newX - b.x, newY - b.y) > 0.005f)
                {
                    solid.topXY.insert(solid.topXY.begin() + bestEdge + 1, {newX, newY, 0.0f});
                    selectedView = 0;
                    selectedPoint = bestEdge + 1;
                    SyncFrontXFromTop();
                    presetIndex = -1;
                    RebuildMesh();
                    RefreshAutoCollisionBoxes();
                }
            }
        }
    }

    if (dragView == viewId)
    {
        if (!ImGui::IsMouseDown(0) || dragPoint < 0 || dragPoint >= handleCount)
        {
            dragView = dragPoint = -1;
        }
        else
        {
            float x = 0.0f, a = 0.0f;
            view.Unmap(mouse, x, a);
            if (topView)
            {
                x = std::clamp(SnapValue(x, snapEnabled, snapStep), kTopMinX, kTopMaxX);
                a = std::clamp(SnapValue(a, snapEnabled, snapStep), kTopMinY, kTopMaxY);
                (void)SetTopPoint(dragPoint, x, a);
            }
            else
            {
                float zMin = 0.0f, zMax = 0.0f;
                (void)ReadZExtents(zMin, zMax);
                a = std::clamp(SnapValue(a, snapEnabled, snapStep), kZMin, kZMax);
                if (dragPoint < 2)
                {
                    const float newMin = std::clamp(a, kZMin, zMax - 0.005f);
                    (void)SetZExtents(newMin, zMax);
                }
                else
                {
                    const float newMax = std::clamp(a, zMin + 0.005f, kZMax);
                    (void)SetZExtents(zMin, newMax);
                }
            }
        }
    }

    // Recompute after any edit so the frame shows the rebuilt result immediately.
    const OrthoView freshView = MakeOrthoView(pos, size, topView ? kTopDomain : kFrontDomain);
    auto freshHandle = [&](const int index) -> ImVec2 {
        const BlueprintPoint3D& point = solid.topXY[static_cast<std::size_t>(index)];
        return topView ? freshView.Map(point.x, point.y) : freshView.Map(point.x, point.z);
    };
    // The front editor always holds four extents-derived corners.
    auto freshFrontHandle = [&](const int index) -> ImVec2 {
        const BlueprintPoint3D& point = solid.frontXZ[static_cast<std::size_t>(index)];
        return freshView.Map(point.x, point.z);
    };

    draw->PushClipRect(pos, {pos.x + size.x, pos.y + size.y}, true);
    draw->AddRectFilled(pos, {pos.x + size.x, pos.y + size.y}, panelBackground, 8.0f);
    draw->AddRectFilled(pos, {pos.x + size.x, pos.y + 2.0f}, accent, 8.0f,
        ImDrawFlags_RoundCornersTop);

    // Fixed orthographic grid, aligned to world 25 mm.
    const float step = 0.025f;
    const int xFirst = static_cast<int>(std::ceil(freshView.domain.minX / step));
    const int xLast = static_cast<int>(std::floor(freshView.domain.maxX / step));
    const int aFirst = static_cast<int>(std::ceil(freshView.domain.minA / step));
    const int aLast = static_cast<int>(std::floor(freshView.domain.maxA / step));
    for (int i = xFirst; i <= xLast; ++i)
    {
        const float x = static_cast<float>(i) * step;
        const bool major = (i % 2) == 0;
        const ImU32 color = i == 0 ? Rgba(104, 150, 176, 90)
            : major ? Rgba(51, 82, 105, 86) : Rgba(36, 58, 78, 58);
        draw->AddLine(freshView.Map(x, freshView.domain.minA),
            freshView.Map(x, freshView.domain.maxA), color, 1.0f);
    }
    for (int i = aFirst; i <= aLast; ++i)
    {
        const float a = static_cast<float>(i) * step;
        const bool major = (i % 2) == 0;
        const ImU32 color = i == 0 ? Rgba(104, 150, 176, 90)
            : major ? Rgba(51, 82, 105, 86) : Rgba(36, 58, 78, 58);
        draw->AddLine(freshView.Map(freshView.domain.minX, a),
            freshView.Map(freshView.domain.maxX, a), color, 1.0f);
    }
    if (freshView.domain.minX <= 0.0f && freshView.domain.maxX >= 0.0f)
    {
        draw->AddLine(freshView.Map(0.0f, freshView.domain.minA),
            freshView.Map(0.0f, freshView.domain.maxA), Rgba(105, 161, 192, 125), 1.2f);
    }
    if (freshView.domain.minA <= 0.0f && freshView.domain.maxA >= 0.0f)
    {
        draw->AddLine(freshView.Map(freshView.domain.minX, 0.0f),
            freshView.Map(freshView.domain.maxX, 0.0f), Rgba(105, 161, 192, 125), 1.2f);
    }
    // Coordinate ticks: fixed horizontal X and vertical A axes.
    char tick[24];
    for (int i = 0; i <= 40; i += 10)
    {
        const float x = static_cast<float>(i) / 100.0f;
        std::snprintf(tick, sizeof(tick), "%.1f", static_cast<double>(x));
        const ImVec2 p = freshView.Map(x, freshView.domain.minA);
        const float width = TextWidth(ImGui::GetFont(), 11.0f, tick);
        draw->AddText(ImGui::GetFont(), 11.0f, {p.x - width * 0.5f, freshView.plotMax.y + 5.0f},
            Rgba(130, 159, 180, 225), tick);
    }
    const float aTickStep = topView ? 0.1f : 0.05f;
    for (int i = -40; i <= 40; ++i)
    {
        const float a = static_cast<float>(i) * aTickStep;
        if (a < freshView.domain.minA - 1.0e-4f || a > freshView.domain.maxA + 1.0e-4f) continue;
        if (topView && i < 0) continue;
        std::snprintf(tick, sizeof(tick), topView ? "%.1f" : "%.2f", static_cast<double>(a));
        const ImVec2 p = freshView.Map(freshView.domain.minX, a);
        const float height = 11.0f;
        draw->AddText(ImGui::GetFont(), 11.0f,
            {pos.x + 8.0f, p.y - height * 0.62f}, Rgba(130, 159, 180, 225), tick);
    }

    const bool meshOk = mesh.has_value();
    const ImU32 outlineColor = meshOk ? accent : Rgba(255, 127, 106, 255);
    const ImU32 fillColor = meshOk ? accentSoft : Rgba(255, 108, 92, 28);
    if (meshOk && topView)
    {
        V3 lo{}, hi{};
        (void)MeshBounds(*mesh, lo, hi);
        // Draw the actual ear-clipped cap triangles in the XY sketch, so the
        // sketch fill and the 3D cap visibly share one triangulation.
        for (const std::array<int, 3>& triangle : mesh->triangles)
        {
            const BlueprintPoint3D& a = mesh->vertices[static_cast<std::size_t>(triangle[0])];
            const BlueprintPoint3D& b = mesh->vertices[static_cast<std::size_t>(triangle[1])];
            const BlueprintPoint3D& c = mesh->vertices[static_cast<std::size_t>(triangle[2])];
            if (a.z < hi.z - 1.0e-4f || b.z < hi.z - 1.0e-4f || c.z < hi.z - 1.0e-4f) continue;
            const ImVec2 q[3] = {
                freshView.Map(a.x, a.y), freshView.Map(b.x, b.y), freshView.Map(c.x, c.y)};
            draw->AddTriangleFilled(q[0], q[1], q[2], fillColor);
            draw->AddPolyline(q, 3, meshOk ? Rgba(255, 212, 108, 76) : outlineColor,
                ImDrawFlags_Closed, 1.0f);
        }
    }
    if (topView)
    {
        std::vector<ImVec2> points;
        points.reserve(solid.topXY.size());
        for (const BlueprintPoint3D& point : solid.topXY)
        {
            points.push_back(freshView.Map(point.x, point.y));
        }
        if (points.size() >= 2)
        {
            draw->AddPolyline(points.data(), static_cast<int>(points.size()),
                meshOk ? Rgba(255, 204, 99, 38) : Rgba(255, 108, 92, 32),
                ImDrawFlags_Closed, 6.0f);
            draw->AddPolyline(points.data(), static_cast<int>(points.size()), outlineColor,
                ImDrawFlags_Closed, 2.25f);
        }
    }
    else
    {
        ImVec2 frontPoints[4]{};
        for (int i = 0; i < 4; ++i) frontPoints[i] = freshFrontHandle(i);
        draw->AddConvexPolyFilled(frontPoints, 4, fillColor);
        draw->AddPolyline(frontPoints, 4, meshOk ? Rgba(104, 212, 245, 38) : Rgba(255, 108, 92, 32),
            ImDrawFlags_Closed, 6.0f);
        draw->AddPolyline(frontPoints, 4, outlineColor, ImDrawFlags_Closed, 2.25f);
    }

    if (topView && showPhysicsOverlay)
    {
        // Authored XY footprints of the true XYZ collision boxes and the
        // physical endpoints/connections give immediate 2D editing feedback.
        for (const BlueprintCollisionBox3D& box : mechanism.boxes)
        {
            const ImVec2 a = freshView.Map(box.center.x - box.halfExtents.x,
                box.center.y + box.halfExtents.y);
            const ImVec2 b = freshView.Map(box.center.x + box.halfExtents.x,
                box.center.y - box.halfExtents.y);
            const bool selected = box.id == selectedBoxId;
            const ImU32 boxColor = selected ? Rgba(142, 255, 205, 238) : Rgba(87, 212, 154, 160);
            draw->AddRectFilled(a, b, selected ? Rgba(104, 242, 184, 24) : Rgba(83, 217, 151, 16));
            draw->AddRect(a, b, boxColor, 0.0f, 0, selected ? 2.0f : 1.35f);
            char label[20];
            std::snprintf(label, sizeof(label), "B%d", box.id);
            draw->AddText(ImGui::GetFont(), 10.0f, {a.x + 3.0f, a.y + 2.0f}, boxColor, label);
        }
        for (const Blueprint3DConnection& connection : mechanism.connections)
        {
            const Blueprint3DEndpoint* endpoint = nullptr;
            for (const Blueprint3DEndpoint& candidate : mechanism.endpoints)
            {
                if (candidate.id == connection.endpointId) { endpoint = &candidate; break; }
            }
            if (endpoint == nullptr || connection.kind == Blueprint3DConnectionKind::Hinge)
            {
                if (endpoint != nullptr && connection.kind == Blueprint3DConnectionKind::Hinge)
                {
                    const ImVec2 ep = freshView.Map(endpoint->position.x, endpoint->position.y);
                    const bool selected = connection.id == selectedConnectionId;
                    const ImU32 color = selected ? Rgba(255, 205, 101, 235) : Rgba(255, 166, 92, 200);
                    const float arm = 13.0f;
                    draw->AddLine({ep.x - arm, ep.y}, {ep.x + arm, ep.y}, color, 2.0f);
                    draw->AddLine({ep.x, ep.y - arm}, {ep.x, ep.y + arm}, color, 2.0f);
                    draw->AddCircle(ep, 6.0f, color, 16, 1.6f);
                }
                continue;
            }
            const ImVec2 ep = freshView.Map(endpoint->position.x, endpoint->position.y);
            const ImVec2 anchor = freshView.Map(connection.anchor.x, connection.anchor.y);
            const bool selected = connection.id == selectedConnectionId;
            const ImU32 color = connection.enabled
                ? (selected ? Rgba(255, 209, 108, 240)
                            : connection.kind == Blueprint3DConnectionKind::Spring
                                ? Rgba(255, 159, 84, 220) : Rgba(122, 213, 246, 220))
                : Rgba(133, 148, 160, 150);
            const float dx = anchor.x - ep.x, dy = anchor.y - ep.y;
            const float length = std::hypot(dx, dy);
            if (length > 2.0f)
            {
                if (connection.kind == Blueprint3DConnectionKind::RigidLink)
                {
                    draw->AddLine(ep, anchor, color, selected ? 2.8f : 2.0f);
                }
                else
                {
                    const float ux = dx / length, uy = dy / length;
                    const float amplitude = std::clamp(length * 0.07f, 2.5f, 6.0f);
                    const int segments = 16;
                    ImVec2 points[segments + 1]{};
                    points[0] = ep;
                    for (int i = 1; i < segments; ++i)
                    {
                        const float t = static_cast<float>(i) / static_cast<float>(segments);
                        const float wave = std::sin(t * 3.14159265f * 2.0f * 5.0f)
                            * amplitude * std::sin(t * 3.14159265f);
                        points[i] = {ep.x + dx * t - uy * wave, ep.y + dy * t + ux * wave};
                    }
                    points[segments] = anchor;
                    draw->AddPolyline(points, segments + 1, color, 0, selected ? 2.4f : 1.8f);
                }
            }
            const ImU32 anchorColor = selected ? Rgba(255, 210, 110, 240) : Rgba(255, 166, 92, 220);
            draw->AddRectFilled({anchor.x - 3.0f, anchor.y - 3.0f},
                {anchor.x + 3.0f, anchor.y + 3.0f}, anchorColor);
        }
        for (const Blueprint3DEndpoint& endpoint : mechanism.endpoints)
        {
            const ImVec2 center = freshView.Map(endpoint.position.x, endpoint.position.y);
            const bool selected = endpoint.id == selectedEndpointId;
            draw->AddCircleFilled(center, 4.6f, Rgba(231, 132, 255, 255), 16);
            draw->AddCircle(center, selected ? 7.4f : 6.1f,
                selected ? Rgba(255, 238, 189, 245) : Rgba(35, 16, 46, 230), 18, 1.5f);
            if (selected)
            {
                char label[20];
                std::snprintf(label, sizeof(label), "E%d", endpoint.id);
                draw->AddText(ImGui::GetFont(), 10.0f,
                    {center.x + 7.0f, center.y - 15.0f}, Rgba(244, 183, 255, 245), label);
            }
        }
    }

    // Handles sit above the outline and share selection with the sidebar and
    // the 3D top-cap markers.
    for (int i = 0; i < handleCount; ++i)
    {
        const ImVec2 p = topView ? freshHandle(i) : freshFrontHandle(i);
        const bool selected = selectedView == viewId && selectedPoint == i;
        const bool hoveredHere = hovered && hoveredIndex == i;
        if (selected)
        {
            draw->AddCircleFilled(p, 13.0f, accentSoft, 24);
        }
        draw->AddCircleFilled(p, selected ? 6.2f : 4.7f,
            meshOk ? (selected ? accent : Rgba(12, 27, 40, 255)) : Rgba(27, 18, 22, 255), 20);
        draw->AddCircle(p, selected ? 8.2f : 6.3f,
            selected ? Rgba(255, 243, 198, 250) : (meshOk ? accent : outlineColor), 22,
            selected || hoveredHere ? 2.2f : 1.55f);
        if (selected || hoveredHere)
        {
            char label[24];
            if (topView) std::snprintf(label, sizeof(label), "P%d", i);
            else std::snprintf(label, sizeof(label), i < 2 ? "Z min" : "Z max");
            const float labelWidth = TextWidth(ImGui::GetFont(), 12.0f, label);
            const float labelX = std::clamp(p.x + 11.0f, pos.x + 8.0f, pos.x + size.x - labelWidth - 10.0f);
            const float labelY = std::clamp(p.y - 24.0f, pos.y + 46.0f, pos.y + size.y - 42.0f);
            draw->AddRectFilled({labelX - 5.0f, labelY - 2.0f},
                {labelX + labelWidth + 5.0f, labelY + 17.0f}, Rgba(7, 15, 24, 236), 4.0f);
            draw->AddRect({labelX - 5.0f, labelY - 2.0f},
                {labelX + labelWidth + 5.0f, labelY + 17.0f}, accentBorder, 4.0f, 0, 1.0f);
            draw->AddText(ImGui::GetFont(), 12.0f, {labelX, labelY}, accent, label);
        }
    }

    // Header and footer typography.
    draw->AddCircleFilled({pos.x + 20.0f, pos.y + 21.0f}, 4.0f, accent, 16);
    draw->AddText(ImGui::GetFont(), 16.0f, {pos.x + 31.0f, pos.y + 8.0f},
        meshOk ? Rgba(238, 244, 249, 255) : Rgba(255, 155, 134, 255),
        topView ? "上视图 XY" : "前视图 XZ");
    DrawRightAlignedText(draw, ImGui::GetFont(), 11.0f, pos.x + size.x - 14.0f,
        pos.y + 13.0f, Rgba(133, 160, 181, 230), "FIXED ORTHO · 可编辑");
    draw->AddText(ImGui::GetFont(), 11.0f, {pos.x + 14.0f, pos.y + 30.0f},
        Rgba(126, 152, 173, 225),
        topView ? "X 向右 · Y 向上 · 拖点或双击边插入" : "X 向右 · Z 向上 · 拖上下角改高度");
    const char* badge = topView ? "TOP" : "FRONT";
    const float badgeWidth = TextWidth(ImGui::GetFont(), 10.0f, badge) + 15.0f;
    const ImVec2 badgeMin{pos.x + size.x - badgeWidth - 14.0f, pos.y + 27.0f};
    draw->AddRectFilled(badgeMin, {badgeMin.x + badgeWidth, badgeMin.y + 18.0f},
        topView ? Rgba(77, 61, 31, 205) : Rgba(23, 65, 84, 218), 9.0f);
    draw->AddText(ImGui::GetFont(), 10.0f, {badgeMin.x + 7.0f, badgeMin.y + 3.0f},
        accent, badge);

    char footer[192];
    if (topView)
    {
        std::snprintf(footer, sizeof(footer), "顶点 %d  ·  截面面积 %.4f m²  ·  %s",
            handleCount, static_cast<double>(std::abs(SignedArea(solid.topXY))),
            meshOk ? "三角剖分同步" : "等待有效轮廓");
    }
    else
    {
        float zMin = 0.0f, zMax = 0.0f;
        (void)ReadZExtents(zMin, zMax);
        std::snprintf(footer, sizeof(footer), "底 Z %+.3f m  ·  顶 Z %+.3f m  ·  高度 %.3f m",
            static_cast<double>(zMin), static_cast<double>(zMax),
            static_cast<double>(zMax - zMin));
    }
    draw->AddText(ImGui::GetFont(), 11.0f, {pos.x + 14.0f, pos.y + size.y - 19.0f},
        meshOk ? Rgba(142, 170, 190, 235) : Rgba(255, 144, 124, 235), footer);
    DrawRightAlignedText(draw, ImGui::GetFont(), 11.0f, pos.x + size.x - 14.0f,
        pos.y + size.y - 19.0f,
        meshOk ? Rgba(142, 170, 190, 190) : Rgba(255, 144, 124, 200),
        meshOk ? (topView ? "XY" : "XZ") : "ERR");

    draw->PopClipRect();
    draw->AddRect(pos, {pos.x + size.x, pos.y + size.y}, accentBorder, 8.0f, 0, 1.2f);
}

void Blueprint3DWorkbench::Impl::DrawFooter(const ImVec2 pos, const float width)
{
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(pos, {pos.x + width, pos.y + 34.0f}, Rgba(11, 20, 30, 255), 7.0f);
    draw->AddRect(pos, {pos.x + width, pos.y + 34.0f}, Rgba(45, 72, 94, 230), 7.0f, 0, 1.0f);
    const float textY = pos.y + 9.0f;
    if (mesh)
    {
        draw->AddCircleFilled({pos.x + 18.0f, pos.y + 17.0f}, 4.0f, Rgba(93, 236, 169, 255), 16);
        draw->AddText(ImGui::GetFont(), 12.0f, {pos.x + 28.0f, textY},
            Rgba(118, 231, 180, 255), "网格已同步");
        float x = pos.x + 112.0f;
        auto chip = [&](const char* text, const ImU32 color) {
            const float chipWidth = TextWidth(ImGui::GetFont(), 12.0f, text) + 18.0f;
            draw->AddRectFilled({x, pos.y + 6.0f}, {x + chipWidth, pos.y + 28.0f},
                Rgba(20, 35, 49, 235), 5.0f);
            draw->AddText(ImGui::GetFont(), 12.0f, {x + 9.0f, textY}, color, text);
            x += chipWidth + 6.0f;
        };
        char text[160];
        std::snprintf(text, sizeof(text), "顶点 %zu", mesh->vertices.size());
        chip(text, Rgba(178, 219, 236, 245));
        std::snprintf(text, sizeof(text), "三角面 %zu", mesh->triangles.size());
        chip(text, Rgba(178, 219, 236, 245));
        std::snprintf(text, sizeof(text), "体积 %.5f m³", static_cast<double>(mesh->volume));
        chip(text, Rgba(255, 213, 120, 245));
        std::snprintf(text, sizeof(text), "质心 %.3f, %.3f, %.3f",
            static_cast<double>(mesh->centroid.x), static_cast<double>(mesh->centroid.y),
            static_cast<double>(mesh->centroid.z));
        chip(text, Rgba(162, 200, 219, 235));
        char revision[40];
        std::snprintf(revision, sizeof(revision), "重建 #%d", meshRevision);
        DrawRightAlignedText(draw, ImGui::GetFont(), 11.0f, pos.x + width - 14.0f,
            textY + 1.0f, Rgba(123, 159, 180, 235), revision);
    }
    else
    {
        draw->AddCircleFilled({pos.x + 18.0f, pos.y + 17.0f}, 4.0f, Rgba(255, 111, 92, 255), 16);
        const std::string text = "网格重建失败：" + meshError;
        draw->AddText(ImGui::GetFont(), 12.0f, {pos.x + 28.0f, textY},
            Rgba(255, 142, 121, 255), text.c_str());
    }
    ImGui::Dummy({width, 34.0f});
}

void Blueprint3DWorkbench::Impl::DrawSimulationBar()
{
    const bool running = physicsRunning && physicsWorldReady;
    if (ImGui::Button(running ? "Ⅱ 暂停求解" : "▶ 运行求解", {106.0f, 26.0f}))
    {
        if (running)
        {
            physicsRunning = false;
            physics.SetRunning(false);
            physicsNotice = "已暂停：当前三维姿态保留，可继续检查连接或恢复运行。";
        }
        else
        {
            (void)StartPhysics();
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("重置姿态", {78.0f, 26.0f}))
    {
        physicsRunning = false;
        physicsWorldReady = false;
        physics.SetRunning(false);
        physicsNotice = "已回到设计姿态：Jolt 世界将在下次运行时按当前设计重建。";
    }
    ImGui::SameLine();
    if (ImGui::Checkbox("重力", &physicsGravityEnabled))
    {
        physics.SetGravityScale(physicsGravityEnabled ? physicsGravityScale : 0.0f);
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(48.0f);
    if (ImGui::DragFloat("g", &physicsGravityScale, 0.05f, 0.0f, 3.0f, "%.2f"))
    {
        physicsGravityScale = std::clamp(physicsGravityScale, 0.0f, 3.0f);
        physics.SetGravityScale(physicsGravityEnabled ? physicsGravityScale : 0.0f);
    }
    ImGui::SameLine();
    ImGui::Checkbox("代理", &showPhysicsOverlay);
    ImGui::SameLine(0.0f, 12.0f);
    if (running)
    {
        ImGui::TextColored({0.45f, 0.93f, 0.68f, 1.0f},
            "● Jolt 480 Hz · %d 体 · t %.3f s · 约束误差 %.5f",
            physics.GetBodyCount(),
            static_cast<double>(physics.GetTimeSeconds()),
            static_cast<double>(physics.GetMaxConstraintError()));
    }
    else if (physicsWorldReady)
    {
        ImGui::TextColored({0.98f, 0.75f, 0.36f, 1.0f},
            "Ⅱ 已暂停 · %d 体 · t %.3f s · 约束误差 %.5f",
            physics.GetBodyCount(),
            static_cast<double>(physics.GetTimeSeconds()),
            static_cast<double>(physics.GetMaxConstraintError()));
    }
    else
    {
        ImGui::TextDisabled("未运行 · 运行求解时重建 Jolt 世界");
    }
}

void Blueprint3DWorkbench::Impl::DrawWorkspace()
{
    EnsureInitialized();
    SyncActivePartToParts();
    if (physicsRunning && physicsWorldReady)
    {
        physics.Advance(ImGui::GetIO().DeltaTime);
    }
    // Toolbar row: orbit presets and inspection switches.
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored({0.94f, 0.77f, 0.36f, 1.0f}, "三维蓝图");
    ImGui::SameLine(0.0f, 7.0f);
    ImGui::TextColored(mesh ? ImVec4{0.43f, 0.92f, 0.69f, 1.0f}
                            : ImVec4{1.0f, 0.50f, 0.44f, 1.0f},
        mesh ? "● LIVE" : "● ERROR");
    ImGui::SameLine(0.0f, 16.0f);
    if (ImGui::SmallButton("轴测")) SelectOrbitPreset(0);
    ImGui::SameLine();
    if (ImGui::SmallButton("俯视")) SelectOrbitPreset(1);
    ImGui::SameLine();
    if (ImGui::SmallButton("正视")) SelectOrbitPreset(2);
    ImGui::SameLine(0.0f, 14.0f);
    ImGui::Checkbox("三角线框", &showWireframe);
    ImGui::SameLine();
    ImGui::Checkbox("轮廓点", &showVertices);
    ImGui::SameLine(0.0f, 12.0f);
    if (ImGui::SmallButton("复位视角")) ResetOrbit();
    DrawSimulationBar();

    const ImVec2 area = ImGui::GetContentRegionAvail();
    const ImVec2 areaOrigin = ImGui::GetCursorScreenPos();
    const float footerHeight = 34.0f;
    const float gap = 7.0f;
    float heroHeight = std::clamp((area.y - footerHeight - gap * 2.0f) * 0.44f, 205.0f, 410.0f);
    float editorHeight = area.y - heroHeight - footerHeight - gap * 2.0f;
    if (editorHeight < 176.0f)
    {
        heroHeight = std::max(170.0f, area.y - footerHeight - gap * 2.0f - 176.0f);
        editorHeight = std::max(140.0f, area.y - heroHeight - footerHeight - gap * 2.0f);
    }

    hoveredView = hoveredPoint = -1;
    const ImVec2 viewportPos = areaOrigin;
    DrawSolidViewport(viewportPos, {area.x, heroHeight});

    const float editorWidth = std::max(160.0f, (area.x - 8.0f) * 0.5f);
    const float editorTop = areaOrigin.y + heroHeight + gap;
    const ImVec2 topPos{areaOrigin.x, editorTop};
    ImGui::SetCursorScreenPos(topPos);
    DrawContourEditor(topPos, {editorWidth, editorHeight}, true);
    const ImVec2 frontPos{areaOrigin.x + editorWidth + 8.0f, editorTop};
    ImGui::SetCursorScreenPos(frontPos);
    DrawContourEditor(frontPos, {editorWidth, editorHeight}, false);
    const float footerWidth = std::max(100.0f, area.x);
    const ImVec2 footerPos{areaOrigin.x, editorTop + editorHeight + gap};
    ImGui::SetCursorScreenPos(footerPos);
    DrawFooter(footerPos, footerWidth);

    if (pointerDemoActive)
    {
        ImGuiIO& io = ImGui::GetIO();
        const OrthoView pointerMap = MakeOrthoView(
            pointerDemoView == 0 ? topPos : frontPos,
            {editorWidth, editorHeight},
            pointerDemoView == 0 ? kTopDomain : kFrontDomain);
        if (pointerDemoStage == 0)
        {
            if (pointerDemoView == 0 && solid.topXY.size() > 4)
            {
                pointerDemoStart = pointerMap.Map(solid.topXY[4].x, solid.topXY[4].y);
                pointerDemoTarget = pointerMap.Map(0.345f, 0.325f);
                SetMousePosition(static_cast<int>(pointerDemoStart.x),
                    static_cast<int>(pointerDemoStart.y));
            }
            else if (pointerDemoView == 1 && solid.frontXZ.size() > 2)
            {
                pointerDemoStart = pointerMap.Map(solid.frontXZ[2].x, solid.frontXZ[2].z);
                pointerDemoTarget = pointerMap.Map(solid.frontXZ[2].x, 0.075f);
                SetMousePosition(static_cast<int>(pointerDemoStart.x),
                    static_cast<int>(pointerDemoStart.y));
            }
            pointerDemoStage = 1;
        }
        else if (pointerDemoStage == 1)
        {
            SetMousePosition(static_cast<int>(pointerDemoStart.x),
                static_cast<int>(pointerDemoStart.y));
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
            pointerDemoStage = 2;
        }
        else if (pointerDemoStage == 2)
        {
            SetMousePosition(static_cast<int>(pointerDemoTarget.x),
                static_cast<int>(pointerDemoTarget.y));
            pointerDemoStage = 3;
        }
        else if (pointerDemoStage == 3)
        {
            SetMousePosition(static_cast<int>(pointerDemoTarget.x),
                static_cast<int>(pointerDemoTarget.y));
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
            pointerDemoStage = 4;
        }
        else
        {
            // Move the capture cursor off the editors after the drag so the
            // verification frame shows only the selected handle, not a stale
            // hover state left on the other profile.
            SetMousePosition(12, 12);
            pointerDemoActive = false;
        }
    }
}

void Blueprint3DWorkbench::Impl::SetupTriggerAnchorDemo()
{
    // The trigger stays as authored; append a second editable polygon as a
    // fixed spring mounting saddle. The trigger's return spring is retargeted
    // from the abstract frame anchor to endpoint E1 on this new 3D part.
    LoadPreset(4);
    NewBlankSolid();
    const int anchorId = solid.id;
    solid.name = "扳机回位弹簧固定座";
    solid.mass = 0.25f;
    solid.topXY = {
        {0.220f, 0.190f, 0.0f}, {0.270f, 0.190f, 0.0f},
        {0.270f, 0.250f, 0.0f}, {0.220f, 0.250f, 0.0f}};
    SyncFrontExtents(0.015f, 0.080f);
    CopyNameToBuffer();
    mechanism.fixed = true;
    mechanism.gravityAcceleration = -2.4f;
    mechanism.endpoints = {{1, {0.225f, 0.210f, 0.055f}}};
    mechanism.connections.clear();
    mechanism.boxes.clear();
    collisionCellSize = 0.0125f;
    autoCollisionBoxes = true;
    RebuildMesh();
    (void)GenerateAutoCollisionBoxes(collisionCellSize);
    selectedEndpointId = 1;
    selectedConnectionId = 0;
    anchorEndpointId = 1;
    selectedBoxId = mechanism.boxes.empty() ? 0 : mechanism.boxes.front().id;
    SyncActivePartToParts();
    SwitchActivePart(0);
    for (Blueprint3DConnection& connection : mechanism.connections)
    {
        if (connection.kind != Blueprint3DConnectionKind::Spring) continue;
        connection.targetPartId = anchorId;
        connection.targetEndpointId = 1;
        connection.anchor = {0.225f, 0.210f, 0.055f};
        for (const Blueprint3DEndpoint& endpoint : mechanism.endpoints)
        {
            if (endpoint.id == connection.endpointId)
            {
                connection.restLength = Length(ToV3(connection.anchor)
                    - ToV3(endpoint.position));
                break;
            }
        }
    }
    selectedEndpointId = 2;
    selectedConnectionId = 2;
    anchorEndpointId = 2;
    physicsGravityEnabled = true;
    InvalidatePhysics();
    physicsNotice = "装配示例：已把扳机回位弹簧从机架锚点改接到新零件 #"
        + std::to_string(anchorId) + " 的端点 E1；两件一起进入 Jolt 与行为包投影。";
    bakeTriggerNotice.clear();
    bakeHammerNotice.clear();
}

void Blueprint3DWorkbench::Impl::ApplyCaptureScenario(const std::string& scenario)
{
    EnsureInitialized();
    if (scenario == "edit" || scenario == "contour-edit")
    {
        if (solid.topXY.size() > 4)
        {
            (void)SetTopPoint(4, 0.345f, 0.325f);
            float zMin = 0.0f, zMax = 0.0f;
            (void)ReadZExtents(zMin, zMax);
            (void)SetZExtents(zMin, 0.075f);
            selectedView = 0;
            selectedPoint = 4;
        }
    }
    else if (scenario == "front-edit")
    {
        (void)SetZExtents(-0.065f, 0.078f);
        selectedView = 1;
        selectedPoint = 2;
        orbitYawDegrees = -38.0f;
        orbitPitchDegrees = 22.0f;
        orbitZoom = 1.12f;
    }
    else if (scenario == "orbit")
    {
        orbitYawDegrees = -124.0f;
        orbitPitchDegrees = 26.0f;
        orbitZoom = 1.05f;
    }
    else if (scenario == "preset-l")
    {
        LoadPreset(1);
    }
    else if (scenario == "preset-dovetail")
    {
        LoadPreset(2);
    }
    else if (scenario == "preset-bolt")
    {
        LoadPreset(3);
    }
    else if (scenario == "invalid")
    {
        if (solid.topXY.size() > 4)
        {
            (void)SetTopPoint(4, 0.175f, 0.180f);
        }
    }
    else if (scenario == "pointer-edit")
    {
        // The frame-end tick feeds real ImGui pointer events through
        // InvisibleButton -> handle hit-test -> drag -> SetTopPoint, proving
        // the editable canvas path itself rather than only the model helper.
        pointerDemoActive = true;
        pointerDemoStage = 0;
        pointerDemoView = 0;
    }
    else if (scenario == "pointer-front-edit")
    {
        // Same real pointer path, but through the XZ editor's Z-max handle.
        pointerDemoActive = true;
        pointerDemoStage = 0;
        pointerDemoView = 1;
    }
    else if (scenario == "physics" || scenario == "physics-run")
    {
        if (StartPhysics())
        {
            // Deterministic warm-up through the same 480 Hz Advance() path the
            // interactive run button uses, so the capture shows a moved body.
            physics.Advance(0.32);
        }
    }
    else if (scenario == "bake-panel")
    {
        bakePanelOpen = true;
        scrollToBakeNext = true;
    }
    else if (scenario == "collision-panel")
    {
        scrollToPhysicsPanel = true;
    }
    else if (scenario == "trigger-design")
    {
        LoadPreset(4);
    }
    else if (scenario == "new-blank")
    {
        NewBlankSolid();
    }
    else if (scenario == "trigger-bake")
    {
        LoadPreset(4);
        BakeTriggerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
    }
    else if (scenario == "trigger-bake-trace")
    {
        LoadPreset(4);
        BakeTriggerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
        scrollToBakeDiagnosticsNext = true;
    }
    else if (scenario == "trigger-bake-fail")
    {
        LoadPreset(4);
        bakeTriggerFingerForce = 0.005f;
        BakeTriggerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
        scrollToBakeChartNext = true;
    }
    else if (scenario == "trigger-bake-chart")
    {
        LoadPreset(4);
        BakeTriggerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
        scrollToBakeChartNext = true;
    }
    else if (scenario == "trigger-bake-blocked")
    {
        LoadPreset(4);
        mechanism.fixed = true;
        BakeTriggerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
        scrollToBakeDiagnosticsNext = true;
    }
    else if (scenario == "trigger-apply" || scenario == "trigger-fire"
        || scenario == "trigger-install")
    {
        LoadPreset(4);
        BakeTriggerFromCurrent(true);
    }
    else if (scenario == "trigger-pair")
    {
        SetupTriggerAnchorDemo();
    }
    else if (scenario == "trigger-pair-run")
    {
        SetupTriggerAnchorDemo();
        if (StartPhysics())
        {
            physics.Advance(0.32);
        }
    }
    else if (scenario == "trigger-pair-bake")
    {
        SetupTriggerAnchorDemo();
        BakeTriggerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
    }
    else if (scenario == "bake-trigger")
    {
        BakeTriggerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
    }
    else if (scenario == "bake-hammer")
    {
        BakeHammerFromCurrent(false);
        bakePanelOpen = true;
        scrollToBakeNext = true;
    }
}

#endif // GUNFORGE_ENABLE_IMGUI

Blueprint3DWorkbench::Blueprint3DWorkbench() = default;
Blueprint3DWorkbench::~Blueprint3DWorkbench() = default;

void Blueprint3DWorkbench::Initialize()
{
#if GUNFORGE_ENABLE_IMGUI
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    impl_->EnsureInitialized();
#endif
}

void Blueprint3DWorkbench::Shutdown()
{
#if GUNFORGE_ENABLE_IMGUI
    impl_.reset();
#endif
}

void Blueprint3DWorkbench::ResetDefault()
{
#if GUNFORGE_ENABLE_IMGUI
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    impl_->ResetDefault();
#endif
}

bool Blueprint3DWorkbench::DrawParams()
{
#if GUNFORGE_ENABLE_IMGUI
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    return impl_->DrawParams();
#else
    return false;
#endif
}

void Blueprint3DWorkbench::DrawWorkspace(const float availableHeight)
{
    (void)availableHeight;
#if GUNFORGE_ENABLE_IMGUI
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    impl_->DrawWorkspace();
#endif
}

void Blueprint3DWorkbench::ApplyCaptureScenario(const std::string& scenario)
{
#if GUNFORGE_ENABLE_IMGUI
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    impl_->ApplyCaptureScenario(scenario);
#else
    (void)scenario;
#endif
}

Blueprint3DBakeEvents Blueprint3DWorkbench::TakeBakeEvents()
{
    Blueprint3DBakeEvents events;
#if GUNFORGE_ENABLE_IMGUI
    if (impl_ != nullptr)
    {
        events.triggerPackage = std::move(impl_->pendingTriggerPackage);
        events.hammerPackage = std::move(impl_->pendingHammerPackage);
        events.applyTriggerToPrototype = impl_->pendingApplyTrigger;
        events.applyHammerToPrototype = impl_->pendingApplyHammer;
        events.message = impl_->pendingBakeMessage;
        events.success = impl_->pendingBakeSuccess;
        impl_->pendingTriggerPackage.reset();
        impl_->pendingHammerPackage.reset();
        impl_->pendingApplyTrigger = false;
        impl_->pendingApplyHammer = false;
        impl_->pendingBakeMessage.clear();
        impl_->pendingBakeSuccess = false;
    }
#endif
    return events;
}

} // namespace gunforge
