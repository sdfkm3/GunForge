#include "modules/PaintedPartAssembly.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>

#include "physics/PhysicsWorld.hpp"

namespace gunforge
{

namespace
{
constexpr double kFixedStepSeconds = 1.0 / 480.0;
constexpr float kGravity = -9.81f;
constexpr float kMinRodLength = 0.02f;

void ExpandBlueprintBounds(const BlueprintShape& shape,
    float& minX, float& minY, float& maxX, float& maxY)
{
    auto include = [&](const float x, const float y) {
        minX = std::min(minX, x);
        minY = std::min(minY, y);
        maxX = std::max(maxX, x);
        maxY = std::max(maxY, y);
    };
    if (shape.type == BlueprintShapeType::Line || shape.type == BlueprintShapeType::Rectangle)
    {
        include(shape.startX, shape.startY);
        include(shape.endX, shape.endY);
        return;
    }
    const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
    if (shape.type == BlueprintShapeType::Circle)
    {
        include(shape.startX - radius, shape.startY - radius);
        include(shape.startX + radius, shape.startY + radius);
        return;
    }
    const float startAngle = std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
    const int segments = std::max(8, static_cast<int>(std::ceil(std::abs(shape.sweepAngle) / 0.12f)));
    for (int i = 0; i <= segments; ++i)
    {
        const float t = static_cast<float>(i) / static_cast<float>(segments);
        const float angle = startAngle + shape.sweepAngle * t;
        include(shape.startX + radius * std::cos(angle), shape.startY + radius * std::sin(angle));
    }
}
}

struct PaintedPartAssembly::Impl
{
    struct AppliedForce
    {
        int partId = 0;
        float worldX = 0.0f;
        float worldY = 0.0f;
        float forceX = 0.0f;
        float forceY = 0.0f;
    };

    bool initialized = false;
    PhysicsWorld world;
    std::vector<PaintedGunPart> parts;
    std::vector<PaintedConnection> connections;
    std::vector<std::pair<int, unsigned int>> handles;
    std::vector<AppliedForce> externalForces;
    int nextPartId = 1;
    int nextBoxId = 1;
    int nextEndpointId = 1;
    int nextShapeId = 1;
    int nextConnectionId = 1;
    bool running = false;
    float gravityScale = 1.0f;
    double accumulatorSeconds = 0.0;
    float timeSeconds = 0.0f;
    std::string lastError;

    [[nodiscard]] int FindPartIndex(const int id) const
    {
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            if (parts[i].id == id) return static_cast<int>(i);
        }
        return -1;
    }

    [[nodiscard]] int FindEndpointIndex(const PaintedGunPart& part, const int id) const
    {
        for (std::size_t i = 0; i < part.endpoints.size(); ++i)
        {
            if (part.endpoints[i].id == id) return static_cast<int>(i);
        }
        return -1;
    }

    [[nodiscard]] const PaintEndpoint* FindEndpoint(const int partId, const int endpointId) const
    {
        const int partIndex = FindPartIndex(partId);
        if (partIndex < 0) return nullptr;
        const PaintedGunPart& part = parts[static_cast<std::size_t>(partIndex)];
        for (const PaintEndpoint& endpoint : part.endpoints)
        {
            if (endpoint.id == endpointId) return &endpoint;
        }
        return nullptr;
    }

    [[nodiscard]] unsigned int HandleForPart(const int partId) const
    {
        for (const auto& entry : handles)
        {
            if (entry.first == partId) return entry.second;
        }
        return 0;
    }

    void ComputeOrigins()
    {
        for (PaintedGunPart& part : parts)
        {
            if (!part.shapes.empty())
            {
                float minX = 1.0e9f, minY = 1.0e9f, maxX = -1.0e9f, maxY = -1.0e9f;
                for (const BlueprintShape& shape : part.shapes)
                {
                    ExpandBlueprintBounds(shape, minX, minY, maxX, maxY);
                }
                part.originX = (minX + maxX) * 0.5f;
                part.originY = (minY + maxY) * 0.5f;
                continue;
            }
            double sumX = 0.0;
            double sumY = 0.0;
            int count = 0;
            if (part.mask.size() == static_cast<std::size_t>(kGridWidth * kGridHeight))
            {
                for (int y = 0; y < kGridHeight; ++y)
                {
                    for (int x = 0; x < kGridWidth; ++x)
                    {
                        if (part.mask[static_cast<std::size_t>(y * kGridWidth + x)] == 0)
                        {
                            continue;
                        }
                        sumX += kWorldMinX + (static_cast<float>(x) + 0.5f) * kCellSize;
                        sumY += kWorldMinY + (static_cast<float>(y) + 0.5f) * kCellSize;
                        ++count;
                    }
                }
            }
            if (count > 0)
            {
                part.originX = static_cast<float>(sumX / static_cast<double>(count));
                part.originY = static_cast<float>(sumY / static_cast<double>(count));
            }
            else if (!part.boxes.empty())
            {
                float x = 0.0f, y = 0.0f;
                for (const PaintCollisionBox& box : part.boxes)
                {
                    x += box.centerX;
                    y += box.centerY;
                }
                part.originX = x / static_cast<float>(part.boxes.size());
                part.originY = y / static_cast<float>(part.boxes.size());
            }
            else
            {
                part.originX = 0.0f;
                part.originY = 0.0f;
            }
        }
    }

    bool Rebuild()
    {
        lastError.clear();
        world.Shutdown();
        PhysicsWorld::Settings settings;
        settings.fixedStepsPerSecond = 480;
        settings.collisionSteps = 1;
        settings.startPaused = true;
        if (!world.Initialize(settings))
        {
            lastError = "手绘零件 Jolt 世界初始化失败";
            return false;
        }
        ComputeOrigins();
        handles.clear();
        externalForces.clear();
        for (const PaintedGunPart& part : parts)
        {
            unsigned int handle = 0;
            if (!part.boxes.empty())
            {
                std::vector<PhysicsWorld::LocalCollisionBox> localBoxes;
                localBoxes.reserve(part.boxes.size());
                for (const PaintCollisionBox& box : part.boxes)
                {
                    PhysicsWorld::LocalCollisionBox local;
                    local.centerX = box.centerX - part.originX;
                    local.centerY = box.centerY - part.originY;
                    local.halfWidth = box.halfWidth;
                    local.halfHeight = box.halfHeight;
                    localBoxes.push_back(local);
                }
                if (!world.CreateCompoundBoxBody(part.originX, part.originY, localBoxes,
                        part.mass, part.halfDepth, part.fixed, handle))
                {
                    lastError = "为手绘零件创建复合碰撞箱刚体失败：" + part.name;
                    return false;
                }
            }
            handles.emplace_back(part.id, handle);
        }
        for (const PaintedConnection& connection : connections)
        {
            if (!connection.enabled)
            {
                continue;
            }
            if (connection.kind == PaintedConnectionKind::Spring)
            {
                continue;
            }
            const unsigned int handleA = HandleForPart(connection.partA);
            if (handleA == 0)
            {
                continue;
            }
            const PaintEndpoint* endpointA = FindEndpoint(connection.partA, connection.endpointA);
            if (endpointA == nullptr)
            {
                continue;
            }
            if (connection.kind == PaintedConnectionKind::RigidLink)
            {
                const unsigned int handleB = HandleForPart(connection.partB);
                const PaintEndpoint* endpointB = FindEndpoint(connection.partB, connection.endpointB);
                if (handleB == 0 || endpointB == nullptr)
                {
                    continue;
                }
                if (!world.CreateDistanceLink(handleA, endpointA->x, endpointA->y,
                        handleB, endpointB->x, endpointB->y, connection.restLength))
                {
                    lastError = "创建手绘零件刚性连杆 DistanceConstraint 失败";
                    return false;
                }
            }
            else if (connection.partB == 0)
            {
                if (!world.CreateRevoluteJoint(handleA, endpointA->x, endpointA->y,
                        0, endpointA->x, endpointA->y))
                {
                    lastError = "创建手绘零件机架铰链失败";
                    return false;
                }
            }
            else
            {
                const unsigned int handleB = HandleForPart(connection.partB);
                const PaintEndpoint* endpointB = FindEndpoint(connection.partB, connection.endpointB);
                if (handleB == 0 || endpointB == nullptr)
                {
                    continue;
                }
                if (!world.CreateRevoluteJoint(handleA, endpointA->x, endpointA->y,
                        handleB, endpointB->x, endpointB->y))
                {
                    lastError = "创建手绘零件两体铰链失败";
                    return false;
                }
            }
        }
        accumulatorSeconds = 0.0;
        timeSeconds = 0.0f;
        world.SetPaused(!running);
        return true;
    }
};

PaintedPartAssembly::PaintedPartAssembly() = default;
PaintedPartAssembly::~PaintedPartAssembly() = default;

bool PaintedPartAssembly::Initialize(std::string* errorMessage)
{
    if (impl_ != nullptr && impl_->initialized)
    {
        return true;
    }
    impl_ = std::make_unique<Impl>();
    impl_->initialized = true;
    if (!impl_->Rebuild())
    {
        if (errorMessage != nullptr) *errorMessage = impl_->lastError;
        return false;
    }
    if (errorMessage != nullptr) errorMessage->clear();
    return true;
}

void PaintedPartAssembly::Shutdown()
{
    if (impl_ != nullptr) impl_->world.Shutdown();
    impl_.reset();
}

bool PaintedPartAssembly::IsInitialized() const
{
    return impl_ != nullptr && impl_->initialized;
}

const std::string& PaintedPartAssembly::GetLastError() const
{
    static const std::string empty;
    return impl_ != nullptr ? impl_->lastError : empty;
}

void PaintedPartAssembly::Clear()
{
    if (!IsInitialized()) return;
    impl_->parts.clear();
    impl_->connections.clear();
    impl_->handles.clear();
    impl_->externalForces.clear();
    impl_->nextPartId = impl_->nextBoxId = impl_->nextEndpointId = impl_->nextConnectionId
        = impl_->nextShapeId = 1;
    impl_->running = false;
    impl_->gravityScale = 1.0f;
    (void)impl_->Rebuild();
}

std::string PaintedPartAssembly::SerializeBlueprint() const
{
    std::ostringstream out;
    out << std::setprecision(9);
    out << "GUNFORGE_BLUEPRINT 1\n";
    const std::vector<PaintedGunPart> parts = GetParts();
    const std::vector<PaintedConnection> connections = GetConnections();
    out << "PARTS " << parts.size() << '\n';
    for (std::size_t pi = 0; pi < parts.size(); ++pi)
    {
        const PaintedGunPart& part = parts[pi];
        out << "PART " << std::quoted(part.name) << ' ' << part.mass << ' '
            << (part.fixed ? 1 : 0) << '\n';
        out << "SHAPES " << part.shapes.size() << '\n';
        for (const BlueprintShape& shape : part.shapes)
        {
            out << "SHAPE " << static_cast<int>(shape.type) << ' '
                << shape.startX << ' ' << shape.startY << ' '
                << shape.endX << ' ' << shape.endY << ' '
                << shape.sweepAngle << '\n';
        }
        out << "BOXES " << part.boxes.size() << '\n';
        for (const PaintCollisionBox& box : part.boxes)
        {
            out << "BOX " << box.centerX << ' ' << box.centerY << ' '
                << box.halfWidth << ' ' << box.halfHeight << '\n';
        }
        out << "ENDPOINTS " << part.endpoints.size() << '\n';
        for (const PaintEndpoint& endpoint : part.endpoints)
        {
            out << "ENDPOINT " << endpoint.x << ' ' << endpoint.y << '\n';
        }
    }
    std::map<int, std::size_t> partIndex;
    for (std::size_t i = 0; i < parts.size(); ++i) partIndex[parts[i].id] = i;
    out << "CONNECTIONS " << connections.size() << '\n';
    for (const PaintedConnection& c : connections)
    {
        const auto findEndpointIndex = [&](const int partId, const int endpointId) -> int {
            const auto it = partIndex.find(partId);
            if (it == partIndex.end()) return -1;
            const auto& endpoints = parts[it->second].endpoints;
            for (std::size_t i = 0; i < endpoints.size(); ++i)
            {
                if (endpoints[i].id == endpointId) return static_cast<int>(i);
            }
            return -1;
        };
        const int a = partIndex.count(c.partA) ? static_cast<int>(partIndex.at(c.partA)) : -1;
        const int b = partIndex.count(c.partB) ? static_cast<int>(partIndex.at(c.partB)) : -1;
        out << "CONNECTION " << static_cast<int>(c.kind) << ' '
            << a << ' ' << findEndpointIndex(c.partA, c.endpointA) << ' '
            << b << ' ' << (b >= 0 ? findEndpointIndex(c.partB, c.endpointB) : -1) << ' '
            << c.restLength << ' ' << c.groundAnchorX << ' ' << c.groundAnchorY << ' '
            << c.stiffness << ' ' << c.damping << ' ' << (c.enabled ? 1 : 0) << '\n';
    }
    return out.str();
}

bool PaintedPartAssembly::LoadBlueprint(const std::string& data, std::string* errorMessage)
{
    const auto fail = [&](const std::string& message) {
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    };
    if (errorMessage != nullptr) errorMessage->clear();
    std::istringstream in(data);
    std::string magic;
    int version = 0;
    if (!(in >> magic >> version) || magic != "GUNFORGE_BLUEPRINT" || version != 1)
    {
        return fail("不是有效的 GunForge 蓝图文件（需要 GUNFORGE_BLUEPRINT 1）");
    }
    PaintedPartAssembly temp;
    std::string initError;
    if (!temp.Initialize(&initError)) return fail("加载蓝图求解世界失败：" + initError);
    std::string word;
    int partCount = 0;
    if (!(in >> word >> partCount) || word != "PARTS" || partCount < 0 || partCount > 1000)
    {
        return fail("蓝图文件损坏：PARTS 数量无效");
    }
    std::vector<int> newPartIds;
    std::vector<std::vector<int>> newEndpointIds;
    for (int pi = 0; pi < partCount; ++pi)
    {
        std::string name;
        float mass = 1.0f;
        int fixed = 0;
        if (!(in >> word) || word != "PART" || !(in >> std::quoted(name) >> mass >> fixed)
            || !std::isfinite(mass) || mass <= 0.0f)
        {
            return fail("蓝图文件损坏：PART #" + std::to_string(pi) + " 无效");
        }
        const int newPart = temp.AddPart(name);
        if (newPart == 0) return fail("载入零件失败：" + temp.GetLastError());
        (void)temp.SetPartMass(newPart, mass);
        (void)temp.SetPartFixed(newPart, fixed != 0);
        newPartIds.push_back(newPart);
        int shapeCount = 0;
        if (!(in >> word >> shapeCount) || word != "SHAPES" || shapeCount < 0 || shapeCount > 10000)
        {
            return fail("蓝图文件损坏：SHAPES 数量无效");
        }
        for (int si = 0; si < shapeCount; ++si)
        {
            int type = -1;
            float sx = 0, sy = 0, ex = 0, ey = 0, sweep = 0;
            if (!(in >> word) || word != "SHAPE"
                || !(in >> type >> sx >> sy >> ex >> ey >> sweep)
                || !std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(ex)
                || !std::isfinite(ey) || !std::isfinite(sweep))
            {
                return fail("蓝图文件损坏：SHAPE 数据无效");
            }
            int newShape = 0;
            if (type == static_cast<int>(BlueprintShapeType::Line))
                newShape = temp.AddBlueprintLine(newPart, sx, sy, ex, ey);
            else if (type == static_cast<int>(BlueprintShapeType::Rectangle))
                newShape = temp.AddBlueprintRectangle(newPart, sx, sy, ex, ey);
            else if (type == static_cast<int>(BlueprintShapeType::Circle))
                newShape = temp.AddBlueprintCircle(newPart, sx, sy, std::hypot(ex - sx, ey - sy));
            else if (type == static_cast<int>(BlueprintShapeType::Arc))
                newShape = temp.AddBlueprintArc(newPart, sx, sy, std::hypot(ex - sx, ey - sy),
                    std::atan2(ey - sy, ex - sx), sweep);
            if (newShape == 0) return fail("蓝图文件图元参数无效或超出范围");
        }
        int boxCount = 0;
        if (!(in >> word >> boxCount) || word != "BOXES" || boxCount < 0 || boxCount > 10000)
        {
            return fail("蓝图文件损坏：BOXES 数量无效");
        }
        for (int bi = 0; bi < boxCount; ++bi)
        {
            float cx = 0, cy = 0, hw = 0, hh = 0;
            if (!(in >> word) || word != "BOX" || !(in >> cx >> cy >> hw >> hh)
                || (temp.AddCollisionBox(newPart, cx, cy, hw, hh) == 0))
            {
                return fail("蓝图文件损坏：BOX 数据无效");
            }
        }
        int endpointCount = 0;
        if (!(in >> word >> endpointCount) || word != "ENDPOINTS"
            || endpointCount < 0 || endpointCount > 10000)
        {
            return fail("蓝图文件损坏：ENDPOINTS 数量无效");
        }
        newEndpointIds.emplace_back();
        for (int ei = 0; ei < endpointCount; ++ei)
        {
            float x = 0, y = 0;
            if (!(in >> word) || word != "ENDPOINT" || !(in >> x >> y))
            {
                return fail("蓝图文件损坏：ENDPOINT 数据无效");
            }
            const int newEndpoint = temp.AddEndpoint(newPart, x, y);
            if (newEndpoint == 0) return fail("蓝图文件端点无效");
            newEndpointIds.back().push_back(newEndpoint);
        }
    }
    int connectionCount = 0;
    if (!(in >> word >> connectionCount) || word != "CONNECTIONS"
        || connectionCount < 0 || connectionCount > 10000)
    {
        return fail("蓝图文件损坏：CONNECTIONS 数量无效");
    }
    for (int ci = 0; ci < connectionCount; ++ci)
    {
        int kind = 0, pa = -1, ea = -1, pb = -1, eb = -1, enabled = 1;
        float restLength = 0, groundX = 0, groundY = 0, stiffness = 0, damping = 0;
        if (!(in >> word) || word != "CONNECTION"
            || !(in >> kind >> pa >> ea >> pb >> eb >> restLength >> groundX >> groundY
                >> stiffness >> damping >> enabled)
            || pa < 0 || pa >= partCount
            || ea < 0 || ea >= static_cast<int>(newEndpointIds[pa].size())
            || (kind != static_cast<int>(PaintedConnectionKind::Hinge) && pb < 0)
            || (pb >= 0 && (pb >= partCount || eb < 0
                || eb >= static_cast<int>(newEndpointIds[pb].size()))))
        {
            return fail("蓝图文件损坏：CONNECTION #" + std::to_string(ci) + " 数据无效");
        }
        const int partA = newPartIds[pa];
        const int endpointA = newEndpointIds[pa][ea];
        int newConnection = 0;
        if (kind == static_cast<int>(PaintedConnectionKind::Hinge))
        {
            newConnection = temp.ConnectHinge(partA, endpointA,
                pb >= 0 ? newPartIds[pb] : 0, pb >= 0 ? newEndpointIds[pb][eb] : 0);
        }
        else if (kind == static_cast<int>(PaintedConnectionKind::RigidLink))
        {
            newConnection = temp.ConnectRigidLink(partA, endpointA,
                newPartIds[pb], newEndpointIds[pb][eb]);
        }
        else if (kind == static_cast<int>(PaintedConnectionKind::Spring))
        {
            newConnection = temp.ConnectSpring(partA, endpointA,
                newPartIds[pb], newEndpointIds[pb][eb], restLength, stiffness, damping);
        }
        if (newConnection == 0) return fail("蓝图文件连接无效，无法创建约束/弹簧");
        if (enabled == 0) (void)temp.SetConnectionEnabled(newConnection, false);
    }
    temp.SetRunning(false);
    impl_.swap(temp.impl_);
    return true;
}

bool PaintedPartAssembly::SaveBlueprintFile(
    const std::filesystem::path& path, std::string* errorMessage) const
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (path.empty()) return false;
    std::error_code ec;
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), ec);
    if (ec)
    {
        if (errorMessage != nullptr) *errorMessage = "无法创建蓝图目录：" + ec.message();
        return false;
    }
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "无法打开蓝图文件写入：" + path.string();
        return false;
    }
    const std::string text = SerializeBlueprint();
    file.write(text.data(), static_cast<std::streamsize>(text.size()));
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "写入蓝图文件失败：" + path.string();
        return false;
    }
    return true;
}

bool PaintedPartAssembly::LoadBlueprintFile(
    const std::filesystem::path& path, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "找不到或无法打开蓝图文件：" + path.string();
        return false;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return LoadBlueprint(buffer.str(), errorMessage);
}

int PaintedPartAssembly::AddPart(const std::string& name)
{
    if (!IsInitialized()) return 0;
    PaintedGunPart part;
    part.id = impl_->nextPartId++;
    part.name = name.empty() ? "零件 " + std::to_string(part.id) : name;
    part.mask.assign(static_cast<std::size_t>(kGridWidth * kGridHeight), 0);
    impl_->parts.push_back(std::move(part));
    if (!impl_->Rebuild())
    {
        impl_->parts.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return impl_->nextPartId - 1;
}

bool PaintedPartAssembly::RemovePart(const int partId)
{
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    impl_->parts.erase(impl_->parts.begin() + index);
    impl_->connections.erase(std::remove_if(impl_->connections.begin(), impl_->connections.end(),
        [partId](const PaintedConnection& c) { return c.partA == partId || c.partB == partId; }),
        impl_->connections.end());
    return impl_->Rebuild();
}

bool PaintedPartAssembly::SetPartFixed(const int partId, const bool fixed)
{
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    impl_->parts[static_cast<std::size_t>(index)].fixed = fixed;
    return impl_->Rebuild();
}

bool PaintedPartAssembly::SetPartMass(const int partId, const float mass)
{
    if (!IsInitialized() || !std::isfinite(mass) || mass <= 0.0f) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    impl_->parts[static_cast<std::size_t>(index)].mass = mass;
    return impl_->Rebuild();
}

bool PaintedPartAssembly::ClearPartPaint(const int partId)
{
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    std::fill(impl_->parts[static_cast<std::size_t>(index)].mask.begin(),
        impl_->parts[static_cast<std::size_t>(index)].mask.end(), 0);
    return impl_->Rebuild();
}

bool PaintedPartAssembly::MovePart(const int partId, const float deltaX, const float deltaY)
{
    if (!IsInitialized() || !std::isfinite(deltaX) || !std::isfinite(deltaY)) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    PaintedGunPart& part = impl_->parts[static_cast<std::size_t>(index)];
    if (std::abs(deltaX) > 1.0e-7f || std::abs(deltaY) > 1.0e-7f)
    {
        for (BlueprintShape& shape : part.shapes)
        {
            shape.startX += deltaX;
            shape.startY += deltaY;
            shape.endX += deltaX;
            shape.endY += deltaY;
        }
        for (PaintCollisionBox& box : part.boxes)
        {
            box.centerX += deltaX;
            box.centerY += deltaY;
        }
        for (PaintEndpoint& endpoint : part.endpoints)
        {
            endpoint.x += deltaX;
            endpoint.y += deltaY;
        }
        if (part.shapes.empty() && !part.mask.empty())
        {
            // Legacy raster fallback: shift on the grid by rounded cells.
            const int stepX = static_cast<int>(std::lround(deltaX / kCellSize));
            const int stepY = static_cast<int>(std::lround(deltaY / kCellSize));
            if (stepX != 0 || stepY != 0)
            {
                std::vector<std::uint8_t> shifted(
                    static_cast<std::size_t>(kGridWidth * kGridHeight), 0);
                for (int y = 0; y < kGridHeight; ++y)
                {
                    for (int x = 0; x < kGridWidth; ++x)
                    {
                        if (part.mask[static_cast<std::size_t>(y * kGridWidth + x)] == 0) continue;
                        const int nx = x + stepX;
                        const int ny = y + stepY;
                        if (nx >= 0 && nx < kGridWidth && ny >= 0 && ny < kGridHeight)
                        {
                            shifted[static_cast<std::size_t>(ny * kGridWidth + nx)] = 1;
                        }
                    }
                }
                part.mask.swap(shifted);
            }
        }
        // Rigid rods are incompressible: keep their authored length equal to
        // the new endpoint distance. Spring L0 stays fixed so moving a part
        // can preload/relax the spring in the design.
        for (PaintedConnection& connection : impl_->connections)
        {
            if (connection.kind == PaintedConnectionKind::Hinge
                && connection.partB == 0 && connection.partA == partId)
            {
                const PaintEndpoint* anchor =
                    impl_->FindEndpoint(connection.partA, connection.endpointA);
                if (anchor != nullptr)
                {
                    connection.groundAnchorX = anchor->x;
                    connection.groundAnchorY = anchor->y;
                }
            }
            if (connection.kind != PaintedConnectionKind::RigidLink
                || (connection.partA != partId && connection.partB != partId))
            {
                continue;
            }
            const PaintEndpoint* a = impl_->FindEndpoint(connection.partA, connection.endpointA);
            const PaintEndpoint* b = impl_->FindEndpoint(connection.partB, connection.endpointB);
            if (a == nullptr || b == nullptr) continue;
            const float length = std::hypot(b->x - a->x, b->y - a->y);
            if (length > kMinRodLength) connection.restLength = length;
        }
    }
    return impl_->Rebuild();
}

bool PaintedPartAssembly::HitTestPart(
    const int partId, const float worldX, const float worldY, const float margin) const
{
    if (!IsInitialized() || !std::isfinite(worldX) || !std::isfinite(worldY)
        || !std::isfinite(margin) || margin < 0.0f)
    {
        return false;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    const PaintedGunPart& part = impl_->parts[static_cast<std::size_t>(index)];
    float px = 0.0f, py = 0.0f, angle = 0.0f;
    (void)GetPartPose(partId, px, py, angle);
    // Inverse-transform the world probe into authored blueprint coordinates.
    const float dx = worldX - px;
    const float dy = worldY - py;
    const float cosine = std::cos(-angle);
    const float sine = std::sin(-angle);
    const float localX = part.originX + cosine * dx - sine * dy;
    const float localY = part.originY + sine * dx + cosine * dy;
    for (const PaintCollisionBox& box : part.boxes)
    {
        if (std::abs(localX - box.centerX) <= box.halfWidth + margin
            && std::abs(localY - box.centerY) <= box.halfHeight + margin)
        {
            return true;
        }
    }
    auto distanceToSegment = [localX, localY](const float ax, const float ay,
                                            const float bx, const float by) {
        const float dx2 = bx - ax, dy2 = by - ay;
        const float len2 = dx2 * dx2 + dy2 * dy2;
        const float t = len2 > 1.0e-10f
            ? std::clamp(((localX - ax) * dx2 + (localY - ay) * dy2) / len2, 0.0f, 1.0f)
            : 0.0f;
        return std::hypot(localX - (ax + t * dx2), localY - (ay + t * dy2));
    };
    for (const BlueprintShape& shape : part.shapes)
    {
        if (shape.type == BlueprintShapeType::Line)
        {
            if (distanceToSegment(shape.startX, shape.startY, shape.endX, shape.endY) <= margin) return true;
        }
        else if (shape.type == BlueprintShapeType::Rectangle)
        {
            if (localX >= shape.startX - margin && localX <= shape.endX + margin
                && localY >= shape.startY - margin && localY <= shape.endY + margin)
            {
                return true;
            }
        }
        else
        {
            const float radius = std::hypot(shape.endX - shape.startX, shape.endY - shape.startY);
            if (shape.type == BlueprintShapeType::Circle)
            {
                if (std::hypot(localX - shape.startX, localY - shape.startY) <= radius + margin) return true;
            }
            else
            {
                const float startAngle = std::atan2(shape.endY - shape.startY, shape.endX - shape.startX);
                const int segments = std::clamp(
                    static_cast<int>(std::ceil(std::abs(shape.sweepAngle) / 0.10f)), 8, 72);
                float prevX = shape.startX + radius * std::cos(startAngle);
                float prevY = shape.startY + radius * std::sin(startAngle);
                for (int i = 1; i <= segments; ++i)
                {
                    const float angleAt = startAngle + shape.sweepAngle
                        * static_cast<float>(i) / static_cast<float>(segments);
                    const float curX = shape.startX + radius * std::cos(angleAt);
                    const float curY = shape.startY + radius * std::sin(angleAt);
                    if (distanceToSegment(prevX, prevY, curX, curY) <= margin) return true;
                    prevX = curX;
                    prevY = curY;
                }
            }
        }
    }
    return false;
}

bool PaintedPartAssembly::PaintCircle(
    const int partId, const float worldX, const float worldY, const float radius, const bool erase)
{
    if (!IsInitialized() || !std::isfinite(worldX) || !std::isfinite(worldY)
        || !std::isfinite(radius) || radius <= 0.0f)
    {
        return false;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    PaintedGunPart& part = impl_->parts[static_cast<std::size_t>(index)];
    bool changed = false;
    const int minX = std::max(0, static_cast<int>(std::floor((worldX - radius - kWorldMinX) / kCellSize)));
    const int maxX = std::min(kGridWidth - 1, static_cast<int>(std::floor((worldX + radius - kWorldMinX) / kCellSize)));
    const int minY = std::max(0, static_cast<int>(std::floor((worldY - radius - kWorldMinY) / kCellSize)));
    const int maxY = std::min(kGridHeight - 1, static_cast<int>(std::floor((worldY + radius - kWorldMinY) / kCellSize)));
    for (int y = minY; y <= maxY; ++y)
    {
        for (int x = minX; x <= maxX; ++x)
        {
            const float cx = kWorldMinX + (static_cast<float>(x) + 0.5f) * kCellSize;
            const float cy = kWorldMinY + (static_cast<float>(y) + 0.5f) * kCellSize;
            if (std::hypot(cx - worldX, cy - worldY) > radius) continue;
            const std::size_t cell = static_cast<std::size_t>(y * kGridWidth + x);
            const std::uint8_t value = erase ? 0 : 1;
            if (part.mask[cell] != value)
            {
                part.mask[cell] = value;
                changed = true;
            }
        }
    }
    if (changed && !impl_->Rebuild()) return false;
    return changed;
}

bool PaintedPartAssembly::PaintRectangle(
    const int partId, float minX, float minY, float maxX, float maxY, const bool erase)
{
    if (!IsInitialized()) return false;
    if (minX > maxX) std::swap(minX, maxX);
    if (minY > maxY) std::swap(minY, maxY);
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    PaintedGunPart& part = impl_->parts[static_cast<std::size_t>(index)];
    bool changed = false;
    for (int y = 0; y < kGridHeight; ++y)
    {
        const float cy = kWorldMinY + (static_cast<float>(y) + 0.5f) * kCellSize;
        if (cy < minY || cy > maxY) continue;
        for (int x = 0; x < kGridWidth; ++x)
        {
            const float cx = kWorldMinX + (static_cast<float>(x) + 0.5f) * kCellSize;
            if (cx < minX || cx > maxX) continue;
            const std::size_t cell = static_cast<std::size_t>(y * kGridWidth + x);
            const std::uint8_t value = erase ? 0 : 1;
            if (part.mask[cell] != value)
            {
                part.mask[cell] = value;
                changed = true;
            }
        }
    }
    if (changed && !impl_->Rebuild()) return false;
    return changed;
}

int PaintedPartAssembly::AddBlueprintLine(
    const int partId, const float x1, const float y1, const float x2, const float y2)
{
    if (!IsInitialized() || !std::isfinite(x1) || !std::isfinite(y1)
        || !std::isfinite(x2) || !std::isfinite(y2))
    {
        return 0;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0 || std::hypot(x2 - x1, y2 - y1) < 0.005f) return 0;
    BlueprintShape shape;
    shape.id = impl_->nextShapeId++;
    shape.type = BlueprintShapeType::Line;
    shape.startX = x1;
    shape.startY = y1;
    shape.endX = x2;
    shape.endY = y2;
    impl_->parts[static_cast<std::size_t>(index)].shapes.push_back(shape);
    if (!impl_->Rebuild())
    {
        impl_->parts[static_cast<std::size_t>(index)].shapes.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return shape.id;
}

int PaintedPartAssembly::AddBlueprintRectangle(
    const int partId, float x1, float y1, float x2, float y2)
{
    if (!IsInitialized() || !std::isfinite(x1) || !std::isfinite(y1)
        || !std::isfinite(x2) || !std::isfinite(y2))
    {
        return 0;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0 || std::abs(x2 - x1) < 0.005f || std::abs(y2 - y1) < 0.005f) return 0;
    BlueprintShape shape;
    shape.id = impl_->nextShapeId++;
    shape.type = BlueprintShapeType::Rectangle;
    shape.startX = std::min(x1, x2);
    shape.startY = std::min(y1, y2);
    shape.endX = std::max(x1, x2);
    shape.endY = std::max(y1, y2);
    impl_->parts[static_cast<std::size_t>(index)].shapes.push_back(shape);
    if (!impl_->Rebuild())
    {
        impl_->parts[static_cast<std::size_t>(index)].shapes.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return shape.id;
}

int PaintedPartAssembly::AddBlueprintCircle(
    const int partId, const float centerX, const float centerY, const float radius)
{
    if (!IsInitialized() || !std::isfinite(centerX) || !std::isfinite(centerY)
        || !std::isfinite(radius) || radius < 0.005f)
    {
        return 0;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return 0;
    BlueprintShape shape;
    shape.id = impl_->nextShapeId++;
    shape.type = BlueprintShapeType::Circle;
    shape.startX = centerX;
    shape.startY = centerY;
    shape.endX = centerX + radius;
    shape.endY = centerY;
    shape.sweepAngle = 6.2831853f;
    impl_->parts[static_cast<std::size_t>(index)].shapes.push_back(shape);
    if (!impl_->Rebuild())
    {
        impl_->parts[static_cast<std::size_t>(index)].shapes.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return shape.id;
}

int PaintedPartAssembly::AddBlueprintArc(
    const int partId, const float centerX, const float centerY, const float radius,
    const float startAngle, const float sweepAngle)
{
    if (!IsInitialized() || !std::isfinite(centerX) || !std::isfinite(centerY)
        || !std::isfinite(radius) || radius < 0.005f || !std::isfinite(startAngle)
        || !std::isfinite(sweepAngle) || std::abs(sweepAngle) < 0.005f
        || std::abs(sweepAngle) > 6.2831853f + 0.001f)
    {
        return 0;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return 0;
    BlueprintShape shape;
    shape.id = impl_->nextShapeId++;
    shape.type = BlueprintShapeType::Arc;
    shape.startX = centerX;
    shape.startY = centerY;
    shape.endX = centerX + radius * std::cos(startAngle);
    shape.endY = centerY + radius * std::sin(startAngle);
    shape.sweepAngle = sweepAngle;
    impl_->parts[static_cast<std::size_t>(index)].shapes.push_back(shape);
    if (!impl_->Rebuild())
    {
        impl_->parts[static_cast<std::size_t>(index)].shapes.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return shape.id;
}

bool PaintedPartAssembly::UpdateBlueprintShape(
    const int partId, const int shapeId,
    const float startX, const float startY, const float endX, const float endY, const float sweepAngle)
{
    if (!IsInitialized() || !std::isfinite(startX) || !std::isfinite(startY)
        || !std::isfinite(endX) || !std::isfinite(endY) || !std::isfinite(sweepAngle))
    {
        return false;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    for (BlueprintShape& shape : impl_->parts[static_cast<std::size_t>(index)].shapes)
    {
        if (shape.id != shapeId) continue;
        const float dx = endX - startX;
        const float dy = endY - startY;
        if (shape.type == BlueprintShapeType::Line && std::hypot(dx, dy) < 0.005f) return false;
        if (shape.type == BlueprintShapeType::Rectangle
            && (std::abs(dx) < 0.005f || std::abs(dy) < 0.005f))
        {
            return false;
        }
        if ((shape.type == BlueprintShapeType::Circle || shape.type == BlueprintShapeType::Arc)
            && std::hypot(dx, dy) < 0.005f)
        {
            return false;
        }
        if (shape.type == BlueprintShapeType::Arc
            && (std::abs(sweepAngle) < 0.005f || std::abs(sweepAngle) > 6.2831853f + 0.001f))
        {
            return false;
        }
        shape.startX = startX;
        shape.startY = startY;
        shape.endX = endX;
        shape.endY = endY;
        if (shape.type == BlueprintShapeType::Arc)
        {
            shape.sweepAngle = sweepAngle;
        }
        else if (shape.type == BlueprintShapeType::Circle)
        {
            shape.sweepAngle = 6.2831853f;
        }
        return impl_->Rebuild();
    }
    return false;
}

bool PaintedPartAssembly::RemoveBlueprintShape(const int partId, const int shapeId)
{
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    auto& shapes = impl_->parts[static_cast<std::size_t>(index)].shapes;
    const auto it = std::find_if(shapes.begin(), shapes.end(),
        [shapeId](const BlueprintShape& shape) { return shape.id == shapeId; });
    if (it == shapes.end()) return false;
    shapes.erase(it);
    return impl_->Rebuild();
}

bool PaintedPartAssembly::ClearBlueprintShapes(const int partId)
{
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    impl_->parts[static_cast<std::size_t>(index)].shapes.clear();
    return impl_->Rebuild();
}

int PaintedPartAssembly::AddCollisionBox(
    const int partId, const float centerX, const float centerY,
    const float halfWidth, const float halfHeight)
{
    if (!IsInitialized() || !std::isfinite(centerX) || !std::isfinite(centerY)
        || !std::isfinite(halfWidth) || !std::isfinite(halfHeight)
        || halfWidth < 0.005f || halfHeight < 0.005f)
    {
        return 0;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return 0;
    PaintCollisionBox box;
    box.id = impl_->nextBoxId++;
    box.centerX = centerX;
    box.centerY = centerY;
    box.halfWidth = halfWidth;
    box.halfHeight = halfHeight;
    impl_->parts[static_cast<std::size_t>(index)].boxes.push_back(box);
    if (!impl_->Rebuild())
    {
        impl_->parts[static_cast<std::size_t>(index)].boxes.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return box.id;
}

bool PaintedPartAssembly::UpdateCollisionBox(
    const int partId, const int boxId, const float centerX, const float centerY,
    const float halfWidth, const float halfHeight)
{
    if (!IsInitialized() || !std::isfinite(centerX) || !std::isfinite(centerY)
        || !std::isfinite(halfWidth) || !std::isfinite(halfHeight)
        || halfWidth < 0.005f || halfHeight < 0.005f)
    {
        return false;
    }
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    for (PaintCollisionBox& box : impl_->parts[static_cast<std::size_t>(index)].boxes)
    {
        if (box.id != boxId) continue;
        box.centerX = centerX;
        box.centerY = centerY;
        box.halfWidth = halfWidth;
        box.halfHeight = halfHeight;
        return impl_->Rebuild();
    }
    return false;
}

bool PaintedPartAssembly::RemoveCollisionBox(const int partId, const int boxId)
{
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    auto& boxes = impl_->parts[static_cast<std::size_t>(index)].boxes;
    const auto it = std::find_if(boxes.begin(), boxes.end(),
        [boxId](const PaintCollisionBox& box) { return box.id == boxId; });
    if (it == boxes.end()) return false;
    boxes.erase(it);
    return impl_->Rebuild();
}

int PaintedPartAssembly::AddEndpoint(const int partId, const float worldX, const float worldY)
{
    if (!IsInitialized() || !std::isfinite(worldX) || !std::isfinite(worldY)) return 0;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return 0;
    PaintEndpoint endpoint;
    endpoint.id = impl_->nextEndpointId++;
    endpoint.x = worldX;
    endpoint.y = worldY;
    impl_->parts[static_cast<std::size_t>(index)].endpoints.push_back(endpoint);
    return endpoint.id;
}

bool PaintedPartAssembly::MoveEndpoint(
    const int partId, const int endpointId, const float worldX, const float worldY)
{
    if (!IsInitialized() || !std::isfinite(worldX) || !std::isfinite(worldY)) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    for (PaintEndpoint& endpoint : impl_->parts[static_cast<std::size_t>(index)].endpoints)
    {
        if (endpoint.id != endpointId) continue;
        endpoint.x = worldX;
        endpoint.y = worldY;
        return impl_->Rebuild();
    }
    return false;
}

bool PaintedPartAssembly::RemoveEndpoint(const int partId, const int endpointId)
{
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    auto& endpoints = impl_->parts[static_cast<std::size_t>(index)].endpoints;
    const auto it = std::find_if(endpoints.begin(), endpoints.end(),
        [endpointId](const PaintEndpoint& endpoint) { return endpoint.id == endpointId; });
    if (it == endpoints.end()) return false;
    endpoints.erase(it);
    impl_->connections.erase(std::remove_if(impl_->connections.begin(), impl_->connections.end(),
        [partId, endpointId](const PaintedConnection& connection) {
            return (connection.partA == partId && connection.endpointA == endpointId)
                || (connection.partB == partId && connection.endpointB == endpointId);
        }), impl_->connections.end());
    return impl_->Rebuild();
}

int PaintedPartAssembly::ConnectRigidLink(
    const int partA, const int endpointA, const int partB, const int endpointB)
{
    if (!IsInitialized() || partA == partB) return 0;
    const PaintEndpoint* a = impl_->FindEndpoint(partA, endpointA);
    const PaintEndpoint* b = impl_->FindEndpoint(partB, endpointB);
    if (a == nullptr || b == nullptr) return 0;
    float restLength = std::hypot(a->x - b->x, a->y - b->y);
    if (restLength <= kMinRodLength || !std::isfinite(restLength)) return 0;
    PaintedConnection connection;
    connection.id = impl_->nextConnectionId++;
    connection.kind = PaintedConnectionKind::RigidLink;
    connection.partA = partA;
    connection.endpointA = endpointA;
    connection.partB = partB;
    connection.endpointB = endpointB;
    connection.restLength = restLength;
    impl_->connections.push_back(connection);
    if (!impl_->Rebuild())
    {
        impl_->connections.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return connection.id;
}

int PaintedPartAssembly::ConnectHinge(
    const int partA, const int endpointA, const int partB, const int endpointB)
{
    if (!IsInitialized()) return 0;
    const PaintEndpoint* a = impl_->FindEndpoint(partA, endpointA);
    if (a == nullptr) return 0;
    if (partB != 0)
    {
        if (partA == partB) return 0;
        if (impl_->FindEndpoint(partB, endpointB) == nullptr) return 0;
    }
    PaintedConnection connection;
    connection.id = impl_->nextConnectionId++;
    connection.kind = PaintedConnectionKind::Hinge;
    connection.partA = partA;
    connection.endpointA = endpointA;
    connection.partB = partB;
    connection.endpointB = partB == 0 ? 0 : endpointB;
    connection.groundAnchorX = a->x;
    connection.groundAnchorY = a->y;
    impl_->connections.push_back(connection);
    if (!impl_->Rebuild())
    {
        impl_->connections.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return connection.id;
}

int PaintedPartAssembly::ConnectSpring(
    const int partA, const int endpointA, const int partB, const int endpointB,
    float restLength, const float stiffness, const float damping)
{
    if (!IsInitialized() || partA == partB || partB == 0
        || !std::isfinite(stiffness) || stiffness < 0.0f
        || !std::isfinite(damping) || damping < 0.0f)
    {
        return 0;
    }
    const PaintEndpoint* a = impl_->FindEndpoint(partA, endpointA);
    const PaintEndpoint* b = impl_->FindEndpoint(partB, endpointB);
    if (a == nullptr || b == nullptr) return 0;
    if (!(restLength > 0.0f))
    {
        restLength = std::hypot(a->x - b->x, a->y - b->y);
    }
    if (!std::isfinite(restLength) || restLength < 0.0001f) return 0;
    PaintedConnection connection;
    connection.id = impl_->nextConnectionId++;
    connection.kind = PaintedConnectionKind::Spring;
    connection.partA = partA;
    connection.endpointA = endpointA;
    connection.partB = partB;
    connection.endpointB = endpointB;
    connection.restLength = restLength;
    connection.stiffness = stiffness;
    connection.damping = damping;
    impl_->connections.push_back(connection);
    if (!impl_->Rebuild())
    {
        impl_->connections.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return connection.id;
}

bool PaintedPartAssembly::UpdateSpring(
    const int connectionId, const float restLength, const float stiffness, const float damping)
{
    if (!IsInitialized() || !std::isfinite(restLength) || restLength < 0.0001f
        || !std::isfinite(stiffness) || stiffness < 0.0f
        || !std::isfinite(damping) || damping < 0.0f)
    {
        return false;
    }
    for (PaintedConnection& connection : impl_->connections)
    {
        if (connection.id != connectionId || connection.kind != PaintedConnectionKind::Spring)
        {
            continue;
        }
        connection.restLength = restLength;
        connection.stiffness = stiffness;
        connection.damping = damping;
        return true;
    }
    return false;
}

bool PaintedPartAssembly::RemoveConnection(const int connectionId)
{
    if (!IsInitialized()) return false;
    const auto it = std::find_if(impl_->connections.begin(), impl_->connections.end(),
        [connectionId](const PaintedConnection& c) { return c.id == connectionId; });
    if (it == impl_->connections.end()) return false;
    impl_->connections.erase(it);
    return impl_->Rebuild();
}

bool PaintedPartAssembly::SetConnectionEnabled(const int connectionId, const bool enabled)
{
    if (!IsInitialized()) return false;
    for (PaintedConnection& connection : impl_->connections)
    {
        if (connection.id != connectionId) continue;
        connection.enabled = enabled;
        return impl_->Rebuild();
    }
    return false;
}

const std::vector<PaintedGunPart>& PaintedPartAssembly::GetParts() const
{
    static const std::vector<PaintedGunPart> empty;
    return impl_ != nullptr ? impl_->parts : empty;
}

const std::vector<PaintedConnection>& PaintedPartAssembly::GetConnections() const
{
    static const std::vector<PaintedConnection> empty;
    return impl_ != nullptr ? impl_->connections : empty;
}

bool PaintedPartAssembly::HasPhysicsBody(const int partId) const
{
    return IsInitialized() && impl_->HandleForPart(partId) != 0;
}

bool PaintedPartAssembly::GetPartPose(
    const int partId, float& outX, float& outY, float& outAngle) const
{
    outX = outY = outAngle = 0.0f;
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    const unsigned int handle = impl_->HandleForPart(partId);
    if (handle != 0)
    {
        float z = 0.0f;
        if (impl_->world.GetBodyPosition(handle, outX, outY, z))
        {
            outAngle = impl_->world.GetBodyAngleZ(handle);
            return true;
        }
    }
    outX = impl_->parts[static_cast<std::size_t>(index)].originX;
    outY = impl_->parts[static_cast<std::size_t>(index)].originY;
    outAngle = 0.0f;
    return true;
}

bool PaintedPartAssembly::GetEndpointWorld(
    const int partId, const int endpointId, float& outX, float& outY) const
{
    outX = outY = 0.0f;
    if (!IsInitialized()) return false;
    const int index = impl_->FindPartIndex(partId);
    if (index < 0) return false;
    const PaintedGunPart& part = impl_->parts[static_cast<std::size_t>(index)];
    const PaintEndpoint* endpoint = impl_->FindEndpoint(partId, endpointId);
    if (endpoint == nullptr) return false;
    float px = 0.0f, py = 0.0f, angle = 0.0f;
    (void)GetPartPose(partId, px, py, angle);
    const float dx = endpoint->x - part.originX;
    const float dy = endpoint->y - part.originY;
    const float cosine = std::cos(angle);
    const float sine = std::sin(angle);
    outX = px + cosine * dx - sine * dy;
    outY = py + sine * dx + cosine * dy;
    return true;
}

void PaintedPartAssembly::SetRunning(const bool running)
{
    if (!IsInitialized()) return;
    impl_->running = running;
    impl_->world.SetPaused(!running);
}

bool PaintedPartAssembly::IsRunning() const
{
    return IsInitialized() && impl_->running;
}

void PaintedPartAssembly::SetGravityScale(const float scale)
{
    if (IsInitialized() && std::isfinite(scale))
    {
        impl_->gravityScale = std::clamp(scale, 0.0f, 4.0f);
    }
}

float PaintedPartAssembly::GetGravityScale() const
{
    return IsInitialized() ? impl_->gravityScale : 0.0f;
}

bool PaintedPartAssembly::SetExternalForceAtPoint(
    const int partId, const float worldX, const float worldY, const float forceX, const float forceY)
{
    if (!IsInitialized() || !std::isfinite(worldX) || !std::isfinite(worldY)
        || !std::isfinite(forceX) || !std::isfinite(forceY))
    {
        return false;
    }
    const unsigned int handle = impl_->HandleForPart(partId);
    const int index = impl_->FindPartIndex(partId);
    if (handle == 0 || index < 0 || impl_->parts[static_cast<std::size_t>(index)].fixed)
    {
        return false;
    }
    impl_->externalForces.push_back({partId, worldX, worldY, forceX, forceY});
    return true;
}

void PaintedPartAssembly::ClearExternalForces()
{
    if (IsInitialized()) impl_->externalForces.clear();
}

void PaintedPartAssembly::Advance(const double frameDeltaSeconds)
{
    if (!IsInitialized() || !impl_->running || !(frameDeltaSeconds > 0.0)
        || !std::isfinite(frameDeltaSeconds))
    {
        return;
    }
    impl_->accumulatorSeconds += std::min(frameDeltaSeconds, 0.25);
    int steps = 0;
    while (impl_->accumulatorSeconds + 1.0e-12 >= kFixedStepSeconds && steps < 240)
    {
        for (const PaintedGunPart& part : impl_->parts)
        {
            const unsigned int handle = impl_->HandleForPart(part.id);
            if (handle == 0 || part.fixed) continue;
            if (impl_->gravityScale > 0.0f)
            {
                impl_->world.AddBodyForce(handle, 0.0f, kGravity * part.mass * impl_->gravityScale);
            }
        }
        for (const Impl::AppliedForce& force : impl_->externalForces)
        {
            const unsigned int handle = impl_->HandleForPart(force.partId);
            if (handle != 0)
            {
                impl_->world.AddBodyForceAtPoint(handle,
                    force.forceX, force.forceY, force.worldX, force.worldY);
            }
        }
        // Axial spring/damper elements: force is applied at the two endpoint
        // world positions, so off-centre springs also produce real torque.
        auto endpointVelocity = [this](const int partId, const int endpointId,
                                    float& outVx, float& outVy) {
            outVx = outVy = 0.0f;
            const unsigned int handle = impl_->HandleForPart(partId);
            if (handle == 0) return;
            const int partIndex = impl_->FindPartIndex(partId);
            if (partIndex < 0 || impl_->parts[static_cast<std::size_t>(partIndex)].fixed) return;
            float ex = 0.0f, ey = 0.0f;
            if (!GetEndpointWorld(partId, endpointId, ex, ey)) return;
            float px = 0.0f, py = 0.0f, pz = 0.0f;
            float vx = 0.0f, vy = 0.0f, vz = 0.0f;
            if (!impl_->world.GetBodyPosition(handle, px, py, pz)
                || !impl_->world.GetBodyLinearVelocity(handle, vx, vy, vz))
            {
                return;
            }
            const float omega = impl_->world.GetBodyAngularVelocityZ(handle);
            const float rx = ex - px;
            const float ry = ey - py;
            outVx = vx - omega * ry;
            outVy = vy + omega * rx;
        };
        for (const PaintedConnection& spring : impl_->connections)
        {
            if (!spring.enabled || spring.kind != PaintedConnectionKind::Spring) continue;
            float ax = 0, ay = 0, bx = 0, by = 0;
            if (!GetEndpointWorld(spring.partA, spring.endpointA, ax, ay)
                || !GetEndpointWorld(spring.partB, spring.endpointB, bx, by))
            {
                continue;
            }
            const float dx = bx - ax;
            const float dy = by - ay;
            const float length = std::hypot(dx, dy);
            if (length < 1.0e-5f || !std::isfinite(length)) continue;
            const float ux = dx / length;
            const float uy = dy / length;
            float avx = 0, avy = 0, bvx = 0, bvy = 0;
            endpointVelocity(spring.partA, spring.endpointA, avx, avy);
            endpointVelocity(spring.partB, spring.endpointB, bvx, bvy);
            const float radialVelocity = (bvx - avx) * ux + (bvy - avy) * uy;
            const float magnitude =
                spring.stiffness * (length - spring.restLength) + spring.damping * radialVelocity;
            const unsigned int handleA = impl_->HandleForPart(spring.partA);
            const unsigned int handleB = impl_->HandleForPart(spring.partB);
            if (handleA != 0)
            {
                impl_->world.AddBodyForceAtPoint(handleA, magnitude * ux, magnitude * uy, ax, ay);
            }
            if (handleB != 0)
            {
                impl_->world.AddBodyForceAtPoint(handleB, -magnitude * ux, -magnitude * uy, bx, by);
            }
        }
        impl_->world.Step(static_cast<float>(kFixedStepSeconds));
        impl_->accumulatorSeconds -= kFixedStepSeconds;
        impl_->timeSeconds += static_cast<float>(kFixedStepSeconds);
        ++steps;
    }
    if (steps >= 240) impl_->accumulatorSeconds = 0.0;
    impl_->externalForces.clear();
}

void PaintedPartAssembly::Reset()
{
    if (!IsInitialized()) return;
    impl_->running = false;
    impl_->externalForces.clear();
    (void)impl_->Rebuild();
}

float PaintedPartAssembly::GetTimeSeconds() const
{
    return IsInitialized() ? impl_->timeSeconds : 0.0f;
}

float PaintedPartAssembly::GetMaxConstraintError() const
{
    if (!IsInitialized()) return 0.0f;
    float maxError = 0.0f;
    for (const PaintedConnection& connection : impl_->connections)
    {
        if (!connection.enabled) continue;
        if (connection.kind == PaintedConnectionKind::Spring) continue;
        if (connection.kind == PaintedConnectionKind::RigidLink)
        {
            if (!HasPhysicsBody(connection.partA) || !HasPhysicsBody(connection.partB))
            {
                continue;
            }
            float ax = 0, ay = 0, bx = 0, by = 0;
            if (GetEndpointWorld(connection.partA, connection.endpointA, ax, ay)
                && GetEndpointWorld(connection.partB, connection.endpointB, bx, by))
            {
                maxError = std::max(maxError,
                    std::abs(std::hypot(ax - bx, ay - by) - connection.restLength));
            }
        }
        else if (connection.partB == 0)
        {
            if (!HasPhysicsBody(connection.partA)) continue;
            float ax = 0, ay = 0;
            if (GetEndpointWorld(connection.partA, connection.endpointA, ax, ay))
            {
                maxError = std::max(maxError,
                    std::hypot(ax - connection.groundAnchorX, ay - connection.groundAnchorY));
            }
        }
        else
        {
            if (!HasPhysicsBody(connection.partA) || !HasPhysicsBody(connection.partB)) continue;
            float ax = 0, ay = 0, bx = 0, by = 0;
            if (GetEndpointWorld(connection.partA, connection.endpointA, ax, ay)
                && GetEndpointWorld(connection.partB, connection.endpointB, bx, by))
            {
                maxError = std::max(maxError, std::hypot(ax - bx, ay - by));
            }
        }
    }
    return maxError;
}

} // namespace gunforge
