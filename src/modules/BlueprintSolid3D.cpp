#include "modules/BlueprintSolid3D.hpp"
#include "physics/PhysicsWorld.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

namespace gunforge
{
namespace
{
struct P2 { float x, y; };
float Cross(const P2 a, const P2 b, const P2 c)
{
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
float PolygonArea(const std::vector<P2>& p)
{
    float twice = 0.0f;
    for (std::size_t i = 0; i < p.size(); ++i)
    {
        const P2& a = p[i];
        const P2& b = p[(i + 1) % p.size()];
        twice += a.x * b.y - b.x * a.y;
    }
    return twice * 0.5f;
}
bool PointInTriangle(const P2 p, const P2 a, const P2 b, const P2 c)
{
    const float d1 = Cross(a, b, p), d2 = Cross(b, c, p), d3 = Cross(c, a, p);
    return d1 >= -1.0e-6f && d2 >= -1.0e-6f && d3 >= -1.0e-6f;
}
float SignedVolume(const BlueprintPoint3D& a, const BlueprintPoint3D& b,
                   const BlueprintPoint3D& c, const BlueprintPoint3D& d)
{
    const float ax = b.x - a.x, ay = b.y - a.y, az = b.z - a.z;
    const float bx = c.x - a.x, by = c.y - a.y, bz = c.z - a.z;
    const float cx = d.x - a.x, cy = d.y - a.y, cz = d.z - a.z;
    return (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6.0f;
}
} // namespace

std::optional<BlueprintMesh3D> BuildExtrudedBlueprintMesh(
    const BlueprintSolid3D& solid, std::string* errorMessage)
{
    const auto fail = [&](const char* message) -> std::optional<BlueprintMesh3D> {
        if (errorMessage != nullptr) *errorMessage = message;
        return std::nullopt;
    };
    if (errorMessage != nullptr) errorMessage->clear();
    if (solid.topXY.size() < 3) return fail("上视图 XY 轮廓至少需要 3 个点");
    if (solid.frontXZ.size() < 2) return fail("前视图 XZ 轮廓至少需要 2 个点来表示 Z 高度范围");
    std::vector<P2> polygon;
    polygon.reserve(solid.topXY.size());
    for (const auto& p : solid.topXY)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return fail("上视图包含非有限坐标");
        polygon.push_back({p.x, p.y});
    }
    float zMin = std::numeric_limits<float>::max(), zMax = -std::numeric_limits<float>::max();
    for (const auto& p : solid.frontXZ)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.z)) return fail("前视图包含非有限坐标");
        zMin = std::min(zMin, p.z);
        zMax = std::max(zMax, p.z);
    }
    if (zMax - zMin < 1.0e-4f) return fail("前视图的 Z 高度范围必须大于 0.0001 m");
    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const P2& a = polygon[i];
        const P2& b = polygon[(i + 1) % polygon.size()];
        if (std::hypot(b.x - a.x, b.y - a.y) < 1.0e-5f) return fail("上视图轮廓包含重合相邻点");
    }
    if (PolygonArea(polygon) < 0.0f) std::reverse(polygon.begin(), polygon.end());
    const float area = PolygonArea(polygon);
    if (area < 1.0e-6f) return fail("上视图轮廓面积太小");

    // Ear clipping for a simple CCW polygon (handles concave outlines).
    std::vector<int> remaining(polygon.size());
    for (std::size_t i = 0; i < remaining.size(); ++i) remaining[i] = static_cast<int>(i);
    std::vector<std::array<int, 3>> cap;
    int guard = 0;
    while (remaining.size() > 3 && guard++ < 10000)
    {
        bool clipped = false;
        for (std::size_t i = 0; i < remaining.size(); ++i)
        {
            const int ia = remaining[(i + remaining.size() - 1) % remaining.size()];
            const int ib = remaining[i];
            const int ic = remaining[(i + 1) % remaining.size()];
            const P2 a = polygon[static_cast<std::size_t>(ia)];
            const P2 b = polygon[static_cast<std::size_t>(ib)];
            const P2 c = polygon[static_cast<std::size_t>(ic)];
            if (Cross(a, b, c) <= 1.0e-7f) continue;
            bool hasInside = false;
            for (const int other : remaining)
            {
                if (other == ia || other == ib || other == ic) continue;
                if (PointInTriangle(polygon[static_cast<std::size_t>(other)], a, b, c))
                {
                    hasInside = true;
                    break;
                }
            }
            if (hasInside) continue;
            cap.push_back({ia, ib, ic});
            remaining.erase(remaining.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) return fail("无法三角化上视图轮廓（需为无自交的简单多边形）");
    }
    if (remaining.size() != 3) return fail("上视图轮廓三角化未完成");
    cap.push_back({remaining[0], remaining[1], remaining[2]});

    BlueprintMesh3D mesh;
    const int n = static_cast<int>(polygon.size());
    mesh.vertices.reserve(static_cast<std::size_t>(n * 2));
    for (const P2 p : polygon) mesh.vertices.push_back({p.x, p.y, zMin});
    for (const P2 p : polygon) mesh.vertices.push_back({p.x, p.y, zMax});
    for (const auto& t : cap)
    {
        mesh.triangles.push_back({t[0], t[2], t[1]});
        mesh.triangles.push_back({t[0] + n, t[1] + n, t[2] + n});
    }
    for (int i = 0; i < n; ++i)
    {
        const int j = (i + 1) % n;
        mesh.triangles.push_back({i, j, j + n});
        mesh.triangles.push_back({i, j + n, i + n});
    }
    const BlueprintPoint3D origin{0, 0, 0};
    float signedVolume = 0.0f;
    double cx = 0, cy = 0, cz = 0;
    for (const auto& tri : mesh.triangles)
    {
        const auto& a = mesh.vertices[static_cast<std::size_t>(tri[0])];
        const auto& b = mesh.vertices[static_cast<std::size_t>(tri[1])];
        const auto& c = mesh.vertices[static_cast<std::size_t>(tri[2])];
        const float v = SignedVolume(origin, a, b, c);
        signedVolume += v;
        cx += static_cast<double>(v) * (a.x + b.x + c.x) / 4.0;
        cy += static_cast<double>(v) * (a.y + b.y + c.y) / 4.0;
        cz += static_cast<double>(v) * (a.z + b.z + c.z) / 4.0;
    }
    if (std::abs(signedVolume) < 1.0e-7f) return fail("生成的三维实体体积为 0");
    mesh.volume = std::abs(signedVolume);
    mesh.centroid = {static_cast<float>(cx / signedVolume),
        static_cast<float>(cy / signedVolume), static_cast<float>(cz / signedVolume)};
    return mesh;
}

std::optional<BlueprintMassProperties3D> ComputeBlueprintMassProperties(
    const BlueprintMesh3D& mesh, const float mass, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (!(mass > 0.0f) || !std::isfinite(mass) || mesh.vertices.empty())
    {
        if (errorMessage != nullptr) *errorMessage = "三维质量必须为正且网格不能为空";
        return std::nullopt;
    }
    BlueprintPoint3D lo{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    BlueprintPoint3D hi{-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()};
    for (const auto& v : mesh.vertices)
    {
        lo.x = std::min(lo.x, v.x); lo.y = std::min(lo.y, v.y); lo.z = std::min(lo.z, v.z);
        hi.x = std::max(hi.x, v.x); hi.y = std::max(hi.y, v.y); hi.z = std::max(hi.z, v.z);
    }
    const float dx = hi.x - lo.x, dy = hi.y - lo.y, dz = hi.z - lo.z;
    BlueprintMassProperties3D props;
    props.mass = mass;
    props.centroid = mesh.centroid;
    // Stage-1 bounding-box inertia; exact extruded-polygon inertia follows in
    // the physics upgrade. Units kg*m^2.
    props.diagonalInertia = {mass * (dy * dy + dz * dz) / 12.0f,
        mass * (dx * dx + dz * dz) / 12.0f, mass * (dx * dx + dy * dy) / 12.0f};
    return props;
}

bool ValidateBlueprintCollisionBox3D(
    const BlueprintCollisionBox3D& box, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    const float values[] = {box.center.x, box.center.y, box.center.z,
        box.halfExtents.x, box.halfExtents.y, box.halfExtents.z,
        box.eulerRadians.x, box.eulerRadians.y, box.eulerRadians.z};
    for (const float value : values)
    {
        if (!std::isfinite(value))
        {
            if (errorMessage != nullptr) *errorMessage = "三维碰撞箱包含非有限数值";
            return false;
        }
    }
    if (box.halfExtents.x <= 0.0f || box.halfExtents.y <= 0.0f || box.halfExtents.z <= 0.0f)
    {
        if (errorMessage != nullptr) *errorMessage = "三维碰撞箱的 XYZ 半尺寸都必须大于 0";
        return false;
    }
    return true;
}

std::optional<BlueprintCollisionBox3D> MakeBoundsCollisionBox3D(
    const BlueprintMesh3D& mesh, const int id, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (mesh.vertices.empty())
    {
        if (errorMessage != nullptr) *errorMessage = "不能为空网格生成三维碰撞箱";
        return std::nullopt;
    }
    BlueprintPoint3D lo{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    BlueprintPoint3D hi{-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()};
    for (const auto& v : mesh.vertices)
    {
        lo.x = std::min(lo.x, v.x); lo.y = std::min(lo.y, v.y); lo.z = std::min(lo.z, v.z);
        hi.x = std::max(hi.x, v.x); hi.y = std::max(hi.y, v.y); hi.z = std::max(hi.z, v.z);
    }
    BlueprintCollisionBox3D box;
    box.id = id;
    box.center = {(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
    box.halfExtents = {(hi.x - lo.x) * 0.5f, (hi.y - lo.y) * 0.5f, (hi.z - lo.z) * 0.5f};
    if (!ValidateBlueprintCollisionBox3D(box, errorMessage)) return std::nullopt;
    return box;
}

bool CreateBlueprintBody3D(PhysicsWorld& world, const BlueprintSolid3D& solid,
    const bool fixed, unsigned int& outHandle, std::string* errorMessage)
{
    outHandle = 0;
    const auto mesh = BuildExtrudedBlueprintMesh(solid, errorMessage);
    if (!mesh) return false;
    const auto box = MakeBoundsCollisionBox3D(*mesh, 1, errorMessage);
    if (!box) return false;
    if (!world.CreateBoxBody3D(box->center.x, box->center.y, box->center.z,
            box->halfExtents.x, box->halfExtents.y, box->halfExtents.z,
            0.0f, 0.0f, 0.0f, 1.0f, solid.mass, fixed, outHandle))
    {
        if (errorMessage != nullptr) *errorMessage = "Jolt 无法为三维蓝图实体创建盒体刚体";
        return false;
    }
    return true;
}

std::string SerializeBlueprintSolid3D(const BlueprintSolid3D& solid)
{
    std::ostringstream out;
    out << std::setprecision(9);
    out << "GUNFORGE_SOLID3D 1\n";
    std::string cleanName = solid.name;
    std::replace(cleanName.begin(), cleanName.end(), '\n', ' ');
    std::replace(cleanName.begin(), cleanName.end(), '\r', ' ');
    out << "name " << cleanName << '\n';
    out << "mass " << solid.mass << '\n';
    out << "top " << solid.topXY.size() << '\n';
    for (const auto& point : solid.topXY)
    {
        out << point.x << ' ' << point.y << '\n';
    }
    out << "front " << solid.frontXZ.size() << '\n';
    for (const auto& point : solid.frontXZ)
    {
        out << point.x << ' ' << point.z << '\n';
    }
    return out.str();
}

bool ParseBlueprintSolid3D(const std::string& text, BlueprintSolid3D& out,
    std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    const auto fail = [&](const std::string& message) {
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    };

    std::istringstream in(text);
    std::string magic;
    int version = 0;
    if (!(in >> magic >> version) || magic != "GUNFORGE_SOLID3D" || version != 1)
    {
        return fail("不是有效的三维实体蓝图文件（需要 GUNFORGE_SOLID3D 1）");
    }
    std::string lineTail;
    std::getline(in, lineTail);
    std::string nameLine;
    if (!std::getline(in, nameLine)) return fail("三维实体文件缺少名称");
    if (!nameLine.empty() && nameLine.back() == '\r') nameLine.pop_back();
    if (nameLine.rfind("name ", 0) != 0) return fail("三维实体文件缺少 name 字段");

    BlueprintSolid3D temp;
    temp.name = nameLine.substr(5);
    std::string keyword;
    std::size_t topCount = 0;
    std::size_t frontCount = 0;
    if (!(in >> keyword >> temp.mass) || keyword != "mass"
        || !std::isfinite(temp.mass) || !(temp.mass > 0.0f))
    {
        return fail("三维实体文件的 mass 必须为正有限数");
    }
    if (!(in >> keyword >> topCount) || keyword != "top"
        || topCount < 3 || topCount > 512)
    {
        return fail("三维实体文件的上视图点数无效（需要 3..512）");
    }
    temp.topXY.reserve(topCount);
    for (std::size_t i = 0; i < topCount; ++i)
    {
        BlueprintPoint3D point;
        if (!(in >> point.x >> point.y) || !std::isfinite(point.x) || !std::isfinite(point.y))
        {
            return fail("三维实体文件的上视图坐标不完整或非有限");
        }
        temp.topXY.push_back(point);
    }
    if (!(in >> keyword >> frontCount) || keyword != "front"
        || frontCount < 2 || frontCount > 512)
    {
        return fail("三维实体文件的前视图点数无效（需要 2..512）");
    }
    temp.frontXZ.reserve(frontCount);
    for (std::size_t i = 0; i < frontCount; ++i)
    {
        BlueprintPoint3D point;
        if (!(in >> point.x >> point.z) || !std::isfinite(point.x) || !std::isfinite(point.z))
        {
            return fail("三维实体文件的前视图坐标不完整或非有限");
        }
        temp.frontXZ.push_back(point);
    }
    std::string extra;
    if (in >> extra) return fail("三维实体文件末尾包含多余数据");

    std::string meshError;
    if (!BuildExtrudedBlueprintMesh(temp, &meshError))
    {
        return fail("三维实体网格无效：" + meshError);
    }
    out = std::move(temp);
    return true;
}

bool SaveBlueprintSolid3DFile(const BlueprintSolid3D& solid,
    const std::filesystem::path& path, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (path.empty())
    {
        if (errorMessage != nullptr) *errorMessage = "三维实体文件路径为空";
        return false;
    }
    std::error_code directoryError;
    if (path.has_parent_path())
    {
        std::filesystem::create_directories(path.parent_path(), directoryError);
    }
    if (directoryError)
    {
        if (errorMessage != nullptr) *errorMessage = "无法创建三维实体目录：" + directoryError.message();
        return false;
    }
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "无法打开三维实体文件写入：" + path.string();
        return false;
    }
    const std::string text = SerializeBlueprintSolid3D(solid);
    file.write(text.data(), static_cast<std::streamsize>(text.size()));
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "写入三维实体文件失败：" + path.string();
        return false;
    }
    return true;
}

bool LoadBlueprintSolid3DFile(BlueprintSolid3D& out,
    const std::filesystem::path& path, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "找不到或无法打开三维实体文件：" + path.string();
        return false;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return ParseBlueprintSolid3D(buffer.str(), out, errorMessage);
}

} // namespace gunforge
