#pragma once

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace gunforge
{
class PhysicsWorld;

struct BlueprintPoint3D
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct BlueprintSolid3D
{
    int id = 0;
    std::string name;
    float mass = 1.0f;
    // Two authored orthographic profiles of the SAME solid:
    // topXY = top view (X right, Y up); frontXZ = front view (X right, Z up).
    // This first 3D stage builds a true closed extrusion mesh from the XY
    // outline and the Z extent of the front profile. Arbitrary two-profile
    // lofting is the next refinement.
    std::vector<BlueprintPoint3D> topXY;
    std::vector<BlueprintPoint3D> frontXZ;
};

struct BlueprintMesh3D
{
    std::vector<BlueprintPoint3D> vertices;
    std::vector<std::array<int, 3>> triangles;
    float volume = 0.0f;
    BlueprintPoint3D centroid{};
};

struct BlueprintMassProperties3D
{
    float mass = 0.0f;
    BlueprintPoint3D centroid{};
    BlueprintPoint3D diagonalInertia{};
};

struct BlueprintCollisionBox3D
{
    int id = 0;
    BlueprintPoint3D center{};
    BlueprintPoint3D halfExtents{0.05f, 0.05f, 0.05f};
    BlueprintPoint3D eulerRadians{};
};

[[nodiscard]] bool ValidateBlueprintCollisionBox3D(
    const BlueprintCollisionBox3D& box, std::string* errorMessage = nullptr);

// First-pass helper for migration: wrap the generated mesh's XYZ bounds in a
// true 3D collision box (full X/Y/Z half extents, not a 2D box with depth).
[[nodiscard]] std::optional<BlueprintCollisionBox3D> MakeBoundsCollisionBox3D(
    const BlueprintMesh3D& mesh, int id = 1, std::string* errorMessage = nullptr);

// Bridges a two-profile 3D blueprint solid into a real Jolt 3D box body.
bool CreateBlueprintBody3D(PhysicsWorld& world, const BlueprintSolid3D& solid,
    bool fixed, unsigned int& outHandle, std::string* errorMessage = nullptr);

[[nodiscard]] std::optional<BlueprintMesh3D> BuildExtrudedBlueprintMesh(
    const BlueprintSolid3D& solid, std::string* errorMessage = nullptr);

[[nodiscard]] std::optional<BlueprintMassProperties3D> ComputeBlueprintMassProperties(
    const BlueprintMesh3D& mesh, float mass, std::string* errorMessage = nullptr);

// Human-readable, deterministic entity file for the 3D blueprint workbench.
// This is intentionally separate from the legacy 2D GUNFORGE_BLUEPRINT format,
// so old painted assemblies keep loading unchanged in their own workspace.
[[nodiscard]] std::string SerializeBlueprintSolid3D(const BlueprintSolid3D& solid);
bool ParseBlueprintSolid3D(const std::string& text, BlueprintSolid3D& out,
    std::string* errorMessage = nullptr);
bool SaveBlueprintSolid3DFile(const BlueprintSolid3D& solid,
    const std::filesystem::path& path, std::string* errorMessage = nullptr);
bool LoadBlueprintSolid3DFile(BlueprintSolid3D& out,
    const std::filesystem::path& path, std::string* errorMessage = nullptr);

} // namespace gunforge
