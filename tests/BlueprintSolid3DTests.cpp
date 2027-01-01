#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

#include "modules/BlueprintSolid3D.hpp"
#include "physics/PhysicsWorld.hpp"

using namespace gunforge;
namespace
{
int Expect(const bool condition, const char* message)
{
    std::cout << (condition ? "[PASS] " : "[FAIL] ") << message << '\n';
    return condition ? 0 : 1;
}
}

int main()
{
    int failures = 0;
    BlueprintSolid3D square;
    square.name = "三维方块";
    square.topXY = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    square.frontXZ = {{0, 0, -0.1f}, {1, 0, -0.1f}, {1, 0, 0.1f}, {0, 0, 0.1f}};
    std::string error;
    const auto mesh = BuildExtrudedBlueprintMesh(square, &error);
    failures += Expect(mesh.has_value(), "two orthographic profiles build a closed extruded 3D mesh");
    if (mesh)
    {
        std::cout << "  square: vertices=" << mesh->vertices.size()
                  << " triangles=" << mesh->triangles.size()
                  << " volume=" << mesh->volume << '\n';
        failures += Expect(mesh->vertices.size() == 8 && mesh->triangles.size() == 12
                               && std::abs(mesh->volume - 0.2f) < 0.0005f
                               && std::abs(mesh->centroid.x - 0.5f) < 0.001f
                               && std::abs(mesh->centroid.y - 0.5f) < 0.001f
                               && std::abs(mesh->centroid.z) < 0.001f,
            "extrusion has bottom/top caps, side walls, correct volume and centroid");
        const auto props = ComputeBlueprintMassProperties(*mesh, 2.0f, &error);
        failures += Expect(props.has_value() && std::abs(props->mass - 2.0f) < 0.001f
                               && std::abs(props->diagonalInertia.x - 2.0f * (1.0f + 0.04f) / 12.0f) < 0.001f
                               && std::abs(props->diagonalInertia.z - 2.0f * (1.0f + 1.0f) / 12.0f) < 0.001f,
            "3D mass properties report mass, centroid and XYZ diagonal inertia");
        const auto box3d = MakeBoundsCollisionBox3D(*mesh, 7, &error);
        failures += Expect(box3d.has_value() && box3d->id == 7
                               && std::abs(box3d->center.x - 0.5f) < 0.001f
                               && std::abs(box3d->center.y - 0.5f) < 0.001f
                               && std::abs(box3d->center.z) < 0.001f
                               && std::abs(box3d->halfExtents.x - 0.5f) < 0.001f
                               && std::abs(box3d->halfExtents.y - 0.5f) < 0.001f
                               && std::abs(box3d->halfExtents.z - 0.1f) < 0.001f
                               && ValidateBlueprintCollisionBox3D(*box3d, &error),
            "real 3D collision box carries full XYZ centre/half-extents/rotation");
        BlueprintCollisionBox3D badBox = *box3d;
        badBox.halfExtents.z = 0.0f;
        failures += Expect(!ValidateBlueprintCollisionBox3D(badBox, &error) && !error.empty(),
            "3D collision box rejects zero Z thickness instead of silently degrading to 2D");
    }

    BlueprintSolid3D concave;
    concave.topXY = {{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {1, 1, 0}, {1, 2, 0}, {0, 2, 0}};
    concave.frontXZ = {{0, 0, 0}, {2, 0, 0}, {2, 0, 1}, {0, 0, 1}};
    const auto lMesh = BuildExtrudedBlueprintMesh(concave, &error);
    failures += Expect(lMesh.has_value() && std::abs(lMesh->volume - 3.0f) < 0.005f
                           && lMesh->triangles.size() == 20,
        "concave L-shaped top outline triangulates into a real 3D solid (volume 3)");

    concave.name = "凹形支架 / fixture";
    concave.mass = 2.75f;
    const std::string solidText = SerializeBlueprintSolid3D(concave);
    BlueprintSolid3D roundTrip;
    const bool parsed = ParseBlueprintSolid3D(solidText, roundTrip, &error);
    std::optional<BlueprintMesh3D> roundTripMesh;
    if (parsed) roundTripMesh = BuildExtrudedBlueprintMesh(roundTrip, &error);
    failures += Expect(parsed && roundTrip.name == concave.name
                           && std::abs(roundTrip.mass - 2.75f) < 0.0001f
                           && roundTrip.topXY.size() == concave.topXY.size()
                           && roundTrip.frontXZ.size() == concave.frontXZ.size()
                           && std::abs(roundTrip.frontXZ[2].z - 1.0f) < 0.0001f
                           && roundTripMesh.has_value()
                           && std::abs(roundTripMesh->volume - 3.0f) < 0.005f,
        "SOLID3D entity text round-trips names, mass, both editable profiles and mesh volume");

    BlueprintSolid3D untouched = concave;
    const bool legacyRejected = !ParseBlueprintSolid3D(
        "GUNFORGE_BLUEPRINT 1\nparts 1\n", untouched, &error);
    failures += Expect(legacyRejected && !error.empty() && untouched.name == concave.name
                           && untouched.topXY.size() == concave.topXY.size(),
        "old 2D blueprint magic is rejected transactionally by the separate 3D entity parser");

    std::error_code fileError;
    const std::filesystem::path solidPath =
        std::filesystem::temp_directory_path(fileError) / "gunforge-blueprint3d-roundtrip.gfsolid";
    BlueprintSolid3D loaded;
    const bool saved = SaveBlueprintSolid3DFile(concave, solidPath, &error);
    const bool loadedOk = saved && LoadBlueprintSolid3DFile(loaded, solidPath, &error);
    failures += Expect(loadedOk && loaded.name == concave.name
                           && loaded.topXY.size() == concave.topXY.size()
                           && std::abs(loaded.frontXZ[2].z - 1.0f) < 0.0001f,
        "3D solid entity file saves and reloads independently of 2D .gfblueprint files");
    if (!fileError) (void)std::filesystem::remove(solidPath, fileError);

    BlueprintSolid3D invalid;
    invalid.topXY = {{0, 0, 0}, {1, 0, 0}};
    invalid.frontXZ = {{0, 0, 0}, {0, 0, 1}};
    failures += Expect(!BuildExtrudedBlueprintMesh(invalid, &error).has_value()
                           && !error.empty(),
        "invalid 3D blueprint profile is rejected with a clear reason");
    PhysicsWorld world;
    PhysicsWorld::Settings settings;
    if (world.Initialize(settings))
    {
        unsigned int handle = 0;
        const float s = 0.70710678f;
        const bool created = world.CreateBoxBody3D(1.0f, 2.0f, 3.0f, 0.5f, 0.25f, 0.1f,
            0.0f, 0.0f, s, s, 2.0f, false, handle);
        float px = 0, py = 0, pz = 0, qx = 0, qy = 0, qz = 0, qw = 0;
        const bool poseOk = created && world.GetBodyPosition(handle, px, py, pz)
            && world.GetBodyRotationQuaternion(handle, qx, qy, qz, qw);
        std::cout << "  3D body created=" << created << " handle=" << handle
                  << " pos=" << px << ',' << py << ',' << pz
                  << " quat=" << qx << ',' << qy << ',' << qz << ',' << qw << '\n';
        failures += Expect(poseOk && std::abs(px - 1.0f) < 0.001f && std::abs(pz - 3.0f) < 0.001f
                               && std::abs(qz - s) < 0.001f && std::abs(qw - s) < 0.001f,
            "true 3D Jolt box body is created with nonzero Z centre, XYZ half extents and quaternion rotation");
        failures += Expect(created && world.CreateHingeJoint3D(handle, 1.0f, 2.0f, 3.0f,
                               0, 1.0f, 2.0f, 3.0f, 1.0f, 0.0f, 0.0f),
            "3D hinge accepts full XYZ anchors and arbitrary hinge axis (X axis, frame attached)");
        failures += Expect(created && world.CreateDistanceLink3D(handle, 1.0f, 2.0f, 3.0f,
                               0, 1.0f, 2.0f, 3.6f, 0.6f),
            "3D rigid distance link accepts full XYZ anchors and a true 3D rod length");
        unsigned int bridgeHandle = 0;
        const bool bridged = CreateBlueprintBody3D(world, square, false, bridgeHandle, &error);
        float bx = 0, by = 0, bz = 0;
        const bool bridgePose = bridged && world.GetBodyPosition(bridgeHandle, bx, by, bz);
        failures += Expect(bridgePose && std::abs(bx - 0.5f) < 0.001f
                               && std::abs(by - 0.5f) < 0.001f && std::abs(bz) < 0.001f,
            "dual-profile solid bridges into a dynamic Jolt 3D body at its mesh bounds centre");
    }
    std::cout << failures << " failure(s)\n";
    return failures == 0 ? 0 : 1;
}
