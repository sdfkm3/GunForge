#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

#include "modules/Blueprint3DPhysics.hpp"
#include "modules/HammerModule.hpp"
#include "modules/PaintedPartAssembly.hpp"
#include "modules/TriggerAssembly.hpp"
#include "modules/TriggerModule.hpp"

using namespace gunforge;

namespace
{
int Expect(const bool condition, const char* message)
{
    std::cout << (condition ? "[PASS] " : "[FAIL] ") << message << '\n';
    return condition ? 0 : 1;
}

float QuaternionAngle(const Blueprint3DPhysicsPose& pose)
{
    const float w = std::clamp(pose.quaternionW, -1.0f, 1.0f);
    return 2.0f * std::acos(w);
}
}

int main()
{
    int failures = 0;
    BlueprintSolid3D cube;
    cube.name = "物理测试方块";
    cube.mass = 2.0f;
    cube.topXY = {{0, 0, 0}, {0.2f, 0, 0}, {0.2f, 0.2f, 0}, {0, 0.2f, 0}};
    cube.frontXZ = {{0, 0, -0.05f}, {0.2f, 0, -0.05f},
        {0.2f, 0, 0.05f}, {0, 0, 0.05f}};
    const auto cubeMesh = BuildExtrudedBlueprintMesh(cube);
    failures += Expect(cubeMesh.has_value(), "test cube has a valid extruded mesh");
    std::string error;

    BlueprintSolid3D lShape;
    lShape.topXY = {{0, 0, 0}, {0.2f, 0, 0}, {0.2f, 0.08f, 0}, {0.08f, 0.08f, 0},
        {0.08f, 0.2f, 0}, {0, 0.2f, 0}};
    lShape.frontXZ = {{0, 0, -0.05f}, {0.2f, 0, -0.05f},
        {0.2f, 0, 0.05f}, {0, 0, 0.05f}};
    float actualCell = 0.0f;
    const std::vector<BlueprintCollisionBox3D> autoBoxes =
        DecomposeExtrudedBlueprintCollisionBoxes(lShape, 0.02f, 64, &actualCell);
    double autoBoxVolume = 0.0;
    bool autoBoxesValid = !autoBoxes.empty();
    for (const BlueprintCollisionBox3D& box : autoBoxes)
    {
        autoBoxesValid = autoBoxesValid && ValidateBlueprintCollisionBox3D(box);
        autoBoxVolume += 8.0 * box.halfExtents.x * box.halfExtents.y * box.halfExtents.z;
    }
    failures += Expect(autoBoxesValid && autoBoxes.size() >= 2 && autoBoxes.size() <= 64
                           && std::abs(actualCell - 0.02f) < 0.0001f
                           && std::abs(autoBoxVolume - 0.00256) < 0.00002,
        "extruded L-shaped mesh automatically decomposes into multiple valid fine XYZ collision boxes");

    BlueprintSolid3D thinBlade;
    thinBlade.mass = 0.4f;
    thinBlade.topXY = {{0, 0, 0}, {0.03f, 0, 0}, {0.03f, 0.03f, 0}, {0, 0.03f, 0}};
    thinBlade.frontXZ = {{0, 0, -0.01f}, {0.03f, 0, -0.01f},
        {0.03f, 0, 0.01f}, {0, 0, 0.01f}};
    float thinCell = 0.0f;
    const std::vector<BlueprintCollisionBox3D> thinBoxes =
        DecomposeExtrudedBlueprintCollisionBoxes(thinBlade, 0.01f, 64, &thinCell);
    Blueprint3DMechanism thinMechanism;
    thinMechanism.boxes = thinBoxes;
    thinMechanism.endpoints = {{1, {0.0f, 0.0f, 0.0f}}, {2, {0.03f, 0.03f, 0.0f}}};
    thinMechanism.connections = {
        {1, Blueprint3DConnectionKind::Hinge, 1, {0.0f, 0.0f, 0.0f}, 2, 0.0f, 0.0f, 0.0f, true},
        {2, Blueprint3DConnectionKind::Spring, 2, {0.03f, 0.03f, 0.02f}, 2,
            0.02f, 12.0f, 1.0f, true}};
    PaintedPartAssembly thinProjection;
    int thinPartId = 0;
    std::map<int, int> thinEndpointIds;
    const bool thinProjectedOk = BuildPlanarized2DAssembly(thinBlade, thinMechanism,
        thinProjection, thinPartId, thinEndpointIds, &error);
    failures += Expect(thinProjectedOk && !thinBoxes.empty()
                           && thinProjection.GetParts().size() == 2
                           && thinProjection.GetConnections().size() == 2
                           && thinEndpointIds.size() == 2,
        "sub-5mm-decomposed trigger-blade boxes are safely projected for behavior-package baking");

    BlueprintCollisionBox3D cubeBox;
    cubeBox.id = 1;
    cubeBox.center = {0.1f, 0.1f, 0.0f};
    cubeBox.halfExtents = {0.1f, 0.1f, 0.05f};
    Blueprint3DEndpoint corner{1, {0.0f, 0.0f, 0.0f}};
    Blueprint3DEndpoint springPoint{2, {0.2f, 0.1f, 0.0f}};

    Blueprint3DMechanism freeFall;
    freeFall.gravityAcceleration = -3.0f;
    freeFall.boxes.push_back(cubeBox);
    Blueprint3DPhysics physics;
    const bool initialized = physics.Initialize(&error);
    const bool rebuilt = initialized && physics.Rebuild(cube, freeFall, &error);
    failures += Expect(rebuilt && physics.IsReady() && physics.HasBody() && !physics.IsRunning()
                           && physics.GetPose().valid,
        "3D blueprint compound body builds in a real Jolt world at the authored pose");

    const Blueprint3DPhysicsPose start = physics.GetPose();
    physics.SetRunning(true);
    physics.Advance(0.05);
    const Blueprint3DPhysicsPose falling = physics.GetPose();
    failures += Expect(physics.IsRunning() && falling.position.z < start.position.z - 0.001f
                           && std::isfinite(falling.position.z) && physics.GetTimeSeconds() > 0.04f,
        "gravity applies a real XYZ force and the dynamic solid falls");

    physics.Advance(1.2);
    const Blueprint3DPhysicsPose landed = physics.GetPose();
    failures += Expect(landed.position.z > -0.060f && landed.position.z < 0.004f,
        "authored collision boxes collide with the static floor instead of tunnelling");

    Blueprint3DMechanism hinged = freeFall;
    hinged.endpoints.push_back(corner);
    hinged.connections.push_back({1, Blueprint3DConnectionKind::Hinge, 1,
        {0.0f, 0.0f, 0.0f}, 0, 0.0f, 0.0f, 0.0f, true});
    const bool hingeRebuilt = physics.Rebuild(cube, hinged, &error);
    physics.SetRunning(true);
    physics.Advance(0.20);
    const Blueprint3DPhysicsPose hingedPose = physics.GetPose();
    std::cout << "  hinge rebuilt=" << hingeRebuilt << " error=" << error
              << " angle=" << QuaternionAngle(hingedPose)
              << " constraint=" << physics.GetMaxConstraintError()
              << " z=" << hingedPose.position.z << '\n';
    failures += Expect(hingeRebuilt && physics.HasBody()
                           && QuaternionAngle(hingedPose) > 0.015f
                           && physics.GetMaxConstraintError() < 0.006f,
        "3D frame hinge pins the actual endpoint while gravity rotates the body");

    Blueprint3DMechanism sprung = freeFall;
    sprung.gravityAcceleration = 0.0f;
    sprung.endpoints.push_back(springPoint);
    sprung.connections.push_back({2, Blueprint3DConnectionKind::Spring, 2,
        {0.2f, 0.1f, 0.16f}, 2, 0.08f, 30.0f, 1.5f, true});
    const bool springRebuilt = physics.Rebuild(cube, sprung, &error);
    const float springStartZ = physics.GetPose().position.z;
    physics.SetRunning(true);
    physics.Advance(0.10);
    failures += Expect(springRebuilt && physics.GetActiveSpringCount() == 1
                           && physics.GetPose().position.z > springStartZ + 0.001f,
        "stretched 3D frame spring pulls the rotated endpoint and lifts the rigid body");

    Blueprint3DMechanism linked = freeFall;
    linked.endpoints.push_back(springPoint);
    linked.connections.push_back({3, Blueprint3DConnectionKind::RigidLink, 2,
        {0.2f, 0.1f, 0.16f}, 2, 0.16f, 0.0f, 0.0f, true});
    const bool linkRebuilt = physics.Rebuild(cube, linked, &error);
    physics.SetRunning(true);
    physics.Advance(0.22);
    failures += Expect(linkRebuilt && physics.HasBody()
                           && physics.GetMaxConstraintError() < 0.008f
                           && QuaternionAngle(physics.GetPose()) > 0.01f,
        "3D frame rigid rod preserves its full XYZ length while the solid swings");

    Blueprint3DMechanism bakeable;
    bakeable.boxes.push_back(cubeBox);
    bakeable.endpoints = {{1, {0.0f, 0.0f, 0.0f}}, {2, {0.2f, 0.2f, 0.0f}}};
    bakeable.connections = {
        {1, Blueprint3DConnectionKind::Hinge, 1, {0.0f, 0.0f, 0.0f}, 2, 0.0f, 0.0f, 0.0f, true},
        {2, Blueprint3DConnectionKind::Spring, 2, {0.2f, 0.2f, 0.15f}, 2,
            0.08f, 18.0f, 1.2f, true}};
    PaintedPartAssembly projected;
    int projectedPartId = 0;
    std::map<int, int> projectedEndpointIds;
    const bool projectedOk = BuildPlanarized2DAssembly(
        cube, bakeable, projected, projectedPartId, projectedEndpointIds, &error);
    std::optional<TriggerBehaviorPackage> bakedTrigger;
    std::optional<HammerBehaviorPackage> bakedHammer;
    if (projectedOk)
    {
        bakedTrigger = BakeBlueprintTriggerBehaviorFromAssembly(projected, projectedPartId, 0,
            20.0f * 3.14159265f / 180.0f, 0.35f, 24.0f, nullptr, &error);
        bakedHammer = BakeBlueprintHammerBehaviorFromAssembly(projected, projectedPartId,
            4.0f, 0.45f, 90.0f * 3.14159265f / 180.0f, 0.08f, 0.25f, nullptr, &error);
    }
    failures += Expect(projectedOk && projected.GetParts().size() == 2
                           && projected.GetConnections().size() == 2
                           && projectedEndpointIds.size() == 2
                           && projected.GetParts()[0].shapes.size() == cube.topXY.size()
                           && projected.GetParts()[0].shapes[0].type == BlueprintShapeType::Line
                           && bakedTrigger.has_value() && bakedTrigger->events.size() == 3
                           && bakedHammer.has_value() && !bakedHammer->frames.empty(),
        "XY-planarized 3D assembly bakes real trigger and hammer behavior packages");

    Blueprint3DMechanism saved = hinged;
    saved.endpoints.push_back(springPoint);
    saved.connections.push_back({2, Blueprint3DConnectionKind::Spring, 2,
        {0.2f, 0.1f, 0.16f}, 2, 0.08f, 30.0f, 1.5f, false});
    const std::string text = SerializeBlueprint3DMechanism(cube, saved);
    BlueprintSolid3D loadedSolid;
    Blueprint3DMechanism loadedMechanism;
    const bool loaded = ParseBlueprint3DMechanism(text, loadedSolid, loadedMechanism, &error);
    failures += Expect(loaded && loadedMechanism.boxes.size() == 1
                           && loadedMechanism.endpoints.size() == 2
                           && loadedMechanism.connections.size() == 2
                           && loadedMechanism.connections[0].kind == Blueprint3DConnectionKind::Hinge
                           && loadedMechanism.connections[1].kind == Blueprint3DConnectionKind::Spring
                           && !loadedMechanism.connections[1].enabled
                           && std::abs(loadedMechanism.connections[1].anchor.z - 0.16f) < 0.0001f,
        "SOLID3D v2 round-trips collision boxes, endpoints and XYZ connections");

    BlueprintSolid3D v1Solid;
    Blueprint3DMechanism v1Mechanism;
    const bool v1Loaded = ParseBlueprint3DMechanism(
        SerializeBlueprintSolid3D(cube), v1Solid, v1Mechanism, &error);
    failures += Expect(v1Loaded && v1Mechanism.boxes.size() == 1
                           && v1Mechanism.endpoints.empty()
                           && v1Mechanism.connections.empty(),
        "version-1 3D solid files remain loadable and receive a safe bounds collision box");

    // Multi-body assembly: a second editable polygon becomes a real Jolt body
    // and the trigger's spring can target its endpoint instead of the frame.
    BlueprintSolid3D cube2 = cube;
    cube2.name = "第二三维多边形";
    cube2.mass = 0.5f;
    cube2.topXY = {{0.25f, 0.0f, 0}, {0.45f, 0.0f, 0}, {0.45f, 0.2f, 0}, {0.25f, 0.2f, 0}};
    cube2.frontXZ = {{0.25f, 0, -0.05f}, {0.45f, 0, -0.05f},
        {0.45f, 0, 0.05f}, {0.25f, 0, 0.05f}};
    BlueprintCollisionBox3D cube2Box;
    cube2Box.id = 1;
    cube2Box.center = {0.35f, 0.1f, 0.0f};
    cube2Box.halfExtents = {0.1f, 0.1f, 0.05f};

    Blueprint3DPhysicsBody fixedBody{1, cube, freeFall};
    fixedBody.mechanism.gravityAcceleration = 0.0f;
    fixedBody.mechanism.fixed = true;
    fixedBody.mechanism.connections.clear();
    fixedBody.mechanism.endpoints = {{1, {0.2f, 0.1f, 0.0f}}};
    Blueprint3DPhysicsBody pulledBody{2, cube2, Blueprint3DMechanism{}};
    pulledBody.mechanism.gravityAcceleration = 0.0f;
    pulledBody.mechanism.boxes = {cube2Box};
    pulledBody.mechanism.endpoints = {{2, {0.35f, 0.1f, 0.0f}}};
    pulledBody.mechanism.connections = {{4, Blueprint3DConnectionKind::Spring, 2,
        {0.2f, 0.1f, 0.0f}, 2, 0.08f, 30.0f, 1.5f, true, 1, 1}};
    Blueprint3DPhysicsAssembly assembly;
    std::string multiError;
    const bool assemblyInitialized = assembly.Initialize(&multiError);
    const bool assemblyRebuilt = assemblyInitialized
        && assembly.Rebuild({fixedBody, pulledBody}, &multiError);
    assembly.SetRunning(true);
    assembly.Advance(0.12);
    const Blueprint3DPhysicsPose pulledPose = assembly.GetPoseForPart(2);
    const Blueprint3DPhysicsPose fixedPose = assembly.GetPoseForPart(1);
    failures += Expect(assemblyRebuilt && assembly.GetBodyCount() == 2
                           && assembly.GetActiveSpringCount() == 1
                           && pulledPose.valid && fixedPose.valid
                           && pulledPose.position.x < 0.335f
                           && pulledPose.position.x > 0.25f
                           && std::abs(fixedPose.position.x - 0.1f) < 0.003f,
        "multi-body Jolt assembly pulls a second editable polygon through an endpoint-to-endpoint spring");

    Blueprint3DWorkbenchDocument document;
    document.activePartId = 1;
    document.parts = {fixedBody, pulledBody};
    const std::string documentText = SerializeBlueprint3DWorkbenchDocument(document);
    Blueprint3DWorkbenchDocument parsedDocument;
    const bool documentParsed = ParseBlueprint3DWorkbenchDocument(
        documentText, parsedDocument, &multiError);
    failures += Expect(documentParsed && parsedDocument.activePartId == 1
                           && parsedDocument.parts.size() == 2
                           && parsedDocument.parts[1].mechanism.connections.size() == 1
                           && parsedDocument.parts[1].mechanism.connections[0].targetPartId == 1
                           && parsedDocument.parts[1].mechanism.connections[0].targetEndpointId == 1,
        "SOLID3D v3 document round-trips a multi-part assembly and cross-part connection targets");

    Blueprint3DMechanism anchored = bakeable;
    anchored.connections[1].targetPartId = 2;
    anchored.connections[1].targetEndpointId = 1;
    anchored.connections[1].anchor = {0.45f, 0.1f, 0.05f};
    anchored.connections[1].restLength = 0.09f;
    BlueprintSolid3D cubeAnchor = cube2;
    for (BlueprintPoint3D& point : cubeAnchor.topXY) point.x += 0.15f;
    for (BlueprintPoint3D& point : cubeAnchor.frontXZ) point.x += 0.15f;
    BlueprintCollisionBox3D anchorBox = cube2Box;
    anchorBox.center.x += 0.15f;
    Blueprint3DMechanism anchorMechanism;
    anchorMechanism.gravityAcceleration = 0.0f;
    anchorMechanism.fixed = true;
    anchorMechanism.boxes = {anchorBox};
    anchorMechanism.endpoints = {{1, {0.45f, 0.1f, 0.05f}}};
    const std::vector<Blueprint3DPhysicsBody> assemblyBodies = {
        {1, cube, anchored}, {2, cubeAnchor, anchorMechanism}};
    PaintedPartAssembly multiProjectionAssembly;
    Blueprint3DPlanarProjection multiProjection;
    TriggerBakeDiagnostics multiDiagnostics;
    const bool multiProjectedOk = BuildPlanarized2DAssembly(
        assemblyBodies, multiProjectionAssembly, multiProjection, &multiError);
    std::optional<TriggerBehaviorPackage> multiBaked;
    if (multiProjectedOk)
    {
        const auto triggerPart = multiProjection.partIds.find(1);
        if (triggerPart != multiProjection.partIds.end())
        {
            multiBaked = BakeBlueprintTriggerBehaviorFromAssembly(
                multiProjectionAssembly, triggerPart->second, 0,
                20.0f * 3.14159265f / 180.0f, 0.35f, 64.0f, nullptr, &multiError,
                &multiDiagnostics);
        }
    }
    bool idleBlueprintBoxesReady = false;
    if (multiBaked.has_value())
    {
        TriggerAssembly idleAssembly(*multiBaked);
        idleBlueprintBoxesReady = idleAssembly.IsValid()
            && idleAssembly.GetState() == TriggerAssemblyState::Idle
            && idleAssembly.GetPose().blueprintBoxes.size()
                == multiBaked->blueprintBoxes.size()
            && !idleAssembly.GetPose().blueprintBoxes.empty();
    }
    std::cout << "  multi projection ok=" << multiProjectedOk << " parts="
              << multiProjectionAssembly.GetParts().size() << " connections="
              << multiProjectionAssembly.GetConnections().size() << " baked="
              << multiBaked.has_value() << " error=" << multiError << '\n';
    failures += Expect(multiProjectedOk && multiProjectionAssembly.GetParts().size() == 2
                           && multiProjectionAssembly.GetConnections().size() == 2
                           && multiProjection.partIds.size() == 2
                           && multiBaked.has_value() && multiBaked->events.size() == 3
                           && multiDiagnostics.succeeded
                           && multiDiagnostics.samples.size() == multiBaked->frames.size()
                           && !multiDiagnostics.samples.front().returning
                           && multiBaked->blueprintFillPolygon.size() == cube.topXY.size()
                           && multiBaked->blueprintFillTriangles.size() == cube.topXY.size() - 2
                           && idleBlueprintBoxesReady,
        "two-part XY projection bakes a real trigger package with the second polygon as its spring anchor");

    std::cout << failures << " failure(s)\n";
    return failures == 0 ? 0 : 1;
}
