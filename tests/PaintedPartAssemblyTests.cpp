#include <cmath>
#include <iostream>
#include <string>

#include "modules/PaintedPartAssembly.hpp"

namespace
{
using namespace gunforge;

int Expect(const bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << "[FAIL] " << message << '\n';
        return 1;
    }
    std::cout << "[PASS] " << message << '\n';
    return 0;
}

float EndpointDistance(const PaintedPartAssembly& assembly,
    const int partA, const int endpointA, const int partB, const int endpointB)
{
    float ax = 0, ay = 0, bx = 0, by = 0;
    (void)assembly.GetEndpointWorld(partA, endpointA, ax, ay);
    (void)assembly.GetEndpointWorld(partB, endpointB, bx, by);
    return std::hypot(ax - bx, ay - by);
}

} // namespace

int main()
{
    int failures = 0;
    PaintedPartAssembly assembly;
    std::string error;
    failures += Expect(assembly.Initialize(&error), "painted-part studio solver initializes");

    const int drawn = assembly.AddPart("手绘弹片");
    failures += Expect(drawn != 0 && assembly.GetParts().size() == 1
                           && !assembly.HasPhysicsBody(drawn),
        "new painted part starts as an empty drawing without a physics body");
    (void)assembly.PaintRectangle(drawn, -0.30f, 0.20f, 0.30f, 0.40f);
    failures += Expect(assembly.GetParts()[0].mask[
                           68 * PaintedPartAssembly::kGridWidth + 72] != 0,
        "brush creates painted pixels in the authored part mask");
    const float originBefore = assembly.GetParts()[0].originY;
    const int box = assembly.AddCollisionBox(drawn, 0.0f, 0.30f, 0.30f, 0.10f);
    const int endpoint = assembly.AddEndpoint(drawn, 0.20f, 0.30f);
    failures += Expect(box != 0 && endpoint != 0 && assembly.HasPhysicsBody(drawn)
                           && std::abs(originBefore - 0.30f) < 0.025f,
        "added collision box creates real Jolt body at painted-mass centre; endpoint placed");
    assembly.SetGravityScale(1.0f);
    assembly.SetRunning(true);
    for (int i = 0; i < 240; ++i) assembly.Advance(1.0 / 480.0);
    float fx = 0, fy = 0, angle = 0;
    (void)assembly.GetPartPose(drawn, fx, fy, angle);
    float ex = 0, ey = 0;
    (void)assembly.GetEndpointWorld(drawn, endpoint, ex, ey);
    failures += Expect(fy < originBefore - 0.02f && ey < 0.28f,
        "gravity accelerates the painted body and its authored endpoint follows the rigid pose");
    assembly.SetRunning(false);
    assembly.Reset();
    (void)assembly.GetPartPose(drawn, fx, fy, angle);
    failures += Expect(std::abs(fy - originBefore) < 0.0005f && std::abs(angle) < 0.0005f
                           && assembly.GetTimeSeconds() == 0.0f,
        "reset restores painted pose, endpoint frame and simulation clock");

    // Blueprint primitives replace brush pixels as the authored outline.
    PaintedPartAssembly blueprint;
    (void)blueprint.Initialize(&error);
    const int drafted = blueprint.AddPart("蓝图零件");
    const int rectShape = blueprint.AddBlueprintRectangle(drafted, -0.40f, -0.20f, 0.20f, 0.20f);
    failures += Expect(rectShape != 0 && blueprint.GetParts()[0].shapes.size() == 1
                           && std::abs(blueprint.GetParts()[0].originX + 0.10f) < 0.0005f
                           && std::abs(blueprint.GetParts()[0].originY) < 0.0005f,
        "blueprint rectangle is stored as a vector primitive; drawn bounds define the part centre");
    const int circleShape = blueprint.AddBlueprintCircle(drafted, 0.40f, 0.20f, 0.10f);
    const int lineShape = blueprint.AddBlueprintLine(drafted, -0.30f, -0.10f, -0.10f, 0.10f);
    const int arcShape = blueprint.AddBlueprintArc(drafted, 0.0f, 0.0f, 0.15f, 0.0f, 1.5707963f);
    failures += Expect(circleShape != 0 && lineShape != 0 && arcShape != 0
                           && blueprint.GetParts()[0].shapes.size() == 4
                           && std::abs(blueprint.GetParts()[0].originX - 0.05f) < 0.001f
                           && std::abs(blueprint.GetParts()[0].originY - 0.05f) < 0.001f,
        "blueprint line/circle/arc primitives combine into one part outline and bounding centre");
    failures += Expect(blueprint.UpdateBlueprintShape(drafted, rectShape, -0.50f, -0.25f, 0.10f, 0.15f, 0.0f)
                           && blueprint.RemoveBlueprintShape(drafted, arcShape)
                           && blueprint.GetParts()[0].shapes.size() == 3
                           && blueprint.AddCollisionBox(drafted, 0.0f, 0.0f, 0.25f, 0.15f) != 0
                           && blueprint.HasPhysicsBody(drafted),
        "blueprint primitives can be edited/deleted and user collision boxes build the physical body");
    failures += Expect(blueprint.ClearBlueprintShapes(drafted)
                           && blueprint.GetParts()[0].shapes.empty(),
        "clear blueprint geometry leaves collision boxes and endpoints authored separately");

    // Whole-part design drag moves all authored geometry and updates rods.
    PaintedPartAssembly moving;
    (void)moving.Initialize(&error);
    const int moveA = moving.AddPart("可拖件A");
    (void)moving.AddBlueprintRectangle(moveA, -0.50f, 0.0f, 0.0f, 0.20f);
    (void)moving.AddCollisionBox(moveA, -0.25f, 0.10f, 0.25f, 0.10f);
    const int moveApoint = moving.AddEndpoint(moveA, -0.10f, 0.10f);
    const int moveB = moving.AddPart("可拖件B");
    (void)moving.AddBlueprintCircle(moveB, 0.40f, 0.10f, 0.10f);
    (void)moving.AddCollisionBox(moveB, 0.40f, 0.10f, 0.10f, 0.10f);
    const int moveBpoint = moving.AddEndpoint(moveB, 0.35f, 0.10f);
    const int moveBtip = moving.AddEndpoint(moveB, 0.45f, 0.10f);
    const int movingRod = moving.ConnectRigidLink(moveA, moveApoint, moveB, moveBpoint);
    const int movingSpring = moving.ConnectSpring(moveA, moveApoint, moveB, moveBtip, 0.55f, 100.0f, 2.0f);
    const int moveAground = moving.AddEndpoint(moveA, -0.40f, 0.10f);
    const int movingGround = moving.ConnectHinge(moveA, moveAground, 0, 0);
    failures += Expect(movingRod != 0 && movingSpring != 0 && movingGround != 0
                           && moving.GetConnections().size() == 3
                           && moving.HitTestPart(moveA, -0.25f, 0.10f, 0.01f)
                           && moving.HitTestPart(moveB, 0.40f, 0.10f, 0.01f)
                           && !moving.HitTestPart(moveA, 0.65f, -0.50f, 0.01f),
        "part hit testing picks blueprint rectangles/circles and their collision interiors");
    failures += Expect(moving.MovePart(moveA, 0.10f, -0.05f),
        "whole blueprint part can be translated in design mode");
    const PaintedGunPart& movedA = moving.GetParts()[0];
    const PaintedGunPart& stayedB = moving.GetParts()[1];
    float movedOriginX = 0, movedOriginY = 0, movedAngle = 0;
    (void)moving.GetPartPose(moveA, movedOriginX, movedOriginY, movedAngle);
    float movedEpX = 0, movedEpY = 0;
    (void)moving.GetEndpointWorld(moveA, moveApoint, movedEpX, movedEpY);
    const PaintedConnection& movedRod = moving.GetConnections()[0];
    const PaintedConnection& movedSpring = moving.GetConnections()[1];
    failures += Expect(std::abs(movedOriginX + 0.15f) < 0.001f
                           && std::abs(movedOriginY - 0.05f) < 0.001f
                           && std::abs(movedA.boxes[0].centerX + 0.15f) < 0.001f
                           && std::abs(movedA.boxes[0].centerY - 0.05f) < 0.001f
                           && std::abs(movedEpX) < 0.001f && std::abs(movedEpY - 0.05f) < 0.001f
                           && std::abs(stayedB.originX - 0.40f) < 0.001f,
        "drag moves blueprint outline, collision box, endpoint and painted-mass centre together");
    const float newRodLength = std::hypot(0.35f - movedEpX, 0.10f - movedEpY);
    failures += Expect(std::abs(movedRod.restLength - newRodLength) < 0.001f
                           && std::abs(movedSpring.restLength - 0.55f) < 0.001f
                           && std::abs(moving.GetConnections()[2].groundAnchorX + 0.30f) < 0.001f
                           && std::abs(moving.GetConnections()[2].groundAnchorY - 0.05f) < 0.001f,
        "drag keeps rigid link length and ground anchor with the part while spring natural length stays fixed");
    failures += Expect(moving.HitTestPart(moveA, -0.15f, 0.05f, 0.01f)
                           && !moving.HitTestPart(moveA, 0.65f, -0.50f, 0.01f),
        "moved part remains hit-testable at its new blueprint/collision position");

    // Blueprint save/import round-trip: all authored data survives exactly.
    const std::string savedBlueprint = moving.SerializeBlueprint();
    PaintedPartAssembly restored;
    (void)restored.Initialize(&error);
    const bool restoredOk = restored.LoadBlueprint(savedBlueprint, &error);
    const PaintedGunPart* restoredA = nullptr;
    const PaintedGunPart* restoredB = nullptr;
    if (restoredOk && restored.GetParts().size() == 2)
    {
        restoredA = &restored.GetParts()[0];
        restoredB = &restored.GetParts()[1];
    }
    failures += Expect(restoredOk && restoredA != nullptr && restoredB != nullptr
                           && restoredA->name == "可拖件A"
                           && restoredA->shapes.size() == 1 && restoredA->boxes.size() == 1
                           && restoredA->endpoints.size() == 2
                           && std::abs(restoredA->boxes[0].centerX + 0.15f) < 0.001f
                           && std::abs(restoredA->boxes[0].centerY - 0.05f) < 0.001f
                           && restoredB->shapes.size() == 1 && restoredB->fixed == false
                           && restored.GetConnections().size() == 3,
        "blueprint save/import round-trip restores parts, shapes, boxes, endpoints and connections");
    bool restoredParamsOk = restoredOk && restored.GetConnections().size() == 3;
    if (restoredParamsOk)
    {
        const auto& rc = restored.GetConnections();
        restoredParamsOk = rc[0].kind == PaintedConnectionKind::RigidLink
            && std::abs(rc[0].restLength - newRodLength) < 0.001f
            && rc[1].kind == PaintedConnectionKind::Spring
            && std::abs(rc[1].stiffness - 100.0f) < 0.001f
            && std::abs(rc[1].damping - 2.0f) < 0.001f
            && std::abs(rc[1].restLength - 0.55f) < 0.001f
            && rc[2].kind == PaintedConnectionKind::Hinge && rc[2].partB == 0
            && std::abs(rc[2].groundAnchorX + 0.30f) < 0.001f
            && std::abs(rc[2].groundAnchorY - 0.05f) < 0.001f
            && restored.HasPhysicsBody(restoredA->id);
    }
    failures += Expect(restoredParamsOk,
        "import preserves spring stiffness/damping/L0, rigid rod length and frame hinge anchor");
    const std::vector<PaintedGunPart> beforeBadLoad = restored.GetParts();
    const bool badLoad = restored.LoadBlueprint("GUNFORGE_BLUEPRINT 1\nPARTS 1\nPART \"坏\" 1 0\n", &error);
    failures += Expect(!badLoad && !error.empty() && restored.GetParts().size() == beforeBadLoad.size()
                           && restored.GetConnections().size() == 3,
        "invalid blueprint import is rejected transactionally without damaging current design");

    // Painted pendulum: endpoint pinned to frame, drawn body and endpoint rotate about it.
    PaintedPartAssembly pendulum;
    (void)pendulum.Initialize(&error);
    const int bar = pendulum.AddPart("桨叶");
    (void)pendulum.PaintRectangle(bar, -0.30f, -0.04f, 0.18f, 0.04f);
    (void)pendulum.AddCollisionBox(bar, -0.06f, 0.0f, 0.24f, 0.04f);
    const int pivotEndpoint = pendulum.AddEndpoint(bar, -0.18f, 0.0f);
    const int tipEndpoint = pendulum.AddEndpoint(bar, 0.15f, 0.0f);
    const int groundHinge = pendulum.ConnectHinge(bar, pivotEndpoint, 0, 0);
    failures += Expect(groundHinge != 0 && pivotEndpoint != 0 && tipEndpoint != 0,
        "frame hinge can be created from an endpoint placed on a painted part");
    pendulum.SetRunning(true);
    for (int i = 0; i < 240; ++i) pendulum.Advance(1.0 / 480.0);
    float px = 0, py = 0, pa = 0;
    (void)pendulum.GetPartPose(bar, px, py, pa);
    float tipX0 = 0, tipY0 = 0;
    (void)pendulum.GetEndpointWorld(bar, tipEndpoint, tipX0, tipY0);
    failures += Expect(std::abs(pa) > 0.08f && pendulum.GetMaxConstraintError() < 0.012f
                           && std::abs(tipX0 - 0.15f) > 0.01f,
        "ground-hinged painted part rotates under gravity while its pivot endpoint stays pinned");

    // Two painted bars hinged at endpoints: real multi-body assembly.
    PaintedPartAssembly twins;
    (void)twins.Initialize(&error);
    const int first = twins.AddPart("上杆");
    (void)twins.PaintRectangle(first, -0.55f, 0.10f, -0.09f, 0.24f);
    (void)twins.AddCollisionBox(first, -0.32f, 0.17f, 0.23f, 0.07f);
    const int firstGround = twins.AddEndpoint(first, -0.48f, 0.17f);
    const int firstJoint = twins.AddEndpoint(first, -0.08f, 0.17f);
    const int second = twins.AddPart("下杆");
    (void)twins.PaintRectangle(second, -0.07f, 0.12f, 0.34f, 0.22f);
    (void)twins.AddCollisionBox(second, 0.135f, 0.17f, 0.205f, 0.05f);
    const int secondJoint = twins.AddEndpoint(second, -0.08f, 0.17f);
    const int secondTip = twins.AddEndpoint(second, 0.30f, 0.17f);
    failures += Expect(twins.ConnectHinge(first, firstGround, 0, 0) != 0
                           && twins.ConnectHinge(first, firstJoint, second, secondJoint) != 0
                           && twins.GetConnections().size() == 2,
        "two painted parts connect through shared endpoint hinge plus one frame pin");
    twins.SetRunning(true);
    float b0x = 0, b0y = 0, b0a = 0;
    (void)twins.GetPartPose(second, b0x, b0y, b0a);
    for (int i = 0; i < 300; ++i) twins.Advance(1.0 / 480.0);
    float aPoseX = 0, aPoseY = 0, aPoseA = 0;
    float bPoseX = 0, bPoseY = 0, bPoseA = 0;
    (void)twins.GetPartPose(first, aPoseX, aPoseY, aPoseA);
    (void)twins.GetPartPose(second, bPoseX, bPoseY, bPoseA);
    float tipWX = 0, tipWY = 0;
    (void)twins.GetEndpointWorld(second, secondTip, tipWX, tipWY);
    failures += Expect(std::abs(aPoseA) > 0.03f && std::abs(bPoseA) > 0.03f
                           && std::hypot(bPoseX - b0x, bPoseY - b0y) > 0.01f
                           && twins.GetMaxConstraintError() < 0.02f,
        "two painted parts move together with both endpoint hinges enforced by Jolt");

    // Rigid distance connection between endpoints of two different painted parts.
    PaintedPartAssembly linked;
    (void)linked.Initialize(&error);
    const int left = linked.AddPart("主动片");
    (void)linked.PaintRectangle(left, -0.40f, -0.05f, 0.0f, 0.05f);
    (void)linked.AddCollisionBox(left, -0.20f, 0.0f, 0.20f, 0.05f);
    const int leftPivot = linked.AddEndpoint(left, -0.30f, 0.0f);
    const int leftTail = linked.AddEndpoint(left, 0.0f, 0.0f);
    const int right = linked.AddPart("随动片");
    (void)linked.PaintRectangle(right, 0.10f, -0.04f, 0.40f, 0.04f);
    (void)linked.AddCollisionBox(right, 0.25f, 0.0f, 0.15f, 0.04f);
    const int rightHead = linked.AddEndpoint(right, 0.10f, 0.0f);
    (void)linked.AddEndpoint(right, 0.38f, 0.0f);
    (void)linked.ConnectHinge(left, leftPivot, 0, 0);
    const int rod = linked.ConnectRigidLink(left, leftTail, right, rightHead);
    failures += Expect(rod != 0, "rigid link connects endpoints on two painted parts");
    linked.SetRunning(true);
    float beforeX = 0, beforeY = 0, beforeA = 0;
    (void)linked.GetPartPose(right, beforeX, beforeY, beforeA);
    for (int i = 0; i < 300; ++i) linked.Advance(1.0 / 480.0);
    float afterX = 0, afterY = 0, afterA = 0;
    (void)linked.GetPartPose(right, afterX, afterY, afterA);
    const float rodDistance = EndpointDistance(linked, left, leftTail, right, rightHead);
    failures += Expect(std::hypot(afterX - beforeX, afterY - beforeY) > 0.02f
                           && std::abs(afterA) > 0.02f && std::abs(rodDistance - 0.10f) < 0.025f
                           && linked.GetMaxConstraintError() < 0.02f,
        "endpoint rigid link transfers motion from the driven painted part to the second part");

    // Collision boxes are real colliders: a free painted block lands on a fixed painted plate.
    PaintedPartAssembly collision;
    (void)collision.Initialize(&error);
    const int plate = collision.AddPart("固定砧板");
    (void)collision.PaintRectangle(plate, -0.50f, -0.20f, 0.50f, -0.10f);
    (void)collision.AddCollisionBox(plate, 0.0f, -0.15f, 0.50f, 0.05f);
    (void)collision.SetPartFixed(plate, true);
    const int block = collision.AddPart("自由块");
    (void)collision.PaintRectangle(block, -0.12f, 0.25f, 0.12f, 0.43f);
    (void)collision.AddCollisionBox(block, 0.0f, 0.34f, 0.12f, 0.09f);
    collision.SetRunning(true);
    for (int i = 0; i < 720; ++i) collision.Advance(1.0 / 480.0);
    float blockX = 0, blockY = 0, blockA = 0;
    (void)collision.GetPartPose(block, blockX, blockY, blockA);
    failures += Expect(blockY > -0.055f && blockY < 0.05f,
        "manually placed collision boxes collide: dynamic painted block rests on fixed painted plate");

    // Axial spring: extension pulls, compression pushes, damping dissipates.
    PaintedPartAssembly springSystem;
    (void)springSystem.Initialize(&error);
    const int springAnchor = springSystem.AddPart("固定弹簧座");
    (void)springSystem.PaintRectangle(springAnchor, -0.04f, -0.04f, 0.04f, 0.04f);
    (void)springSystem.AddCollisionBox(springAnchor, 0.0f, 0.0f, 0.04f, 0.04f);
    (void)springSystem.SetPartFixed(springAnchor, true);
    const int springAnchorPoint = springSystem.AddEndpoint(springAnchor, 0.0f, 0.0f);
    const int springMover = springSystem.AddPart("弹簧动片");
    (void)springSystem.PaintRectangle(springMover, 0.27f, -0.05f, 0.43f, 0.05f);
    (void)springSystem.AddCollisionBox(springMover, 0.35f, 0.0f, 0.08f, 0.05f);
    const int springMoverPoint = springSystem.AddEndpoint(springMover, 0.35f, 0.0f);
    const int spring = springSystem.ConnectSpring(springAnchor, springAnchorPoint,
        springMover, springMoverPoint, 0.22f, 100.0f, 2.0f);
    failures += Expect(spring != 0 && springSystem.GetConnections().size() == 1,
        "axial spring can be attached between endpoints on fixed and dynamic painted parts");
    springSystem.SetGravityScale(0.0f);
    springSystem.SetRunning(true);
    for (int i = 0; i < 60; ++i) springSystem.Advance(1.0 / 480.0);
    float moverX = 0, moverY = 0, moverAngle = 0;
    (void)springSystem.GetPartPose(springMover, moverX, moverY, moverAngle);
    failures += Expect(moverX < 0.32f && moverX > 0.18f,
        "stretched axial spring pulls the dynamic painted part toward its rest length");
    springSystem.Reset();
    failures += Expect(springSystem.UpdateSpring(spring, 0.45f, 140.0f, 3.0f),
        "spring rest length, stiffness and damping can be edited");
    springSystem.SetGravityScale(0.0f);
    springSystem.SetRunning(true);
    for (int i = 0; i < 60; ++i) springSystem.Advance(1.0 / 480.0);
    (void)springSystem.GetPartPose(springMover, moverX, moverY, moverAngle);
    failures += Expect(moverX > 0.37f && moverY < 0.01f,
        "compressed axial spring pushes the dynamic painted part away along its axis");
    springSystem.Reset();
    (void)springSystem.SetConnectionEnabled(spring, false);
    float dormantX = 0, dormantY = 0, dormantAngle = 0;
    (void)springSystem.GetPartPose(springMover, dormantX, dormantY, dormantAngle);
    springSystem.SetGravityScale(0.0f);
    springSystem.SetRunning(true);
    for (int i = 0; i < 60; ++i) springSystem.Advance(1.0 / 480.0);
    (void)springSystem.GetPartPose(springMover, moverX, moverY, moverAngle);
    failures += Expect(std::abs(moverX - dormantX) < 0.0002f
                           && std::abs(moverY - dormantY) < 0.0002f
                           && !springSystem.GetConnections()[0].enabled,
        "disabled spring is retained in the design but applies no force to the solver");

    // Off-centre spring force on a hinged painted part produces real torque.
    PaintedPartAssembly springTorque;
    (void)springTorque.Initialize(&error);
    const int torqueBar = springTorque.AddPart("受扭摆片");
    (void)springTorque.PaintRectangle(torqueBar, -0.26f, -0.04f, 0.18f, 0.04f);
    (void)springTorque.AddCollisionBox(torqueBar, -0.04f, 0.0f, 0.22f, 0.04f);
    const int torquePivot = springTorque.AddEndpoint(torqueBar, -0.20f, 0.0f);
    const int torqueTip = springTorque.AddEndpoint(torqueBar, 0.15f, 0.0f);
    (void)springTorque.ConnectHinge(torqueBar, torquePivot, 0, 0);
    const int torqueAnchor = springTorque.AddPart("弹簧上座");
    (void)springTorque.PaintRectangle(torqueAnchor, 0.11f, 0.26f, 0.19f, 0.32f);
    (void)springTorque.AddCollisionBox(torqueAnchor, 0.15f, 0.29f, 0.04f, 0.03f);
    (void)springTorque.SetPartFixed(torqueAnchor, true);
    const int torqueAnchorPoint = springTorque.AddEndpoint(torqueAnchor, 0.15f, 0.29f);
    (void)springTorque.ConnectSpring(torqueBar, torqueTip, torqueAnchor, torqueAnchorPoint,
        0.18f, 120.0f, 2.5f);
    springTorque.SetGravityScale(0.0f);
    springTorque.SetRunning(true);
    for (int i = 0; i < 90; ++i) springTorque.Advance(1.0 / 480.0);
    float barX = 0, barY = 0, barAngle = 0;
    (void)springTorque.GetPartPose(torqueBar, barX, barY, barAngle);
    failures += Expect(barAngle > 0.03f && springTorque.GetMaxConstraintError() < 0.015f,
        "spring pulled at a painted part's tip creates torque and rotates it about its real hinge");

    // Editing endpoints, boxes and connections.
    failures += Expect(twins.UpdateCollisionBox(first, twins.GetParts()[0].boxes[0].id,
                           -0.32f, 0.17f, 0.24f, 0.075f)
                           && std::abs(twins.GetParts()[0].boxes[0].halfHeight - 0.075f) < 0.0001f,
        "collision box position/size can be edited on the painted part");
    const int movedEndpointId = firstJoint;
    failures += Expect(twins.MoveEndpoint(first, movedEndpointId, -0.07f, 0.17f),
        "endpoint can be moved on the painted part");
    const int beforeConnections = static_cast<int>(twins.GetConnections().size());
    failures += Expect(twins.RemoveEndpoint(second, secondTip)
                           && static_cast<int>(twins.GetConnections().size()) == beforeConnections,
        "removing an unconnected endpoint keeps other connections intact");
    const int attachedEndpoint = twins.GetParts()[0].endpoints[0].id;
    failures += Expect(twins.RemoveEndpoint(first, attachedEndpoint)
                           && twins.GetConnections().size() == 1,
        "removing a hinged endpoint also removes its dependent connection");
    (void)error;
    return failures == 0 ? 0 : 1;
}
