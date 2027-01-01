#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace gunforge
{

struct PaintCollisionBox
{
    int id = 0;
    float centerX = 0.0f;
    float centerY = 0.0f;
    float halfWidth = 0.08f;
    float halfHeight = 0.06f;
};

struct PaintEndpoint
{
    int id = 0;
    float x = 0.0f;
    float y = 0.0f;
};

enum class BlueprintShapeType
{
    Line,
    Rectangle,
    Circle,
    Arc,
};

// Vector blueprint primitive authored on the XY drawing plane.
// Line: start/end are its endpoints.
// Rectangle: start/end are opposite corners.
// Circle: start is centre, end is a radius point.
// Arc: start is centre, end is the start-angle point, sweepAngle is signed CCW.
struct BlueprintShape
{
    int id = 0;
    BlueprintShapeType type = BlueprintShapeType::Line;
    float startX = 0.0f;
    float startY = 0.0f;
    float endX = 0.0f;
    float endY = 0.0f;
    float sweepAngle = 3.14159265f;
};

struct PaintedGunPart
{
    int id = 0;
    std::string name;
    // Painted binary mask on the shared design canvas.
    std::vector<std::uint8_t> mask;
    std::vector<BlueprintShape> shapes;
    std::vector<PaintCollisionBox> boxes;
    std::vector<PaintEndpoint> endpoints;
    float mass = 1.0f;
    float halfDepth = 0.10f;
    bool fixed = false;
    // Authored painted-mass centre; also the Jolt rigid body origin.
    float originX = 0.0f;
    float originY = 0.0f;
};

enum class PaintedConnectionKind
{
    RigidLink,
    Hinge,
    Spring,
};

struct PaintedConnection
{
    int id = 0;
    PaintedConnectionKind kind = PaintedConnectionKind::RigidLink;
    int partA = 0;
    int endpointA = 0;
    // partB == 0 means a hinge to the hidden static machine frame.
    int partB = 0;
    int endpointB = 0;
    float restLength = 0.0f;
    float groundAnchorX = 0.0f;
    float groundAnchorY = 0.0f;
    // Spring parameters: axial force = k * (length - restLength) + c * radialVelocity.
    float stiffness = 300.0f;
    float damping = 8.0f;
    bool enabled = true;
};

// Hand-drawn gun-part assembly for the behavior-package studio.
//
// A part is a painted pixel mask (visual outline + authored mass centre),
// a user-placed set of collision boxes (the actual Jolt StaticCompoundShape)
// and a user-placed set of endpoints. Dynamic endpoints can be connected by
// a rigid DistanceConstraint or a revolute hinge, or a single endpoint can be
// pinned to the static frame. Everything is solved in a real Jolt world at
// 480 Hz; painted parts in the Design collision layer also collide with each
// other and with fixed painted parts.
class PaintedPartAssembly
{
public:
    static constexpr int kGridWidth = 144;
    static constexpr int kGridHeight = 104;
    static constexpr float kWorldMinX = -1.35f;
    static constexpr float kWorldMinY = -1.00f;
    static constexpr float kCellSize = 0.01875f;
    static constexpr float kWorldMaxX = kWorldMinX + kGridWidth * kCellSize;
    static constexpr float kWorldMaxY = kWorldMinY + kGridHeight * kCellSize;

    PaintedPartAssembly();
    ~PaintedPartAssembly();
    PaintedPartAssembly(const PaintedPartAssembly&) = delete;
    PaintedPartAssembly& operator=(const PaintedPartAssembly&) = delete;

    bool Initialize(std::string* errorMessage = nullptr);
    void Shutdown();
    [[nodiscard]] bool IsInitialized() const;
    [[nodiscard]] const std::string& GetLastError() const;
    void Clear();
    // Save/load the complete authored blueprint assembly (parts, vector
    // primitives, collision boxes, endpoints and all connections/springs).
    // Format: GunForge BLUEPRINT v1 UTF-8 text. Load is transactional: on
    // failure the existing design remains untouched.
    [[nodiscard]] std::string SerializeBlueprint() const;
    bool LoadBlueprint(const std::string& data, std::string* errorMessage = nullptr);
    bool SaveBlueprintFile(const std::filesystem::path& path, std::string* errorMessage = nullptr) const;
    bool LoadBlueprintFile(const std::filesystem::path& path, std::string* errorMessage = nullptr);

    int AddPart(const std::string& name = "");
    bool RemovePart(int partId);
    bool SetPartFixed(int partId, bool fixed);
    bool SetPartMass(int partId, float mass);
    bool ClearPartPaint(int partId);
    // Whole-part design move: shifts every authored blueprint primitive,
    // collision box and endpoint of this part by (deltaX, deltaY). Rigid-link
    // rest lengths touching this part follow the new endpoint distance;
    // spring natural lengths stay unchanged (so dragging can preload them).
    bool MovePart(int partId, float deltaX, float deltaY);
    // True if the world point is on/inside the part's blueprint outline or
    // authored collision boxes (used by the studio drag tool; pose-aware).
    [[nodiscard]] bool HitTestPart(int partId, float worldX, float worldY, float margin = 0.02f) const;
    // Paint/erase a circular brush footprint; coordinates are authored world
    // positions on the design canvas. Painting is intended while paused.
    bool PaintCircle(int partId, float worldX, float worldY, float radius, bool erase);
    bool PaintRectangle(int partId, float minX, float minY, float maxX, float maxY, bool erase = false);
    // Vector blueprint primitives. They replace the raster brush as the
    // authored outline; a part's drawn-geometry bounding-box centre is its
    // rigid-body origin (legacy pixel masks remain as a low-level fallback).
    int AddBlueprintLine(int partId, float x1, float y1, float x2, float y2);
    int AddBlueprintRectangle(int partId, float x1, float y1, float x2, float y2);
    int AddBlueprintCircle(int partId, float centerX, float centerY, float radius);
    int AddBlueprintArc(int partId, float centerX, float centerY, float radius,
        float startAngle, float sweepAngle);
    bool UpdateBlueprintShape(int partId, int shapeId,
        float startX, float startY, float endX, float endY, float sweepAngle);
    bool RemoveBlueprintShape(int partId, int shapeId);
    bool ClearBlueprintShapes(int partId);

    int AddCollisionBox(int partId, float centerX, float centerY, float halfWidth, float halfHeight);
    bool UpdateCollisionBox(int partId, int boxId, float centerX, float centerY, float halfWidth, float halfHeight);
    bool RemoveCollisionBox(int partId, int boxId);

    int AddEndpoint(int partId, float worldX, float worldY);
    bool MoveEndpoint(int partId, int endpointId, float worldX, float worldY);
    bool RemoveEndpoint(int partId, int endpointId);

    int ConnectRigidLink(int partA, int endpointA, int partB, int endpointB);
    // partB == 0 creates a hinge from endpointA to the fixed machine frame.
    // Two-part hinges should have roughly coincident authored endpoints.
    int ConnectHinge(int partA, int endpointA, int partB, int endpointB);
    // Axial spring/damper between endpoints on two painted parts (one may be
    // a fixed frame part). restLength <= 0 uses the current endpoint distance.
    // Compression pushes the endpoints apart; extension pulls them together.
    int ConnectSpring(
        int partA, int endpointA, int partB, int endpointB,
        float restLength = 0.0f, float stiffness = 300.0f, float damping = 8.0f);
    bool UpdateSpring(
        int connectionId, float restLength, float stiffness, float damping);
    bool RemoveConnection(int connectionId);
    bool SetConnectionEnabled(int connectionId, bool enabled);

    [[nodiscard]] const std::vector<PaintedGunPart>& GetParts() const;
    [[nodiscard]] const std::vector<PaintedConnection>& GetConnections() const;
    [[nodiscard]] bool HasPhysicsBody(int partId) const;
    [[nodiscard]] bool GetPartPose(int partId, float& outX, float& outY, float& outAngle) const;
    [[nodiscard]] bool GetEndpointWorld(
        int partId, int endpointId, float& outX, float& outY) const;

    void SetRunning(bool running);
    [[nodiscard]] bool IsRunning() const;
    void SetGravityScale(float scale);
    [[nodiscard]] float GetGravityScale() const;
    // Drag force for the next Advance() frame at a world point on a dynamic
    // part. It produces both COM force and torque on the rigid painted part.
    bool SetExternalForceAtPoint(int partId, float worldX, float worldY, float forceX, float forceY);
    void ClearExternalForces();
    void Advance(double frameDeltaSeconds);
    // Restores every authored part to its painted pose, zero velocities, and
    // pauses. Painted mask, boxes, endpoints and connections are retained.
    void Reset();
    [[nodiscard]] float GetTimeSeconds() const;
    [[nodiscard]] float GetMaxConstraintError() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gunforge
