#pragma once

#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "modules/BlueprintSolid3D.hpp"

namespace gunforge
{
class PaintedPartAssembly;

// An authored XYZ point belonging to the editable 3D solid (world coordinates
// in the reset/design pose). Endpoints are drawn in the 3D viewport and can be
// attached to the static machine frame by a hinge, rigid link or spring.
struct Blueprint3DEndpoint
{
    int id = 0;
    BlueprintPoint3D position{};
};

enum class Blueprint3DConnectionKind
{
    Hinge = 0,
    RigidLink = 1,
    Spring = 2,
};

const char* ToString(Blueprint3DConnectionKind kind);

// All non-hinge connections attach endpoint A on the editable solid to a fixed
// world-space frame anchor. Hinge uses the endpoint itself as the frame pin.
// axis: 0 = X, 1 = Y, 2 = Z (the hinge's free rotation axis).
struct Blueprint3DConnection
{
    int id = 0;
    Blueprint3DConnectionKind kind = Blueprint3DConnectionKind::Spring;
    int endpointId = 0;
    BlueprintPoint3D anchor{};
    int axis = 2;
    float restLength = 0.12f;
    float stiffness = 24.0f;
    float damping = 1.2f;
    bool enabled = true;
    // targetPartId == 0: static machine frame (anchor/axis as before).
    // targetPartId != 0: connect endpoint A to another 3D blueprint body's
    // endpoint targetEndpointId. Cross-body hinges/rods/springs are solved in
    // the same Jolt world and projected together for behavior-package baking.
    int targetPartId = 0;
    int targetEndpointId = 0;
};

// Remaining physical-design data for one true 3D blueprint solid. It mirrors
// the legacy 2D blueprint page's collision boxes, endpoints and connections
// while keeping all coordinates in full XYZ.
struct Blueprint3DMechanism
{
    bool fixed = false;
    float gravityAcceleration = -2.4f;
    std::vector<BlueprintCollisionBox3D> boxes;
    std::vector<Blueprint3DEndpoint> endpoints;
    std::vector<Blueprint3DConnection> connections;
};

struct Blueprint3DPhysicsPose
{
    bool valid = false;
    BlueprintPoint3D position{};
    float quaternionX = 0.0f;
    float quaternionY = 0.0f;
    float quaternionZ = 0.0f;
    float quaternionW = 1.0f;
};

// A real Jolt 3D world for one editable BlueprintSolid3D:
//   * the authored collision boxes become a true 3D StaticCompoundShape body;
//   * endpoints can be attached to the frame by a 3D hinge, rigid distance link
//     or a spring/damper force applied at the actual rotated endpoint;
//   * gravity is applied as a true XYZ force at the centre of mass;
//   * a hidden static floor under the design pose gives collision feedback.
// Step rate is 480 Hz. The UI drives Advance(dt) only while IsRunning().
class Blueprint3DPhysics
{
public:
    Blueprint3DPhysics();
    ~Blueprint3DPhysics();

    Blueprint3DPhysics(const Blueprint3DPhysics&) = delete;
    Blueprint3DPhysics& operator=(const Blueprint3DPhysics&) = delete;

    bool Initialize(std::string* errorMessage = nullptr);
    void Shutdown();
    void Clear();
    [[nodiscard]] bool IsInitialized() const;
    [[nodiscard]] bool IsReady() const;
    [[nodiscard]] bool HasBody() const;
    [[nodiscard]] const std::string& GetLastError() const;

    // Rebuilds the Jolt world at the authored (reset) pose. Fails clearly if
    // the mesh is invalid, there are no collision boxes or a connection refers
    // to a missing/invalid endpoint.
    bool Rebuild(const BlueprintSolid3D& solid, const Blueprint3DMechanism& mechanism,
        std::string* errorMessage = nullptr);
    bool Reset(std::string* errorMessage = nullptr);

    void SetRunning(bool running);
    [[nodiscard]] bool IsRunning() const;
    void Advance(double frameDeltaSeconds);

    [[nodiscard]] Blueprint3DPhysicsPose GetPose() const;
    [[nodiscard]] float GetTimeSeconds() const;
    [[nodiscard]] float GetMaxConstraintError() const;
    [[nodiscard]] int GetActiveSpringCount() const;

    void SetGravityScale(float scale);
    [[nodiscard]] float GetGravityScale() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

struct Blueprint3DPhysicsBody
{
    int id = 0;
    BlueprintSolid3D solid;
    Blueprint3DMechanism mechanism;
};

// Multi-body Jolt world used by the 3D blueprint assembly: every
// Blueprint3DPhysicsBody becomes its own 3D compound rigid body; endpoint
// connections may target the static machine frame (targetPartId == 0) or an
// endpoint on another body. Hinges/distance rods become real Jolt constraints
// and springs apply equal-and-opposite endpoint forces.
class Blueprint3DPhysicsAssembly
{
public:
    Blueprint3DPhysicsAssembly();
    ~Blueprint3DPhysicsAssembly();

    Blueprint3DPhysicsAssembly(const Blueprint3DPhysicsAssembly&) = delete;
    Blueprint3DPhysicsAssembly& operator=(const Blueprint3DPhysicsAssembly&) = delete;

    bool Initialize(std::string* errorMessage = nullptr);
    void Shutdown();
    [[nodiscard]] bool IsInitialized() const;
    [[nodiscard]] bool IsReady() const;
    [[nodiscard]] const std::string& GetLastError() const;
    bool Rebuild(const std::vector<Blueprint3DPhysicsBody>& bodies,
        std::string* errorMessage = nullptr);
    bool Reset(std::string* errorMessage = nullptr);

    void SetRunning(bool running);
    [[nodiscard]] bool IsRunning() const;
    void Advance(double frameDeltaSeconds);

    [[nodiscard]] Blueprint3DPhysicsPose GetPoseForPart(int partId) const;
    [[nodiscard]] int GetBodyCount() const;
    [[nodiscard]] float GetTimeSeconds() const;
    [[nodiscard]] float GetMaxConstraintError() const;
    [[nodiscard]] int GetActiveSpringCount() const;

    void SetGravityScale(float scale);
    [[nodiscard]] float GetGravityScale() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

struct Blueprint3DWorkbenchDocument
{
    int activePartId = 0;
    std::vector<Blueprint3DPhysicsBody> parts;
};

// Version-3 .gfsolid container for a multi-part 3D blueprint assembly. Each
// part embeds the version-2 solid/physical-design payload; importing a v1/v2
// file still yields a one-part document.
[[nodiscard]] std::string SerializeBlueprint3DWorkbenchDocument(
    const Blueprint3DWorkbenchDocument& document);
bool ParseBlueprint3DWorkbenchDocument(const std::string& text,
    Blueprint3DWorkbenchDocument& outDocument, std::string* errorMessage = nullptr);
bool SaveBlueprint3DWorkbenchDocumentFile(const Blueprint3DWorkbenchDocument& document,
    const std::filesystem::path& path, std::string* errorMessage = nullptr);
bool LoadBlueprint3DWorkbenchDocumentFile(Blueprint3DWorkbenchDocument& outDocument,
    const std::filesystem::path& path, std::string* errorMessage = nullptr);

// Version-2 .gfsolid format: the original SOLID3D profiles plus optional
// physical-design data. Version-1 files still load (one automatic bounds box,
// no endpoints/connections), so earlier 3D blueprints stay compatible.
[[nodiscard]] std::string SerializeBlueprint3DMechanism(
    const BlueprintSolid3D& solid, const Blueprint3DMechanism& mechanism);
bool ParseBlueprint3DMechanism(const std::string& text, BlueprintSolid3D& outSolid,
    Blueprint3DMechanism& outMechanism, std::string* errorMessage = nullptr);
bool SaveBlueprint3DMechanismFile(const BlueprintSolid3D& solid,
    const Blueprint3DMechanism& mechanism, const std::filesystem::path& path,
    std::string* errorMessage = nullptr);
bool LoadBlueprint3DMechanismFile(BlueprintSolid3D& outSolid,
    Blueprint3DMechanism& outMechanism, const std::filesystem::path& path,
    std::string* errorMessage = nullptr);

// Builds an isolated legacy 2D PaintedPartAssembly from the XY projection of
// a 3D physical design. It powers behavior-package baking from the 3D page:
// the moving solid becomes one part (bounds rectangle + projected collision
// boxes/endpoints), frame hinges become planar Z hinges, springs keep their
// stiffness/damping but their natural length is re-fit to the planar XY
// distance, and each spring anchor becomes a fixed 2D frame part.
bool BuildPlanarized2DAssembly(const BlueprintSolid3D& solid,
    const Blueprint3DMechanism& mechanism, PaintedPartAssembly& outAssembly,
    int& outPartId, std::map<int, int>& outEndpointIds,
    std::string* errorMessage = nullptr);

struct Blueprint3DPlanarProjection
{
    std::map<int, int> partIds; // 3D part/solid ID -> PaintedPartAssembly part ID
    std::map<int, std::map<int, int>> endpointIds; // part ID -> endpoint-ID mapping
};

// Multi-body version used by the 3D assembly: every body becomes one planar
// PaintedPartAssembly part, and both frame and cross-body connections survive
// (Z-axis hinge, XY-distance spring, planarized rigid link where possible).
bool BuildPlanarized2DAssembly(const std::vector<Blueprint3DPhysicsBody>& bodies,
    PaintedPartAssembly& outAssembly, Blueprint3DPlanarProjection& outProjection,
    std::string* errorMessage = nullptr);

// Decomposes the polygon footprint of an extruded BlueprintSolid3D into
// maximal XYZ collision boxes (each spans the full Z extent). Cell centres
// inside the authored simple polygon are greedily merged into rectangles;
// coarsens the grid when maxBoxes would be exceeded. Returns one bounds box
// as a safe fallback if the polygon is too thin for the requested grid.
[[nodiscard]] std::vector<BlueprintCollisionBox3D> DecomposeExtrudedBlueprintCollisionBoxes(
    const BlueprintSolid3D& solid, float requestedCellSize, int maxBoxes = 64,
    float* outActualCellSize = nullptr);

} // namespace gunforge
