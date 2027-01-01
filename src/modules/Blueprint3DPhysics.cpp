#include "modules/Blueprint3DPhysics.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>

#include "modules/PaintedPartAssembly.hpp"
#include "physics/PhysicsWorld.hpp"

namespace gunforge
{
namespace
{

constexpr float kFixedDelta = 1.0f / 480.0f;
constexpr float kFloorDrop = 0.035f;
constexpr float kFloorHalfThickness = 0.025f;
constexpr float kFloorHalfExtent = 0.65f;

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

struct Quat
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

[[nodiscard]] Quat Normalize(const Quat q)
{
    const float n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n < 1.0e-7f) return {};
    return {q.x / n, q.y / n, q.z / n, q.w / n};
}

[[nodiscard]] V3 Rotate(const Quat q, const V3 v)
{
    const V3 u{q.x, q.y, q.z};
    return u * (2.0f * Dot(u, v)) + v * (q.w * q.w - Dot(u, u))
        + Cross(u, v) * (2.0f * q.w);
}

[[nodiscard]] V3 TransformPoint(const Blueprint3DPhysicsPose& pose, const V3 centroid,
    const BlueprintPoint3D& authoredPoint)
{
    const V3 local = ToV3(authoredPoint) - centroid;
    return pose.valid
        ? ToV3(pose.position) + Rotate(
              Normalize({pose.quaternionX, pose.quaternionY, pose.quaternionZ, pose.quaternionW}),
              local)
        : ToV3(authoredPoint);
}

[[nodiscard]] bool Finite(const BlueprintPoint3D& p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

[[nodiscard]] BlueprintCollisionBox3D BoundsBoxFromMesh(const BlueprintMesh3D& mesh)
{
    BlueprintCollisionBox3D box;
    box.id = 1;
    if (mesh.vertices.empty()) return box;
    BlueprintPoint3D lo{
        std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max()};
    BlueprintPoint3D hi{
        -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max()};
    for (const BlueprintPoint3D& p : mesh.vertices)
    {
        lo.x = std::min(lo.x, p.x); lo.y = std::min(lo.y, p.y); lo.z = std::min(lo.z, p.z);
        hi.x = std::max(hi.x, p.x); hi.y = std::max(hi.y, p.y); hi.z = std::max(hi.z, p.z);
    }
    box.center = {(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
    box.halfExtents = {
        std::max(0.005f, (hi.x - lo.x) * 0.5f),
        std::max(0.005f, (hi.y - lo.y) * 0.5f),
        std::max(0.005f, (hi.z - lo.z) * 0.5f)};
    return box;
}

} // namespace

const char* ToString(const Blueprint3DConnectionKind kind)
{
    switch (kind)
    {
    case Blueprint3DConnectionKind::Hinge: return "机架铰链";
    case Blueprint3DConnectionKind::RigidLink: return "机架刚性杆";
    case Blueprint3DConnectionKind::Spring: return "机架弹簧";
    }
    return "连接";
}

struct Blueprint3DPhysics::Impl
{
    PhysicsWorld world;
    bool initialized = false;
    bool ready = false;
    bool running = false;
    bool fixed = false;
    bool hasBody = false;
    BlueprintSolid3D solid;
    Blueprint3DMechanism mechanism;
    BlueprintMesh3D mesh;
    V3 centroid{};
    float mass = 1.0f;
    unsigned int bodyHandle = 0;
    unsigned int floorHandle = 0;
    float time = 0.0f;
    float accumulator = 0.0f;
    float gravityScale = 1.0f;
    float maxConstraintError = 0.0f;
    std::string lastError;
    Blueprint3DPhysicsPose pose{};
    std::vector<Blueprint3DConnection> activeSprings;

    [[nodiscard]] const Blueprint3DEndpoint* FindEndpoint(const int id) const
    {
        for (const Blueprint3DEndpoint& endpoint : mechanism.endpoints)
        {
            if (endpoint.id == id) return &endpoint;
        }
        return nullptr;
    }

    void ShutdownWorld()
    {
        world.Shutdown();
        ready = false;
        running = false;
        hasBody = false;
        bodyHandle = 0;
        floorHandle = 0;
        activeSprings.clear();
    }

    [[nodiscard]] bool Fail(const std::string& message, std::string* errorMessage)
    {
        lastError = message;
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    }

    bool Rebuild(const BlueprintSolid3D& sourceSolid, const Blueprint3DMechanism& sourceMechanism,
        std::string* errorMessage)
    {
        if (errorMessage != nullptr) errorMessage->clear();
        lastError.clear();
        if (!initialized) return Fail("三维物理解算器尚未初始化", errorMessage);

        ShutdownWorld();
        solid = sourceSolid;
        mechanism = sourceMechanism;
        pose = {};
        time = 0.0f;
        accumulator = 0.0f;
        maxConstraintError = 0.0f;

        std::string meshError;
        const auto builtMesh = BuildExtrudedBlueprintMesh(solid, &meshError);
        if (!builtMesh) return Fail("三维网格无效，无法建立刚体：" + meshError, errorMessage);
        mesh = *builtMesh;
        centroid = ToV3(mesh.centroid);
        mass = solid.mass;
        if (!(mass > 0.0f) || !std::isfinite(mass))
        {
            return Fail("三维实体质量必须为正有限数", errorMessage);
        }
        if (mechanism.boxes.empty())
        {
            return Fail("还没有碰撞箱：先按网格包围盒生成或添加碰撞箱，才能参与 Jolt 求解", errorMessage);
        }

        std::vector<PhysicsWorld::LocalCollisionBox3D> localBoxes;
        localBoxes.reserve(mechanism.boxes.size());
        for (const BlueprintCollisionBox3D& box : mechanism.boxes)
        {
            std::string boxError;
            if (!ValidateBlueprintCollisionBox3D(box, &boxError))
            {
                return Fail("碰撞箱 #" + std::to_string(box.id) + " 无效：" + boxError, errorMessage);
            }
            localBoxes.push_back({
                box.center.x - centroid.x, box.center.y - centroid.y, box.center.z - centroid.z,
                box.halfExtents.x, box.halfExtents.y, box.halfExtents.z,
                box.eulerRadians.x, box.eulerRadians.y, box.eulerRadians.z});
        }

        PhysicsWorld::Settings settings;
        settings.fixedStepsPerSecond = 480;
        settings.collisionSteps = 1;
        settings.startPaused = false;
        if (!world.Initialize(settings))
        {
            return Fail("Jolt 3D 世界初始化失败", errorMessage);
        }
        if (!world.CreateCompoundBoxBody3D(centroid.x, centroid.y, centroid.z,
                localBoxes, mass, mechanism.fixed, bodyHandle, PhysicsWorld::CollisionGroup::Design))
        {
            ShutdownWorld();
            return Fail("Jolt 无法创建三维复合碰撞刚体", errorMessage);
        }
        hasBody = true;
        fixed = mechanism.fixed;

        // Static floor under the authored pose: a real collision partner for
        // the dynamic solid and visual reference for gravity/drop feedback.
        V3 lo{1.0e9f, 1.0e9f, 1.0e9f};
        for (const BlueprintPoint3D& p : mesh.vertices)
        {
            lo.x = std::min(lo.x, p.x); lo.y = std::min(lo.y, p.y); lo.z = std::min(lo.z, p.z);
        }
        const float floorTopZ = lo.z - kFloorDrop;
        if (!world.CreateBoxBody3D(centroid.x, centroid.y, floorTopZ - kFloorHalfThickness,
                kFloorHalfExtent, kFloorHalfExtent, kFloorHalfThickness,
                0.0f, 0.0f, 0.0f, 1.0f, 1.0f, true, floorHandle))
        {
            ShutdownWorld();
            return Fail("Jolt 无法创建三维蓝图地面", errorMessage);
        }

        if (!fixed)
        {
            for (const Blueprint3DConnection& connection : mechanism.connections)
            {
                if (!connection.enabled) continue;
                const Blueprint3DEndpoint* endpoint = FindEndpoint(connection.endpointId);
                if (endpoint == nullptr)
                {
                    ShutdownWorld();
                    return Fail("连接 #" + std::to_string(connection.id)
                        + " 引用了不存在的端点 #" + std::to_string(connection.endpointId), errorMessage);
                }
                if (!Finite(endpoint->position) || !Finite(connection.anchor))
                {
                    ShutdownWorld();
                    return Fail("连接 #" + std::to_string(connection.id) + " 包含非有限坐标", errorMessage);
                }
                if (connection.kind == Blueprint3DConnectionKind::Hinge)
                {
                    V3 axis{0.0f, 0.0f, 0.0f};
                    if (connection.axis == 0) axis.x = 1.0f;
                    else if (connection.axis == 1) axis.y = 1.0f;
                    else axis.z = 1.0f;
                    if (!world.CreateHingeJoint3D(bodyHandle,
                            endpoint->position.x, endpoint->position.y, endpoint->position.z,
                            0, endpoint->position.x, endpoint->position.y, endpoint->position.z,
                            axis.x, axis.y, axis.z))
                    {
                        ShutdownWorld();
                        return Fail("连接 #" + std::to_string(connection.id)
                            + "：Jolt 无法创建 XYZ 机架铰链", errorMessage);
                    }
                }
                else if (connection.kind == Blueprint3DConnectionKind::RigidLink)
                {
                    if (!(connection.restLength > 0.002f) || !std::isfinite(connection.restLength))
                    {
                        ShutdownWorld();
                        return Fail("机架刚性杆 #" + std::to_string(connection.id) + " 的长度必须大于 0.002 m",
                            errorMessage);
                    }
                    if (!world.CreateDistanceLink3D(bodyHandle,
                            endpoint->position.x, endpoint->position.y, endpoint->position.z,
                            0, connection.anchor.x, connection.anchor.y, connection.anchor.z,
                            connection.restLength))
                    {
                        ShutdownWorld();
                        return Fail("连接 #" + std::to_string(connection.id)
                            + "：Jolt 无法创建三维机架刚性杆", errorMessage);
                    }
                }
                else
                {
                    if (!(connection.restLength > 0.002f) || connection.stiffness < 0.0f
                        || connection.damping < 0.0f || !std::isfinite(connection.restLength)
                        || !std::isfinite(connection.stiffness) || !std::isfinite(connection.damping))
                    {
                        ShutdownWorld();
                        return Fail("机架弹簧 #" + std::to_string(connection.id) + " 参数无效", errorMessage);
                    }
                    activeSprings.push_back(connection);
                }
            }
        }

        pose.valid = true;
        pose.position = ToPoint(centroid);
        pose.quaternionX = pose.quaternionY = pose.quaternionZ = 0.0f;
        pose.quaternionW = 1.0f;
        ready = true;
        running = false;
        return true;
    }

    void UpdatePoseAndError()
    {
        if (!ready || !hasBody) return;
        float px = 0.0f, py = 0.0f, pz = 0.0f;
        if (world.GetBodyPosition(bodyHandle, px, py, pz))
        {
            pose.valid = true;
            pose.position = {px, py, pz};
        }
        float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
        if (world.GetBodyRotationQuaternion(bodyHandle, qx, qy, qz, qw))
        {
            const Quat normalized = Normalize({qx, qy, qz, qw});
            pose.quaternionX = normalized.x;
            pose.quaternionY = normalized.y;
            pose.quaternionZ = normalized.z;
            pose.quaternionW = normalized.w;
        }
        float worst = 0.0f;
        for (const Blueprint3DConnection& connection : mechanism.connections)
        {
            if (!connection.enabled || connection.kind == Blueprint3DConnectionKind::Spring) continue;
            const Blueprint3DEndpoint* endpoint = FindEndpoint(connection.endpointId);
            if (endpoint == nullptr) continue;
            const V3 point = TransformPoint(pose, centroid, endpoint->position);
            float error = 0.0f;
            if (connection.kind == Blueprint3DConnectionKind::Hinge)
            {
                error = Length(point - ToV3(endpoint->position));
            }
            else
            {
                error = std::abs(Length(point - ToV3(connection.anchor)) - connection.restLength);
            }
            worst = std::max(worst, error);
        }
        maxConstraintError = worst;
    }

    void StepFixed(const float delta)
    {
        if (!fixed && hasBody)
        {
            world.AddBodyForce3D(bodyHandle, 0.0f, 0.0f,
                mass * mechanism.gravityAcceleration * gravityScale);

            if (!activeSprings.empty())
            {
                float px = 0.0f, py = 0.0f, pz = 0.0f;
                float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
                float vx = 0.0f, vy = 0.0f, vz = 0.0f;
                float wx = 0.0f, wy = 0.0f, wz = 0.0f;
                (void)world.GetBodyPosition(bodyHandle, px, py, pz);
                (void)world.GetBodyRotationQuaternion(bodyHandle, qx, qy, qz, qw);
                (void)world.GetBodyLinearVelocity(bodyHandle, vx, vy, vz);
                (void)world.GetBodyAngularVelocity(bodyHandle, wx, wy, wz);
                const V3 bodyPosition{px, py, pz};
                const Quat rotation = Normalize({qx, qy, qz, qw});
                const V3 omega{wx, wy, wz};
                const V3 linearVelocity{vx, vy, vz};
                for (const Blueprint3DConnection& spring : activeSprings)
                {
                    const Blueprint3DEndpoint* endpoint = FindEndpoint(spring.endpointId);
                    if (endpoint == nullptr) continue;
                    const V3 localOffset = ToV3(endpoint->position) - centroid;
                    const V3 pointWorld = bodyPosition + Rotate(rotation, localOffset);
                    const V3 deltaToAnchor = ToV3(spring.anchor) - pointWorld;
                    const float length = Length(deltaToAnchor);
                    if (length < 1.0e-5f) continue;
                    const V3 direction = deltaToAnchor * (1.0f / length);
                    const V3 lever = pointWorld - bodyPosition;
                    const V3 pointVelocity = linearVelocity + Cross(omega, lever);
                    const float stretch = length - spring.restLength;
                    const float radialVelocity = Dot(pointVelocity, direction);
                    const float magnitude = spring.stiffness * stretch
                        + spring.damping * radialVelocity;
                    const V3 force = direction * magnitude;
                    (void)world.AddBodyForceAtPoint3D(bodyHandle,
                        force.x, force.y, force.z, pointWorld.x, pointWorld.y, pointWorld.z);
                }
            }
        }
        world.Step(delta);
        time += delta;
        UpdatePoseAndError();
    }
};

Blueprint3DPhysics::Blueprint3DPhysics() = default;
Blueprint3DPhysics::~Blueprint3DPhysics()
{
    Shutdown();
}

bool Blueprint3DPhysics::Initialize(std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    impl_->initialized = true;
    return true;
}

void Blueprint3DPhysics::Shutdown()
{
    if (impl_ != nullptr)
    {
        impl_->ShutdownWorld();
        impl_->initialized = false;
    }
}

void Blueprint3DPhysics::Clear()
{
    if (impl_ != nullptr)
    {
        impl_->ShutdownWorld();
        impl_->solid = {};
        impl_->mechanism = {};
        impl_->mesh = {};
        impl_->pose = {};
        impl_->lastError.clear();
        impl_->time = 0.0f;
        impl_->maxConstraintError = 0.0f;
    }
}

bool Blueprint3DPhysics::IsInitialized() const
{
    return impl_ != nullptr && impl_->initialized;
}

bool Blueprint3DPhysics::IsReady() const
{
    return impl_ != nullptr && impl_->ready;
}

bool Blueprint3DPhysics::HasBody() const
{
    return impl_ != nullptr && impl_->ready && impl_->hasBody;
}

const std::string& Blueprint3DPhysics::GetLastError() const
{
    static const std::string empty;
    return impl_ != nullptr ? impl_->lastError : empty;
}

bool Blueprint3DPhysics::Rebuild(const BlueprintSolid3D& solid,
    const Blueprint3DMechanism& mechanism, std::string* errorMessage)
{
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    if (!impl_->initialized) impl_->initialized = true;
    return impl_->Rebuild(solid, mechanism, errorMessage);
}

bool Blueprint3DPhysics::Reset(std::string* errorMessage)
{
    if (impl_ == nullptr || !impl_->initialized || impl_->solid.topXY.empty())
    {
        if (errorMessage != nullptr) *errorMessage = "尚未重建过三维蓝图求解";
        return false;
    }
    return impl_->Rebuild(impl_->solid, impl_->mechanism, errorMessage);
}

void Blueprint3DPhysics::SetRunning(const bool running)
{
    if (impl_ == nullptr) return;
    impl_->running = running && impl_->ready;
}

bool Blueprint3DPhysics::IsRunning() const
{
    return impl_ != nullptr && impl_->running;
}

void Blueprint3DPhysics::Advance(const double frameDeltaSeconds)
{
    if (impl_ == nullptr || !impl_->ready || !impl_->running) return;
    if (!std::isfinite(frameDeltaSeconds) || frameDeltaSeconds <= 0.0) return;
    impl_->accumulator += static_cast<float>(std::clamp(frameDeltaSeconds, 0.0, 0.5));
    int steps = 0;
    while (impl_->accumulator >= kFixedDelta && steps < 480)
    {
        impl_->StepFixed(kFixedDelta);
        impl_->accumulator -= kFixedDelta;
        ++steps;
    }
    if (steps >= 480) impl_->accumulator = 0.0f;
}

Blueprint3DPhysicsPose Blueprint3DPhysics::GetPose() const
{
    return impl_ != nullptr ? impl_->pose : Blueprint3DPhysicsPose{};
}

float Blueprint3DPhysics::GetTimeSeconds() const
{
    return impl_ != nullptr ? impl_->time : 0.0f;
}

float Blueprint3DPhysics::GetMaxConstraintError() const
{
    return impl_ != nullptr ? impl_->maxConstraintError : 0.0f;
}

int Blueprint3DPhysics::GetActiveSpringCount() const
{
    return impl_ != nullptr ? static_cast<int>(impl_->activeSprings.size()) : 0;
}

void Blueprint3DPhysics::SetGravityScale(const float scale)
{
    if (impl_ != nullptr) impl_->gravityScale = std::clamp(scale, 0.0f, 4.0f);
}

float Blueprint3DPhysics::GetGravityScale() const
{
    return impl_ != nullptr ? impl_->gravityScale : 1.0f;
}

struct Blueprint3DPhysicsAssembly::Impl
{
    struct BodyRuntime
    {
        int partId = 0;
        BlueprintSolid3D solid;
        Blueprint3DMechanism mechanism;
        BlueprintMesh3D mesh;
        V3 centroid{};
        float mass = 1.0f;
        unsigned int handle = 0;
        bool fixed = false;
        Blueprint3DPhysicsPose pose{};
    };

    struct LinkRuntime
    {
        int id = 0;
        Blueprint3DConnectionKind kind = Blueprint3DConnectionKind::Spring;
        int partA = 0;
        int partB = 0; // 0 = static frame
        BlueprintPoint3D pointA{};
        BlueprintPoint3D pointB{};
        int axis = 2;
        float restLength = 0.0f;
        float stiffness = 0.0f;
        float damping = 0.0f;
    };

    PhysicsWorld world;
    bool initialized = false;
    bool ready = false;
    bool running = false;
    std::vector<Blueprint3DPhysicsBody> storedBodies;
    std::vector<BodyRuntime> bodies;
    std::vector<LinkRuntime> rigidLinks;
    std::vector<LinkRuntime> springs;
    float time = 0.0f;
    float accumulator = 0.0f;
    float gravityScale = 1.0f;
    float maxConstraintError = 0.0f;
    std::string lastError;

    [[nodiscard]] bool Fail(const std::string& message, std::string* errorMessage)
    {
        lastError = message;
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    }

    void ShutdownWorld()
    {
        world.Shutdown();
        ready = false;
        running = false;
        bodies.clear();
        rigidLinks.clear();
        springs.clear();
        time = 0.0f;
        accumulator = 0.0f;
        maxConstraintError = 0.0f;
    }

    [[nodiscard]] BodyRuntime* FindBody(const int partId)
    {
        for (BodyRuntime& body : bodies) if (body.partId == partId) return &body;
        return nullptr;
    }

    [[nodiscard]] const BodyRuntime* FindBody(const int partId) const
    {
        for (const BodyRuntime& body : bodies) if (body.partId == partId) return &body;
        return nullptr;
    }

    [[nodiscard]] static const Blueprint3DEndpoint* FindEndpoint(
        const Blueprint3DPhysicsBody& body, const int endpointId)
    {
        for (const Blueprint3DEndpoint& endpoint : body.mechanism.endpoints)
        {
            if (endpoint.id == endpointId) return &endpoint;
        }
        return nullptr;
    }

    [[nodiscard]] const Blueprint3DPhysicsBody* FindStoredBody(const int partId) const
    {
        for (const Blueprint3DPhysicsBody& body : storedBodies)
        {
            if (body.id == partId) return &body;
        }
        return nullptr;
    }

    void UpdatePosesAndError()
    {
        if (!ready) return;
        for (BodyRuntime& body : bodies)
        {
            float px = 0.0f, py = 0.0f, pz = 0.0f;
            float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
            if (!world.GetBodyPosition(body.handle, px, py, pz)
                || !world.GetBodyRotationQuaternion(body.handle, qx, qy, qz, qw))
            {
                continue;
            }
            body.pose.valid = true;
            body.pose.position = {px, py, pz};
            const Quat q = Normalize({qx, qy, qz, qw});
            body.pose.quaternionX = q.x;
            body.pose.quaternionY = q.y;
            body.pose.quaternionZ = q.z;
            body.pose.quaternionW = q.w;
        }
        float worst = 0.0f;
        for (const LinkRuntime& link : rigidLinks)
        {
            const BodyRuntime* bodyA = FindBody(link.partA);
            if (bodyA == nullptr) continue;
            const V3 a = TransformPoint(bodyA->pose, bodyA->centroid, link.pointA);
            V3 b = ToV3(link.pointB);
            if (link.partB != 0)
            {
                const BodyRuntime* bodyB = FindBody(link.partB);
                if (bodyB == nullptr) continue;
                b = TransformPoint(bodyB->pose, bodyB->centroid, link.pointB);
            }
            const float error = link.kind == Blueprint3DConnectionKind::Hinge
                ? Length(a - b)
                : std::abs(Length(a - b) - link.restLength);
            worst = std::max(worst, error);
        }
        maxConstraintError = worst;
    }

    void PointMotion(const BodyRuntime& body, const BlueprintPoint3D& authoredPoint,
        V3& outPoint, V3& outVelocity) const
    {
        float px = 0.0f, py = 0.0f, pz = 0.0f;
        float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
        float vx = 0.0f, vy = 0.0f, vz = 0.0f;
        float wx = 0.0f, wy = 0.0f, wz = 0.0f;
        (void)world.GetBodyPosition(body.handle, px, py, pz);
        (void)world.GetBodyRotationQuaternion(body.handle, qx, qy, qz, qw);
        (void)world.GetBodyLinearVelocity(body.handle, vx, vy, vz);
        (void)world.GetBodyAngularVelocity(body.handle, wx, wy, wz);
        const V3 bodyPosition{px, py, pz};
        const Quat rotation = Normalize({qx, qy, qz, qw});
        const V3 localOffset = ToV3(authoredPoint) - body.centroid;
        outPoint = bodyPosition + Rotate(rotation, localOffset);
        outVelocity = V3{vx, vy, vz} + Cross(V3{wx, wy, wz}, outPoint - bodyPosition);
    }

    bool Rebuild(const std::vector<Blueprint3DPhysicsBody>& inputs, std::string* errorMessage)
    {
        if (errorMessage != nullptr) errorMessage->clear();
        lastError.clear();
        if (!initialized) return Fail("三维装配物理解算器尚未初始化", errorMessage);
        ShutdownWorld();
        if (inputs.empty() || inputs.size() > 32)
        {
            return Fail("三维装配需要 1..32 个零件", errorMessage);
        }
        storedBodies = inputs;

        PhysicsWorld::Settings settings;
        settings.fixedStepsPerSecond = 480;
        settings.collisionSteps = 1;
        settings.startPaused = false;
        if (!world.Initialize(settings)) return Fail("Jolt 3D 装配世界初始化失败", errorMessage);

        V3 globalLo{1.0e9f, 1.0e9f, 1.0e9f};
        V3 globalHi{-1.0e9f, -1.0e9f, -1.0e9f};
        std::set<int> ids;
        for (const Blueprint3DPhysicsBody& input : storedBodies)
        {
            if (input.id <= 0 || !ids.insert(input.id).second)
            {
                ShutdownWorld();
                return Fail("三维装配包含非正或重复的零件 ID", errorMessage);
            }
            BodyRuntime body;
            body.partId = input.id;
            body.solid = input.solid;
            body.mechanism = input.mechanism;
            body.fixed = input.mechanism.fixed;
            body.mass = input.solid.mass;
            std::string meshError;
            const auto meshResult = BuildExtrudedBlueprintMesh(body.solid, &meshError);
            if (!meshResult)
            {
                ShutdownWorld();
                return Fail("零件 #" + std::to_string(body.partId) + " 网格无效：" + meshError,
                    errorMessage);
            }
            body.mesh = *meshResult;
            body.centroid = ToV3(body.mesh.centroid);
            if (!(body.mass > 0.0f) || !std::isfinite(body.mass))
            {
                ShutdownWorld();
                return Fail("零件 #" + std::to_string(body.partId) + " 质量无效", errorMessage);
            }
            if (body.mechanism.boxes.empty())
            {
                ShutdownWorld();
                return Fail("零件 #" + std::to_string(body.partId)
                    + " 没有碰撞箱，无法参与 Jolt 装配", errorMessage);
            }
            std::vector<PhysicsWorld::LocalCollisionBox3D> localBoxes;
            for (const BlueprintCollisionBox3D& box : body.mechanism.boxes)
            {
                std::string boxError;
                if (!ValidateBlueprintCollisionBox3D(box, &boxError))
                {
                    ShutdownWorld();
                    return Fail("零件 #" + std::to_string(body.partId) + " 碰撞箱无效：" + boxError,
                        errorMessage);
                }
                localBoxes.push_back({
                    box.center.x - body.centroid.x, box.center.y - body.centroid.y,
                    box.center.z - body.centroid.z,
                    box.halfExtents.x, box.halfExtents.y, box.halfExtents.z,
                    box.eulerRadians.x, box.eulerRadians.y, box.eulerRadians.z});
            }
            if (!world.CreateCompoundBoxBody3D(body.centroid.x, body.centroid.y, body.centroid.z,
                    localBoxes, body.mass, body.fixed, body.handle,
                    PhysicsWorld::CollisionGroup::Design))
            {
                ShutdownWorld();
                return Fail("零件 #" + std::to_string(body.partId) + " 的三维复合刚体创建失败",
                    errorMessage);
            }
            body.pose.valid = true;
            body.pose.position = ToPoint(body.centroid);
            for (const std::array<int, 3>& triangle : body.mesh.triangles)
            {
                for (const int vertexIndex : triangle)
                {
                    const V3 p = ToV3(body.mesh.vertices[static_cast<std::size_t>(vertexIndex)]);
                    const V3 world = TransformPoint(body.pose, body.centroid, ToPoint(p));
                    globalLo.x = std::min(globalLo.x, world.x);
                    globalLo.y = std::min(globalLo.y, world.y);
                    globalLo.z = std::min(globalLo.z, world.z);
                    globalHi.x = std::max(globalHi.x, world.x);
                    globalHi.y = std::max(globalHi.y, world.y);
                    globalHi.z = std::max(globalHi.z, world.z);
                }
            }
            bodies.push_back(std::move(body));
        }

        // One static floor under every body, large enough for the whole assembly.
        const float floorTopZ = globalLo.z - kFloorDrop;
        const float halfFloorX = std::max(kFloorHalfExtent,
            (globalHi.x - globalLo.x) * 0.5f + 0.35f);
        const float halfFloorY = std::max(kFloorHalfExtent,
            (globalHi.y - globalLo.y) * 0.5f + 0.35f);
        unsigned int floorHandle = 0;
        if (!world.CreateBoxBody3D((globalLo.x + globalHi.x) * 0.5f,
                (globalLo.y + globalHi.y) * 0.5f, floorTopZ - kFloorHalfThickness,
                halfFloorX, halfFloorY, kFloorHalfThickness,
                0.0f, 0.0f, 0.0f, 1.0f, 1.0f, true, floorHandle))
        {
            ShutdownWorld();
            return Fail("Jolt 无法创建三维装配地面", errorMessage);
        }

        for (const Blueprint3DPhysicsBody& input : storedBodies)
        {
            BodyRuntime* owner = FindBody(input.id);
            if (owner == nullptr) continue;
            for (const Blueprint3DConnection& connection : owner->mechanism.connections)
            {
                if (!connection.enabled) continue;
                const Blueprint3DEndpoint* endpointA = FindEndpoint(input, connection.endpointId);
                if (endpointA == nullptr)
                {
                    ShutdownWorld();
                    return Fail("零件 #" + std::to_string(input.id) + " 的连接 #"
                        + std::to_string(connection.id) + " 引用了不存在的端点", errorMessage);
                }
                if (!Finite(endpointA->position) || !Finite(connection.anchor))
                {
                    ShutdownWorld();
                    return Fail("装配连接包含非有限坐标", errorMessage);
                }
                LinkRuntime link;
                link.id = connection.id;
                link.kind = connection.kind;
                link.partA = input.id;
                link.pointA = endpointA->position;
                link.partB = connection.targetPartId;
                link.axis = connection.axis;
                link.stiffness = connection.stiffness;
                link.damping = connection.damping;
                BodyRuntime* targetBody = nullptr;
                if (link.partB == 0)
                {
                    link.pointB = link.kind == Blueprint3DConnectionKind::Hinge
                        ? endpointA->position : connection.anchor;
                }
                else
                {
                    if (link.partB == input.id)
                    {
                        ShutdownWorld();
                        return Fail("连接 #" + std::to_string(connection.id)
                            + " 不能把零件连接到自身", errorMessage);
                    }
                    const Blueprint3DPhysicsBody* targetInput = FindStoredBody(link.partB);
                    targetBody = FindBody(link.partB);
                    const Blueprint3DEndpoint* endpointB = targetInput != nullptr
                        ? FindEndpoint(*targetInput, connection.targetEndpointId) : nullptr;
                    if (targetBody == nullptr || endpointB == nullptr)
                    {
                        ShutdownWorld();
                        return Fail("连接 #" + std::to_string(connection.id)
                            + " 的目标零件/端点不存在", errorMessage);
                    }
                    link.pointB = endpointB->position;
                    if (link.kind == Blueprint3DConnectionKind::Hinge
                        && Length(ToV3(link.pointA) - ToV3(link.pointB)) > 0.015f)
                    {
                        ShutdownWorld();
                        return Fail("铰链 #" + std::to_string(connection.id)
                            + " 两端点必须位于同一世界位置", errorMessage);
                    }
                }

                const float initialLength = Length(ToV3(link.pointB) - ToV3(link.pointA));
                if (link.kind == Blueprint3DConnectionKind::Hinge)
                {
                    link.restLength = 0.0f;
                }
                else if (connection.restLength > 0.002f && std::isfinite(connection.restLength))
                {
                    link.restLength = connection.restLength;
                }
                else if (link.kind == Blueprint3DConnectionKind::RigidLink && initialLength > 0.002f)
                {
                    link.restLength = initialLength;
                }
                else
                {
                    ShutdownWorld();
                    return Fail("连接 #" + std::to_string(connection.id)
                        + " 的长度/弹簧参数无效", errorMessage);
                }
                if (link.kind == Blueprint3DConnectionKind::Spring
                    && (link.stiffness < 0.0f || link.damping < 0.0f))
                {
                    ShutdownWorld();
                    return Fail("弹簧 #" + std::to_string(connection.id) + " 的 k/c 参数无效",
                        errorMessage);
                }

                const bool bothStatic = owner->fixed && (targetBody == nullptr || targetBody->fixed);
                if (link.kind == Blueprint3DConnectionKind::Spring)
                {
                    springs.push_back(link);
                    continue;
                }
                if (!bothStatic)
                {
                    bool created = false;
                    if (link.kind == Blueprint3DConnectionKind::Hinge)
                    {
                        V3 axis{0.0f, 0.0f, 1.0f};
                        if (link.axis == 0) axis = {1.0f, 0.0f, 0.0f};
                        else if (link.axis == 1) axis = {0.0f, 1.0f, 0.0f};
                        created = world.CreateHingeJoint3D(owner->handle,
                            link.pointA.x, link.pointA.y, link.pointA.z,
                            targetBody == nullptr ? 0 : targetBody->handle,
                            link.pointB.x, link.pointB.y, link.pointB.z,
                            axis.x, axis.y, axis.z);
                    }
                    else
                    {
                        created = world.CreateDistanceLink3D(owner->handle,
                            link.pointA.x, link.pointA.y, link.pointA.z,
                            targetBody == nullptr ? 0 : targetBody->handle,
                            link.pointB.x, link.pointB.y, link.pointB.z, link.restLength);
                    }
                    if (!created)
                    {
                        ShutdownWorld();
                        return Fail("连接 #" + std::to_string(connection.id)
                            + " 无法在 Jolt 世界中创建", errorMessage);
                    }
                }
                rigidLinks.push_back(link);
            }
        }
        ready = true;
        running = false;
        return true;
    }

    void StepFixed(const float delta)
    {
        for (BodyRuntime& body : bodies)
        {
            if (body.fixed) continue;
            world.AddBodyForce3D(body.handle, 0.0f, 0.0f,
                body.mass * body.mechanism.gravityAcceleration * gravityScale);
        }
        for (const LinkRuntime& spring : springs)
        {
            BodyRuntime* bodyA = FindBody(spring.partA);
            if (bodyA == nullptr || bodyA->fixed) continue;
            V3 pointA{}, velA{};
            PointMotion(*bodyA, spring.pointA, pointA, velA);
            V3 pointB = ToV3(spring.pointB);
            V3 velB{};
            BodyRuntime* bodyB = nullptr;
            if (spring.partB != 0)
            {
                bodyB = FindBody(spring.partB);
                if (bodyB == nullptr) continue;
                PointMotion(*bodyB, spring.pointB, pointB, velB);
            }
            const V3 deltaAB = pointB - pointA;
            const float length = Length(deltaAB);
            if (length < 1.0e-5f) continue;
            const V3 direction = deltaAB * (1.0f / length);
            const float stretchRate = Dot(velB - velA, direction);
            const float magnitude = spring.stiffness * (length - spring.restLength)
                + spring.damping * stretchRate;
            const V3 forceA = direction * magnitude;
            (void)world.AddBodyForceAtPoint3D(bodyA->handle,
                forceA.x, forceA.y, forceA.z, pointA.x, pointA.y, pointA.z);
            if (bodyB != nullptr && !bodyB->fixed)
            {
                (void)world.AddBodyForceAtPoint3D(bodyB->handle,
                    -forceA.x, -forceA.y, -forceA.z, pointB.x, pointB.y, pointB.z);
            }
        }
        world.Step(delta);
        time += delta;
        UpdatePosesAndError();
    }
};

Blueprint3DPhysicsAssembly::Blueprint3DPhysicsAssembly() = default;
Blueprint3DPhysicsAssembly::~Blueprint3DPhysicsAssembly()
{
    Shutdown();
}

bool Blueprint3DPhysicsAssembly::Initialize(std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    impl_->initialized = true;
    return true;
}

void Blueprint3DPhysicsAssembly::Shutdown()
{
    if (impl_ != nullptr)
    {
        impl_->ShutdownWorld();
        impl_->initialized = false;
    }
}

bool Blueprint3DPhysicsAssembly::IsInitialized() const
{
    return impl_ != nullptr && impl_->initialized;
}

bool Blueprint3DPhysicsAssembly::IsReady() const
{
    return impl_ != nullptr && impl_->ready;
}

const std::string& Blueprint3DPhysicsAssembly::GetLastError() const
{
    static const std::string empty;
    return impl_ != nullptr ? impl_->lastError : empty;
}

bool Blueprint3DPhysicsAssembly::Rebuild(const std::vector<Blueprint3DPhysicsBody>& bodies,
    std::string* errorMessage)
{
    if (impl_ == nullptr) impl_ = std::make_unique<Impl>();
    if (!impl_->initialized) impl_->initialized = true;
    return impl_->Rebuild(bodies, errorMessage);
}

bool Blueprint3DPhysicsAssembly::Reset(std::string* errorMessage)
{
    if (impl_ == nullptr || impl_->storedBodies.empty())
    {
        if (errorMessage != nullptr) *errorMessage = "尚未重建过三维装配";
        return false;
    }
    return impl_->Rebuild(impl_->storedBodies, errorMessage);
}

void Blueprint3DPhysicsAssembly::SetRunning(const bool running)
{
    if (impl_ != nullptr) impl_->running = running && impl_->ready;
}

bool Blueprint3DPhysicsAssembly::IsRunning() const
{
    return impl_ != nullptr && impl_->running;
}

void Blueprint3DPhysicsAssembly::Advance(const double frameDeltaSeconds)
{
    if (impl_ == nullptr || !impl_->ready || !impl_->running) return;
    if (!std::isfinite(frameDeltaSeconds) || frameDeltaSeconds <= 0.0) return;
    impl_->accumulator += static_cast<float>(std::clamp(frameDeltaSeconds, 0.0, 0.5));
    int steps = 0;
    while (impl_->accumulator >= kFixedDelta && steps < 480)
    {
        impl_->StepFixed(kFixedDelta);
        impl_->accumulator -= kFixedDelta;
        ++steps;
    }
    if (steps >= 480) impl_->accumulator = 0.0f;
}

Blueprint3DPhysicsPose Blueprint3DPhysicsAssembly::GetPoseForPart(const int partId) const
{
    if (impl_ != nullptr)
    {
        for (const Impl::BodyRuntime& body : impl_->bodies)
        {
            if (body.partId == partId) return body.pose;
        }
    }
    return {};
}

int Blueprint3DPhysicsAssembly::GetBodyCount() const
{
    return impl_ != nullptr ? static_cast<int>(impl_->bodies.size()) : 0;
}

float Blueprint3DPhysicsAssembly::GetTimeSeconds() const
{
    return impl_ != nullptr ? impl_->time : 0.0f;
}

float Blueprint3DPhysicsAssembly::GetMaxConstraintError() const
{
    return impl_ != nullptr ? impl_->maxConstraintError : 0.0f;
}

int Blueprint3DPhysicsAssembly::GetActiveSpringCount() const
{
    return impl_ != nullptr ? static_cast<int>(impl_->springs.size()) : 0;
}

void Blueprint3DPhysicsAssembly::SetGravityScale(const float scale)
{
    if (impl_ != nullptr) impl_->gravityScale = std::clamp(scale, 0.0f, 4.0f);
}

float Blueprint3DPhysicsAssembly::GetGravityScale() const
{
    return impl_ != nullptr ? impl_->gravityScale : 1.0f;
}

std::string SerializeBlueprint3DMechanism(
    const BlueprintSolid3D& solid, const Blueprint3DMechanism& mechanism)
{
    const std::string solidText = SerializeBlueprintSolid3D(solid);
    const std::size_t firstNewline = solidText.find('\n');
    std::ostringstream out;
    out << std::setprecision(9);
    if (firstNewline == std::string::npos)
    {
        return solidText;
    }
    out << "GUNFORGE_SOLID3D 2" << solidText.substr(firstNewline);
    out << "fixed " << (mechanism.fixed ? 1 : 0) << '\n';
    out << "gravity " << mechanism.gravityAcceleration << '\n';
    out << "boxes " << mechanism.boxes.size() << '\n';
    for (const BlueprintCollisionBox3D& box : mechanism.boxes)
    {
        out << box.id << ' ' << box.center.x << ' ' << box.center.y << ' ' << box.center.z
            << ' ' << box.halfExtents.x << ' ' << box.halfExtents.y << ' ' << box.halfExtents.z
            << ' ' << box.eulerRadians.x << ' ' << box.eulerRadians.y
            << ' ' << box.eulerRadians.z << '\n';
    }
    out << "endpoints " << mechanism.endpoints.size() << '\n';
    for (const Blueprint3DEndpoint& endpoint : mechanism.endpoints)
    {
        out << endpoint.id << ' ' << endpoint.position.x << ' ' << endpoint.position.y
            << ' ' << endpoint.position.z << '\n';
    }
    out << "connections " << mechanism.connections.size() << '\n';
    for (const Blueprint3DConnection& connection : mechanism.connections)
    {
        out << connection.id << ' ' << static_cast<int>(connection.kind) << ' '
            << connection.endpointId << ' ' << connection.anchor.x << ' '
            << connection.anchor.y << ' ' << connection.anchor.z << ' '
            << connection.axis << ' ' << connection.restLength << ' '
            << connection.stiffness << ' ' << connection.damping << ' '
            << (connection.enabled ? 1 : 0) << ' '
            << connection.targetPartId << ' ' << connection.targetEndpointId << '\n';
    }
    return out.str();
}

bool ParseBlueprint3DMechanism(const std::string& text, BlueprintSolid3D& outSolid,
    Blueprint3DMechanism& outMechanism, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    const auto fail = [&](const std::string& message) {
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    };
    std::istringstream header(text);
    std::string magic;
    int version = 0;
    if (!(header >> magic >> version) || magic != "GUNFORGE_SOLID3D")
    {
        return fail("不是有效的三维蓝图文件（需要 GUNFORGE_SOLID3D）");
    }
    if (version == 1)
    {
        BlueprintSolid3D solid;
        if (!ParseBlueprintSolid3D(text, solid, errorMessage)) return false;
        Blueprint3DMechanism mechanism;
        const auto mesh = BuildExtrudedBlueprintMesh(solid, errorMessage);
        if (!mesh) return false;
        mechanism.boxes.push_back(BoundsBoxFromMesh(*mesh));
        outSolid = std::move(solid);
        outMechanism = std::move(mechanism);
        return true;
    }
    if (version != 2)
    {
        return fail("不支持的三维蓝图版本（需要 1 或 2）");
    }
    const std::size_t headerNewline = text.find('\n');
    const std::size_t extrasMarker = text.find("\nfixed ");
    if (headerNewline == std::string::npos || extrasMarker == std::string::npos)
    {
        return fail("版本 2 三维蓝图缺少物理设计数据段");
    }
    const std::string solidText = "GUNFORGE_SOLID3D 1"
        + text.substr(headerNewline, extrasMarker - headerNewline);
    BlueprintSolid3D solid;
    if (!ParseBlueprintSolid3D(solidText, solid, errorMessage)) return false;

    Blueprint3DMechanism mechanism;
    std::istringstream in(text.substr(extrasMarker + 1));
    std::string keyword;
    int fixedValue = 0;
    if (!(in >> keyword >> fixedValue) || keyword != "fixed" || (fixedValue != 0 && fixedValue != 1))
    {
        return fail("三维蓝图 fixed 字段无效");
    }
    mechanism.fixed = fixedValue != 0;
    float gravity = 0.0f;
    if (!(in >> keyword >> gravity) || keyword != "gravity" || !std::isfinite(gravity))
    {
        return fail("三维蓝图 gravity 字段无效");
    }
    mechanism.gravityAcceleration = std::clamp(gravity, -30.0f, 10.0f);

    std::size_t count = 0;
    if (!(in >> keyword >> count) || keyword != "boxes" || count > 256)
    {
        return fail("三维蓝图 boxes 段无效（最多 256 个）");
    }
    std::set<int> ids;
    for (std::size_t i = 0; i < count; ++i)
    {
        BlueprintCollisionBox3D box;
        if (!(in >> box.id >> box.center.x >> box.center.y >> box.center.z
                >> box.halfExtents.x >> box.halfExtents.y >> box.halfExtents.z
                >> box.eulerRadians.x >> box.eulerRadians.y >> box.eulerRadians.z)
            || !Finite(box.center) || !Finite(box.halfExtents) || !Finite(box.eulerRadians))
        {
            return fail("三维蓝图碰撞箱数据不完整或非有限");
        }
        std::string boxError;
        if (box.id <= 0 || !ids.insert(box.id).second
            || !ValidateBlueprintCollisionBox3D(box, &boxError))
        {
            return fail("三维蓝图碰撞箱无效：" + (boxError.empty() ? "重复或非正 ID" : boxError));
        }
        mechanism.boxes.push_back(box);
    }

    ids.clear();
    if (!(in >> keyword >> count) || keyword != "endpoints" || count > 256)
    {
        return fail("三维蓝图 endpoints 段无效（最多 256 个）");
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        Blueprint3DEndpoint endpoint;
        if (!(in >> endpoint.id >> endpoint.position.x >> endpoint.position.y >> endpoint.position.z)
            || !Finite(endpoint.position) || endpoint.id <= 0 || !ids.insert(endpoint.id).second)
        {
            return fail("三维蓝图端点数据无效、重复或非有限");
        }
        mechanism.endpoints.push_back(endpoint);
    }
    const std::set<int> endpointIds = ids;

    ids.clear();
    if (!(in >> keyword >> count) || keyword != "connections" || count > 256)
    {
        return fail("三维蓝图 connections 段无效（最多 256 个）");
    }
    std::string connectionTail;
    std::getline(in, connectionTail);
    for (std::size_t i = 0; i < count; ++i)
    {
        Blueprint3DConnection connection;
        int kind = 0;
        int enabled = 1;
        std::string line;
        do
        {
            if (!std::getline(in, line)) return fail("三维蓝图连接数据不完整");
        } while (line.empty());
        std::istringstream row(line);
        if (!(row >> connection.id >> kind >> connection.endpointId
                >> connection.anchor.x >> connection.anchor.y >> connection.anchor.z
                >> connection.axis >> connection.restLength >> connection.stiffness
                >> connection.damping >> enabled))
        {
            return fail("三维蓝图连接数据不完整");
        }
        int targetPartId = 0;
        int targetEndpointId = 0;
        (void)(row >> targetPartId >> targetEndpointId);
        std::string extraRow;
        if (row >> extraRow) return fail("三维蓝图连接行包含多余字段");
        if (connection.id <= 0 || !ids.insert(connection.id).second
            || kind < 0 || kind > 2 || (enabled != 0 && enabled != 1)
            || endpointIds.find(connection.endpointId) == endpointIds.end()
            || connection.axis < 0 || connection.axis > 2
            || !Finite(connection.anchor) || !std::isfinite(connection.restLength)
            || !std::isfinite(connection.stiffness) || !std::isfinite(connection.damping)
            || connection.restLength < 0.0f || connection.stiffness < 0.0f
            || connection.damping < 0.0f)
        {
            return fail("三维蓝图连接参数无效（端点/类型/轴/锚点/弹簧参数）");
        }
        if (targetPartId < 0 || targetEndpointId < 0
            || (targetPartId != 0 && targetEndpointId <= 0))
        {
            return fail("三维蓝图跨零件连接的目标零件/端点无效");
        }
        connection.kind = static_cast<Blueprint3DConnectionKind>(kind);
        connection.enabled = enabled != 0;
        connection.targetPartId = targetPartId;
        connection.targetEndpointId = targetEndpointId;
        if (connection.kind != Blueprint3DConnectionKind::Hinge
            && connection.restLength <= 0.002f)
        {
            return fail("三维蓝图刚性杆/弹簧的自然长度必须大于 0.002 m");
        }
        mechanism.connections.push_back(connection);
    }
    std::string extra;
    if (in >> extra) return fail("三维蓝图文件末尾包含多余数据");
    outSolid = std::move(solid);
    outMechanism = std::move(mechanism);
    return true;
}

bool SaveBlueprint3DMechanismFile(const BlueprintSolid3D& solid,
    const Blueprint3DMechanism& mechanism, const std::filesystem::path& path,
    std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (path.empty())
    {
        if (errorMessage != nullptr) *errorMessage = "三维蓝图文件路径为空";
        return false;
    }
    std::error_code directoryError;
    if (path.has_parent_path())
    {
        std::filesystem::create_directories(path.parent_path(), directoryError);
    }
    if (directoryError)
    {
        if (errorMessage != nullptr) *errorMessage = "无法创建三维蓝图目录：" + directoryError.message();
        return false;
    }
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "无法打开三维蓝图文件写入：" + path.string();
        return false;
    }
    const std::string text = SerializeBlueprint3DMechanism(solid, mechanism);
    file.write(text.data(), static_cast<std::streamsize>(text.size()));
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "写入三维蓝图文件失败：" + path.string();
        return false;
    }
    return true;
}

bool LoadBlueprint3DMechanismFile(BlueprintSolid3D& outSolid,
    Blueprint3DMechanism& outMechanism, const std::filesystem::path& path,
    std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "找不到或无法打开三维蓝图文件：" + path.string();
        return false;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return ParseBlueprint3DMechanism(buffer.str(), outSolid, outMechanism, errorMessage);
}

std::vector<BlueprintCollisionBox3D> DecomposeExtrudedBlueprintCollisionBoxes(
    const BlueprintSolid3D& solid, const float requestedCellSize, const int maxBoxes,
    float* outActualCellSize)
{
    if (outActualCellSize != nullptr) *outActualCellSize = requestedCellSize;
    if (solid.topXY.size() < 3) return {};
    std::string meshError;
    const auto mesh = BuildExtrudedBlueprintMesh(solid, &meshError);
    if (!mesh) return {};
    float minX = std::numeric_limits<float>::max();
    float maxX = -std::numeric_limits<float>::max();
    float minY = std::numeric_limits<float>::max();
    float maxY = -std::numeric_limits<float>::max();
    for (const BlueprintPoint3D& point : solid.topXY)
    {
        minX = std::min(minX, point.x); maxX = std::max(maxX, point.x);
        minY = std::min(minY, point.y); maxY = std::max(maxY, point.y);
    }
    if (maxX - minX < 0.001f || maxY - minY < 0.001f) return {};
    float minZ = std::numeric_limits<float>::max();
    float maxZ = -std::numeric_limits<float>::max();
    for (const BlueprintPoint3D& point : mesh->vertices)
    {
        minZ = std::min(minZ, point.z); maxZ = std::max(maxZ, point.z);
    }
    if (maxZ - minZ < 0.001f) return {};
    auto pointInsidePolygon = [&solid](const float x, const float y) {
        bool inside = false;
        const std::size_t count = solid.topXY.size();
        for (std::size_t i = 0, j = count - 1; i < count; j = i++)
        {
            const BlueprintPoint3D& a = solid.topXY[j];
            const BlueprintPoint3D& b = solid.topXY[i];
            const bool crosses = (a.y > y) != (b.y > y);
            if (crosses)
            {
                const float intersectionX = a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y);
                if (x < intersectionX) inside = !inside;
            }
        }
        return inside;
    };

    float cell = std::clamp(requestedCellSize, 0.004f, 0.060f);
    const int boxLimit = std::clamp(maxBoxes, 1, 256);
    std::vector<BlueprintCollisionBox3D> best;
    float usedCell = cell;
    for (int attempt = 0; attempt < 9; ++attempt)
    {
        const int nx = std::clamp(static_cast<int>(std::ceil((maxX - minX) / cell)), 2, 64);
        const int ny = std::clamp(static_cast<int>(std::ceil((maxY - minY) / cell)), 2, 64);
        const float cellWidth = (maxX - minX) / static_cast<float>(nx);
        const float cellHeight = (maxY - minY) / static_cast<float>(ny);
        std::vector<unsigned char> filled(static_cast<std::size_t>(nx * ny), 0);
        std::vector<unsigned char> visited(static_cast<std::size_t>(nx * ny), 0);
        int filledCount = 0;
        for (int iy = 0; iy < ny; ++iy)
        {
            for (int ix = 0; ix < nx; ++ix)
            {
                const float cx = minX + (static_cast<float>(ix) + 0.5f) * cellWidth;
                const float cy = minY + (static_cast<float>(iy) + 0.5f) * cellHeight;
                if (pointInsidePolygon(cx, cy))
                {
                    filled[static_cast<std::size_t>(iy * nx + ix)] = 1;
                    ++filledCount;
                }
            }
        }
        if (filledCount == 0)
        {
            if (cell > 0.005f) { cell *= 0.70f; continue; }
            break;
        }
        const auto indexAt = [nx](const int x, const int y) {
            return static_cast<std::size_t>(y * nx + x);
        };
        std::vector<BlueprintCollisionBox3D> boxes;
        bool tooMany = false;
        for (int iy = 0; iy < ny && !tooMany; ++iy)
        {
            for (int ix = 0; ix < nx && !tooMany; ++ix)
            {
                if (!filled[indexAt(ix, iy)] || visited[indexAt(ix, iy)]) continue;
                int width = 0;
                while (ix + width < nx && filled[indexAt(ix + width, iy)]
                    && !visited[indexAt(ix + width, iy)])
                {
                    ++width;
                }
                int height = 1;
                while (iy + height < ny)
                {
                    bool rowAvailable = true;
                    for (int x = ix; x < ix + width; ++x)
                    {
                        if (!filled[indexAt(x, iy + height)]
                            || visited[indexAt(x, iy + height)])
                        {
                            rowAvailable = false;
                            break;
                        }
                    }
                    if (!rowAvailable) break;
                    ++height;
                }
                for (int y = iy; y < iy + height; ++y)
                {
                    for (int x = ix; x < ix + width; ++x) visited[indexAt(x, y)] = 1;
                }
                BlueprintCollisionBox3D box;
                box.id = static_cast<int>(boxes.size()) + 1;
                box.center = {
                    minX + (static_cast<float>(ix) + static_cast<float>(width) * 0.5f) * cellWidth,
                    minY + (static_cast<float>(iy) + static_cast<float>(height) * 0.5f) * cellHeight,
                    (minZ + maxZ) * 0.5f};
                box.halfExtents = {
                    static_cast<float>(width) * cellWidth * 0.5f,
                    static_cast<float>(height) * cellHeight * 0.5f,
                    (maxZ - minZ) * 0.5f};
                boxes.push_back(box);
                if (static_cast<int>(boxes.size()) > boxLimit)
                {
                    tooMany = true;
                    break;
                }
            }
        }
        if (!tooMany && !boxes.empty())
        {
            best = std::move(boxes);
            usedCell = (cellWidth + cellHeight) * 0.5f;
            break;
        }
        cell *= 1.30f;
        if (cell > 0.12f) break;
    }
    if (best.empty())
    {
        BlueprintCollisionBox3D fallback;
        fallback.id = 1;
        fallback.center = {(minX + maxX) * 0.5f, (minY + maxY) * 0.5f, (minZ + maxZ) * 0.5f};
        fallback.halfExtents = {
            (maxX - minX) * 0.5f, (maxY - minY) * 0.5f, (maxZ - minZ) * 0.5f};
        best.push_back(fallback);
    }
    if (outActualCellSize != nullptr) *outActualCellSize = usedCell;
    return best;
}

std::string SerializeBlueprint3DWorkbenchDocument(const Blueprint3DWorkbenchDocument& document)
{
    std::ostringstream out;
    out << "GUNFORGE_SOLID3D 3\n";
    out << "active " << document.activePartId << '\n';
    out << "parts " << document.parts.size() << '\n';
    for (const Blueprint3DPhysicsBody& body : document.parts)
    {
        out << "BEGIN_PART " << body.id << '\n';
        out << SerializeBlueprint3DMechanism(body.solid, body.mechanism);
        out << "END_PART\n";
    }
    return out.str();
}

bool ParseBlueprint3DWorkbenchDocument(const std::string& text,
    Blueprint3DWorkbenchDocument& outDocument, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    const auto fail = [&](const std::string& message) {
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    };
    std::istringstream header(text);
    std::string magic;
    int version = 0;
    if (!(header >> magic >> version) || magic != "GUNFORGE_SOLID3D")
    {
        return fail("不是有效的三维蓝图文件（需要 GUNFORGE_SOLID3D）");
    }
    if (version == 1 || version == 2)
    {
        BlueprintSolid3D solid;
        Blueprint3DMechanism mechanism;
        if (!ParseBlueprint3DMechanism(text, solid, mechanism, errorMessage)) return false;
        if (solid.id <= 0) solid.id = 1;
        Blueprint3DWorkbenchDocument document;
        document.activePartId = solid.id;
        document.parts.push_back({solid.id, solid, mechanism});
        outDocument = std::move(document);
        return true;
    }
    if (version != 3) return fail("不支持的三维蓝图版本（需要 1、2 或 3）");

    std::vector<std::string> lines;
    std::string line;
    std::getline(header, line); // rest of header line
    while (std::getline(header, line))
    {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        lines.push_back(line);
    }
    std::size_t cursor = 0;
    const auto nextNonEmpty = [&](std::string& output) {
        while (cursor < lines.size())
        {
            output = lines[cursor++];
            if (!output.empty()) return true;
        }
        return false;
    };
    std::string activeLine;
    if (!nextNonEmpty(activeLine)) return fail("三维装配文件缺少 active 字段");
    int activePartId = 0;
    {
        std::istringstream activeStream(activeLine);
        std::string keyword;
        if (!(activeStream >> keyword >> activePartId) || keyword != "active")
        {
            return fail("三维装配文件 active 字段无效");
        }
    }
    std::string partsLine;
    if (!nextNonEmpty(partsLine)) return fail("三维装配文件缺少 parts 字段");
    int partCount = 0;
    {
        std::istringstream partsStream(partsLine);
        std::string keyword;
        if (!(partsStream >> keyword >> partCount) || keyword != "parts"
            || partCount < 1 || partCount > 32)
        {
            return fail("三维装配文件 parts 数量无效（需要 1..32）");
        }
    }
    Blueprint3DWorkbenchDocument document;
    document.activePartId = activePartId;
    std::set<int> partIds;
    for (int index = 0; index < partCount; ++index)
    {
        std::string beginLine;
        if (!nextNonEmpty(beginLine)) return fail("三维装配文件提前结束（缺少 BEGIN_PART）");
        int partId = 0;
        {
            std::istringstream beginStream(beginLine);
            std::string keyword;
            if (!(beginStream >> keyword >> partId) || keyword != "BEGIN_PART"
                || partId <= 0 || !partIds.insert(partId).second)
            {
                return fail("三维装配文件的 BEGIN_PART 零件 ID 无效或重复");
            }
        }
        std::ostringstream partText;
        bool foundEnd = false;
        while (cursor < lines.size())
        {
            const std::string current = lines[cursor++];
            if (current == "END_PART") { foundEnd = true; break; }
            partText << current << '\n';
        }
        if (!foundEnd) return fail("三维装配文件零件块缺少 END_PART");
        BlueprintSolid3D solid;
        Blueprint3DMechanism mechanism;
        if (!ParseBlueprint3DMechanism(partText.str(), solid, mechanism, errorMessage))
        {
            return false;
        }
        solid.id = partId;
        document.parts.push_back({partId, solid, mechanism});
    }
    std::string trailing;
    if (nextNonEmpty(trailing)) return fail("三维装配文件末尾包含多余数据");
    bool activeFound = false;
    for (const Blueprint3DPhysicsBody& body : document.parts)
    {
        if (body.id == document.activePartId) activeFound = true;
        for (const Blueprint3DConnection& connection : body.mechanism.connections)
        {
            if (connection.targetPartId == 0) continue;
            if (connection.targetPartId == body.id
                || partIds.find(connection.targetPartId) == partIds.end())
            {
                return fail("三维装配连接 #" + std::to_string(connection.id)
                    + " 的目标零件不存在或指向自身");
            }
            bool targetEndpointFound = false;
            for (const Blueprint3DPhysicsBody& target : document.parts)
            {
                if (target.id != connection.targetPartId) continue;
                for (const Blueprint3DEndpoint& endpoint : target.mechanism.endpoints)
                {
                    if (endpoint.id == connection.targetEndpointId) targetEndpointFound = true;
                }
            }
            if (!targetEndpointFound)
            {
                return fail("三维装配连接 #" + std::to_string(connection.id)
                    + " 的目标端点不存在");
            }
        }
    }
    if (!activeFound) return fail("三维装配文件的 active 零件 ID 不存在");
    outDocument = std::move(document);
    return true;
}

bool SaveBlueprint3DWorkbenchDocumentFile(const Blueprint3DWorkbenchDocument& document,
    const std::filesystem::path& path, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    if (path.empty())
    {
        if (errorMessage != nullptr) *errorMessage = "三维装配文件路径为空";
        return false;
    }
    std::error_code directoryError;
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), directoryError);
    if (directoryError)
    {
        if (errorMessage != nullptr) *errorMessage = "无法创建三维装配目录：" + directoryError.message();
        return false;
    }
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "无法打开三维装配文件写入：" + path.string();
        return false;
    }
    const std::string data = SerializeBlueprint3DWorkbenchDocument(document);
    file.write(data.data(), static_cast<std::streamsize>(data.size()));
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "写入三维装配文件失败：" + path.string();
        return false;
    }
    return true;
}

bool LoadBlueprint3DWorkbenchDocumentFile(Blueprint3DWorkbenchDocument& outDocument,
    const std::filesystem::path& path, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        if (errorMessage != nullptr) *errorMessage = "找不到或无法打开三维装配文件：" + path.string();
        return false;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return ParseBlueprint3DWorkbenchDocument(buffer.str(), outDocument, errorMessage);
}

bool BuildPlanarized2DAssembly(const BlueprintSolid3D& solid,
    const Blueprint3DMechanism& mechanism, PaintedPartAssembly& outAssembly,
    int& outPartId, std::map<int, int>& outEndpointIds, std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    outPartId = 0;
    outEndpointIds.clear();
    const auto fail = [&](const std::string& message) {
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    };
    if (!outAssembly.Initialize(errorMessage)) return false;
    outAssembly.Clear();
    outAssembly.SetGravityScale(0.0f);

    float minX = 0.0f, maxX = 0.0f, minY = 0.0f, maxY = 0.0f;
    if (solid.topXY.size() < 3) return fail("三维蓝图缺少上视图轮廓，无法投影二维行为包");
    minX = minY = std::numeric_limits<float>::max();
    maxX = maxY = -std::numeric_limits<float>::max();
    for (const BlueprintPoint3D& p : solid.topXY)
    {
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
    }
    if (maxX - minX < 0.01f || maxY - minY < 0.01f)
    {
        return fail("三维蓝图 XY 包围范围太小，无法投影为二维行为包");
    }
    const int partId = outAssembly.AddPart(
        solid.name.empty() ? "三维投影零件" : solid.name);
    if (partId == 0) return fail("无法在二维投影装配中新建零件");
    int outlineLineCount = 0;
    for (std::size_t edge = 0; edge < solid.topXY.size(); ++edge)
    {
        const BlueprintPoint3D& start = solid.topXY[edge];
        const BlueprintPoint3D& end = solid.topXY[(edge + 1) % solid.topXY.size()];
        if (outAssembly.AddBlueprintLine(partId, start.x, start.y, end.x, end.y) != 0)
        {
            ++outlineLineCount;
        }
    }
    if (outlineLineCount == 0
        && outAssembly.AddBlueprintRectangle(partId, minX, minY, maxX, maxY) == 0)
    {
        return fail("无法为二维投影零件创建蓝图轮廓");
    }
    (void)outAssembly.SetPartMass(partId, std::clamp(solid.mass, 0.05f, 10.0f));
    (void)outAssembly.SetPartFixed(partId, mechanism.fixed);

    if (mechanism.boxes.empty())
    {
        if (outAssembly.AddCollisionBox(partId, (minX + maxX) * 0.5f,
                (minY + maxY) * 0.5f, (maxX - minX) * 0.5f, (maxY - minY) * 0.5f) == 0)
        {
            return fail("无法为二维投影零件创建碰撞箱");
        }
    }
    else
    {
        for (const BlueprintCollisionBox3D& box : mechanism.boxes)
        {
            if (outAssembly.AddCollisionBox(partId, box.center.x, box.center.y,
                    std::max(0.0051f, box.halfExtents.x),
                    std::max(0.0051f, box.halfExtents.y)) == 0)
            {
                return fail("无法把三维碰撞箱投影到二维求解器");
            }
        }
    }

    for (const Blueprint3DEndpoint& endpoint : mechanism.endpoints)
    {
        const int projected = outAssembly.AddEndpoint(
            partId, endpoint.position.x, endpoint.position.y);
        if (projected == 0) return fail("无法把三维端点投影到二维求解器");
        outEndpointIds[endpoint.id] = projected;
    }

    int anchorIndex = 0;
    for (const Blueprint3DConnection& connection : mechanism.connections)
    {
        if (!connection.enabled) continue;
        const auto endpoint = outEndpointIds.find(connection.endpointId);
        if (endpoint == outEndpointIds.end()) continue;
        if (connection.kind == Blueprint3DConnectionKind::Hinge)
        {
            // The planar behavior proxy always uses a Z-axis revolute hinge;
            // the 3D interactive hinge keeps its own X/Y/Z axis.
            if (outAssembly.ConnectHinge(partId, endpoint->second, 0, 0) == 0)
            {
                return fail("无法在二维投影装配中创建机架铰链");
            }
        }
        else if (connection.kind == Blueprint3DConnectionKind::Spring)
        {
            const int anchorPart = outAssembly.AddPart(
                "三维弹簧机架锚点 #" + std::to_string(++anchorIndex));
            if (anchorPart == 0) return fail("无法创建二维投影弹簧锚座");
            const Blueprint3DEndpoint* originalEndpoint = nullptr;
            for (const Blueprint3DEndpoint& endpoint3D : mechanism.endpoints)
            {
                if (endpoint3D.id == connection.endpointId) { originalEndpoint = &endpoint3D; break; }
            }
            if (originalEndpoint == nullptr) return fail("三维弹簧引用了不存在的端点");
            float ax = connection.anchor.x;
            float ay = connection.anchor.y;
            const float centerX = (minX + maxX) * 0.5f;
            const float centerY = (minY + maxY) * 0.5f;
            const bool anchorInsideBody = ax > minX - 0.008f && ax < maxX + 0.008f
                && ay > minY - 0.008f && ay < maxY + 0.008f;
            if (anchorInsideBody)
            {
                // A true 3D spring often sits directly above its endpoint, so
                // its XY projection would be inside the body. The planar
                // behavior proxy moves that anchor outward along the radial
                // lever direction from the body centre, keeping it outside the
                // collision footprint while preserving a usable return lever.
                float dx = originalEndpoint->position.x - centerX;
                float dy = originalEndpoint->position.y - centerY;
                float directionLength = std::hypot(dx, dy);
                if (directionLength < 1.0e-4f) { dx = 1.0f; dy = 0.0f; directionLength = 1.0f; }
                dx /= directionLength; dy /= directionLength;
                const float ddx = connection.anchor.x - originalEndpoint->position.x;
                const float ddy = connection.anchor.y - originalEndpoint->position.y;
                const float ddz = connection.anchor.z - originalEndpoint->position.z;
                float leverLength = std::clamp(std::sqrt(ddx * ddx + ddy * ddy + ddz * ddz),
                    0.08f, 0.60f);
                for (int attempt = 0; attempt < 8; ++attempt)
                {
                    ax = originalEndpoint->position.x + dx * leverLength;
                    ay = originalEndpoint->position.y + dy * leverLength;
                    if (ax <= minX - 0.018f || ax >= maxX + 0.018f
                        || ay <= minY - 0.018f || ay >= maxY + 0.018f)
                    {
                        break;
                    }
                    leverLength *= 1.35f;
                }
            }
            if (outAssembly.AddBlueprintRectangle(anchorPart,
                    ax - 0.02f, ay - 0.02f, ax + 0.02f, ay + 0.02f) == 0
                || outAssembly.AddCollisionBox(anchorPart, ax, ay, 0.02f, 0.02f) == 0)
            {
                return fail("无法创建二维投影弹簧锚座几何");
            }
            (void)outAssembly.SetPartFixed(anchorPart, true);
            const int anchorEndpoint = outAssembly.AddEndpoint(anchorPart, ax, ay);
            if (anchorEndpoint == 0) return fail("无法创建二维投影弹簧锚点端点");
            const float planarDistance = std::hypot(
                originalEndpoint->position.x - ax, originalEndpoint->position.y - ay);
            if (outAssembly.ConnectSpring(partId, endpoint->second,
                    anchorPart, anchorEndpoint, std::max(0.01f, planarDistance),
                    connection.stiffness, connection.damping) == 0)
            {
                return fail("无法在二维投影装配中创建机架弹簧");
            }
        }
        // Rigid rods are omitted from the planar baker projection; the
        // 2D trigger/hammer bake path needs a frame hinge and a return spring.
    }
    outPartId = partId;
    return true;
}

bool BuildPlanarized2DAssembly(const std::vector<Blueprint3DPhysicsBody>& bodies,
    PaintedPartAssembly& outAssembly, Blueprint3DPlanarProjection& outProjection,
    std::string* errorMessage)
{
    if (errorMessage != nullptr) errorMessage->clear();
    outProjection = {};
    const auto fail = [&](const std::string& message) {
        if (errorMessage != nullptr) *errorMessage = message;
        return false;
    };
    if (bodies.empty() || bodies.size() > 32) return fail("投影需要 1..32 个三维零件");
    if (!outAssembly.Initialize(errorMessage)) return false;
    outAssembly.Clear();
    outAssembly.SetGravityScale(0.0f);

    struct BodyInfo
    {
        const Blueprint3DPhysicsBody* body = nullptr;
        int partId = 0;
        float minX = 0.0f, maxX = 0.0f, minY = 0.0f, maxY = 0.0f;
    };
    std::vector<BodyInfo> infos;
    infos.reserve(bodies.size());
    for (const Blueprint3DPhysicsBody& body : bodies)
    {
        std::string meshError;
        const auto mesh = BuildExtrudedBlueprintMesh(body.solid, &meshError);
        if (!mesh) return fail("零件 #" + std::to_string(body.id) + " 网格无效：" + meshError);
        if (body.solid.topXY.size() < 3) return fail("三维零件缺少上视图轮廓");
        float minX = std::numeric_limits<float>::max();
        float maxX = -std::numeric_limits<float>::max();
        float minY = std::numeric_limits<float>::max();
        float maxY = -std::numeric_limits<float>::max();
        for (const BlueprintPoint3D& p : body.solid.topXY)
        {
            minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
        }
        if (maxX - minX < 0.01f || maxY - minY < 0.01f) return fail("三维零件的 XY 范围太小");
        std::string partName = body.solid.name.empty() ? "三维零件" : body.solid.name;
        partName += " #" + std::to_string(body.id);
        const int partId = outAssembly.AddPart(partName);
        if (partId == 0) return fail("无法在二维投影装配中新建零件");
        int outlineLineCount = 0;
        for (std::size_t edge = 0; edge < body.solid.topXY.size(); ++edge)
        {
            const BlueprintPoint3D& start = body.solid.topXY[edge];
            const BlueprintPoint3D& end = body.solid.topXY[(edge + 1) % body.solid.topXY.size()];
            if (outAssembly.AddBlueprintLine(partId, start.x, start.y, end.x, end.y) != 0)
            {
                ++outlineLineCount;
            }
        }
        if (outlineLineCount == 0
            && outAssembly.AddBlueprintRectangle(partId, minX, minY, maxX, maxY) == 0)
        {
            return fail("无法为二维投影零件创建蓝图轮廓");
        }
        (void)outAssembly.SetPartMass(partId, std::clamp(body.solid.mass, 0.05f, 10.0f));
        (void)outAssembly.SetPartFixed(partId, body.mechanism.fixed);
        if (body.mechanism.boxes.empty())
        {
            if (outAssembly.AddCollisionBox(partId, (minX + maxX) * 0.5f,
                    (minY + maxY) * 0.5f, (maxX - minX) * 0.5f, (maxY - minY) * 0.5f) == 0)
            {
                return fail("无法为二维投影零件创建碰撞箱");
            }
        }
        else
        {
            for (const BlueprintCollisionBox3D& box : body.mechanism.boxes)
            {
                if (outAssembly.AddCollisionBox(partId, box.center.x, box.center.y,
                        std::max(0.0051f, box.halfExtents.x),
                        std::max(0.0051f, box.halfExtents.y)) == 0)
                {
                    return fail("无法把零件 #" + std::to_string(body.id)
                        + " 的三维碰撞箱投影到二维求解器");
                }
            }
        }
        for (const Blueprint3DEndpoint& endpoint : body.mechanism.endpoints)
        {
            const int projected = outAssembly.AddEndpoint(
                partId, endpoint.position.x, endpoint.position.y);
            if (projected == 0) return fail("无法把三维端点投影到二维求解器");
            outProjection.endpointIds[body.id][endpoint.id] = projected;
        }
        outProjection.partIds[body.id] = partId;
        infos.push_back({&body, partId, minX, maxX, minY, maxY});
    }

    int anchorIndex = 0;
    for (const BodyInfo& info : infos)
    {
        const Blueprint3DPhysicsBody& body = *info.body;
        for (const Blueprint3DConnection& connection : body.mechanism.connections)
        {
            if (!connection.enabled) continue;
            const auto sourceEndpoint = outProjection.endpointIds[body.id].find(connection.endpointId);
            if (sourceEndpoint == outProjection.endpointIds[body.id].end())
            {
                return fail("三维连接 #" + std::to_string(connection.id) + " 的源端点不存在");
            }
            int targetPartId = 0;
            int targetEndpointId = 0;
            const Blueprint3DEndpoint* targetEndpoint3D = nullptr;
            if (connection.targetPartId != 0)
            {
                auto partIt = outProjection.partIds.find(connection.targetPartId);
                if (partIt == outProjection.partIds.end() || connection.targetPartId == body.id)
                {
                    return fail("三维连接 #" + std::to_string(connection.id)
                        + " 的目标零件不存在或指向自身");
                }
                targetPartId = partIt->second;
                auto endpointIt = outProjection.endpointIds[connection.targetPartId]
                    .find(connection.targetEndpointId);
                if (endpointIt == outProjection.endpointIds[connection.targetPartId].end())
                {
                    return fail("三维连接 #" + std::to_string(connection.id) + " 的目标端点不存在");
                }
                targetEndpointId = endpointIt->second;
                for (const Blueprint3DPhysicsBody& targetBody : bodies)
                {
                    if (targetBody.id != connection.targetPartId) continue;
                    for (const Blueprint3DEndpoint& endpoint : targetBody.mechanism.endpoints)
                    {
                        if (endpoint.id == connection.targetEndpointId) targetEndpoint3D = &endpoint;
                    }
                }
                if (targetEndpoint3D == nullptr) return fail("目标端点映射失败");
            }

            const Blueprint3DEndpoint* sourceEndpoint3D = nullptr;
            for (const Blueprint3DEndpoint& endpoint : body.mechanism.endpoints)
            {
                if (endpoint.id == connection.endpointId) { sourceEndpoint3D = &endpoint; break; }
            }
            if (sourceEndpoint3D == nullptr) return fail("源端点映射失败");

            if (targetPartId != 0)
            {
                if (connection.kind == Blueprint3DConnectionKind::Hinge)
                {
                    if (outAssembly.ConnectHinge(info.partId, sourceEndpoint->second,
                            targetPartId, targetEndpointId) == 0)
                    {
                        return fail("无法投影跨零件机架铰链 #" + std::to_string(connection.id));
                    }
                }
                else if (connection.kind == Blueprint3DConnectionKind::RigidLink)
                {
                    // The 2D rigid link always uses current XY distance; if a
                    // vertical 3D rod collapses to zero in XY, omit it from
                    // the planar baker proxy rather than rejecting the bake.
                    (void)outAssembly.ConnectRigidLink(info.partId, sourceEndpoint->second,
                        targetPartId, targetEndpointId);
                }
                else
                {
                    const float planarDistance = std::hypot(
                        sourceEndpoint3D->position.x - targetEndpoint3D->position.x,
                        sourceEndpoint3D->position.y - targetEndpoint3D->position.y);
                    if (planarDistance < 0.01f)
                    {
                        return fail("跨零件弹簧 #" + std::to_string(connection.id)
                            + " 的 XY 投影距离太小，无法作为平面行为包代理");
                    }
                    if (outAssembly.ConnectSpring(info.partId, sourceEndpoint->second,
                            targetPartId, targetEndpointId, planarDistance,
                            connection.stiffness, connection.damping) == 0)
                    {
                        return fail("无法投影跨零件弹簧 #" + std::to_string(connection.id));
                    }
                }
                continue;
            }

            if (connection.kind == Blueprint3DConnectionKind::Hinge)
            {
                if (outAssembly.ConnectHinge(info.partId, sourceEndpoint->second, 0, 0) == 0)
                {
                    return fail("无法在二维投影装配中创建机架铰链");
                }
            }
            else if (connection.kind == Blueprint3DConnectionKind::Spring)
            {
                const int anchorPart = outAssembly.AddPart(
                    "三维弹簧机架锚点 #" + std::to_string(++anchorIndex));
                if (anchorPart == 0) return fail("无法创建二维投影弹簧锚座");
                float ax = connection.anchor.x;
                float ay = connection.anchor.y;
                const float centerX = (info.minX + info.maxX) * 0.5f;
                const float centerY = (info.minY + info.maxY) * 0.5f;
                const bool anchorInsideBody = ax > info.minX - 0.008f && ax < info.maxX + 0.008f
                    && ay > info.minY - 0.008f && ay < info.maxY + 0.008f;
                if (anchorInsideBody)
                {
                    float dx = sourceEndpoint3D->position.x - centerX;
                    float dy = sourceEndpoint3D->position.y - centerY;
                    float directionLength = std::hypot(dx, dy);
                    if (directionLength < 1.0e-4f) { dx = 1.0f; dy = 0.0f; directionLength = 1.0f; }
                    dx /= directionLength; dy /= directionLength;
                    const float ddx = connection.anchor.x - sourceEndpoint3D->position.x;
                    const float ddy = connection.anchor.y - sourceEndpoint3D->position.y;
                    const float ddz = connection.anchor.z - sourceEndpoint3D->position.z;
                    float leverLength = std::clamp(std::sqrt(ddx * ddx + ddy * ddy + ddz * ddz),
                        0.08f, 0.60f);
                    for (int attempt = 0; attempt < 8; ++attempt)
                    {
                        ax = sourceEndpoint3D->position.x + dx * leverLength;
                        ay = sourceEndpoint3D->position.y + dy * leverLength;
                        if (ax <= info.minX - 0.018f || ax >= info.maxX + 0.018f
                            || ay <= info.minY - 0.018f || ay >= info.maxY + 0.018f)
                        {
                            break;
                        }
                        leverLength *= 1.35f;
                    }
                }
                if (outAssembly.AddBlueprintRectangle(anchorPart,
                        ax - 0.02f, ay - 0.02f, ax + 0.02f, ay + 0.02f) == 0
                    || outAssembly.AddCollisionBox(anchorPart, ax, ay, 0.02f, 0.02f) == 0)
                {
                    return fail("无法创建二维投影弹簧锚座几何");
                }
                (void)outAssembly.SetPartFixed(anchorPart, true);
                const int anchorEndpoint = outAssembly.AddEndpoint(anchorPart, ax, ay);
                if (anchorEndpoint == 0) return fail("无法创建二维投影弹簧锚点端点");
                const float planarDistance = std::hypot(
                    sourceEndpoint3D->position.x - ax, sourceEndpoint3D->position.y - ay);
                if (outAssembly.ConnectSpring(info.partId, sourceEndpoint->second,
                        anchorPart, anchorEndpoint, std::max(0.01f, planarDistance),
                        connection.stiffness, connection.damping) == 0)
                {
                    return fail("无法在二维投影装配中创建机架弹簧");
                }
            }
        }
    }
    return true;
}

} // namespace gunforge
