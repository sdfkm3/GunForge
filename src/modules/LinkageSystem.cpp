#include "modules/LinkageSystem.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

#include "physics/PhysicsWorld.hpp"

namespace gunforge
{

namespace
{
constexpr double kFixedStepSeconds = 1.0 / 480.0;
constexpr float kGravity = -9.81f;
constexpr float kMinLength = 0.02f;
}

struct LinkageSystem::Impl
{
    bool initialized = false;
    PhysicsWorld world;
    std::vector<LinkageNode> nodes;
    std::vector<LinkageLink> links;
    std::vector<unsigned int> nodeHandles;
    std::vector<float> externalForceX;
    std::vector<float> externalForceY;
    int nextNodeId = 1;
    int nextLinkId = 1;
    bool running = false;
    float gravityScale = 1.0f;
    double accumulatorSeconds = 0.0;
    float timeSeconds = 0.0f;
    std::string lastError;

    [[nodiscard]] int FindNodeIndex(const int id) const
    {
        for (std::size_t i = 0; i < nodes.size(); ++i)
        {
            if (nodes[i].id == id)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    [[nodiscard]] int FindLinkIndex(const int id) const
    {
        for (std::size_t i = 0; i < links.size(); ++i)
        {
            if (links[i].id == id)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    bool HasLinkBetween(const int firstNode, const int secondNode) const
    {
        for (const LinkageLink& link : links)
        {
            if ((link.nodeA == firstNode && link.nodeB == secondNode)
                || (link.nodeA == secondNode && link.nodeB == firstNode))
            {
                return true;
            }
        }
        return false;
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
            lastError = "Jolt 物理世界初始化失败";
            return false;
        }

        nodeHandles.assign(nodes.size(), 0);
        externalForceX.assign(nodes.size(), 0.0f);
        externalForceY.assign(nodes.size(), 0.0f);
        for (std::size_t i = 0; i < nodes.size(); ++i)
        {
            const LinkageNode& node = nodes[i];
            if (!world.CreatePointMassBody(
                    node.x, node.y, node.mass, node.fixed, nodeHandles[i]))
            {
                lastError = "创建连杆关节点刚体失败";
                return false;
            }
        }
        for (const LinkageLink& link : links)
        {
            if (!link.enabled)
            {
                continue;
            }
            const int indexA = FindNodeIndex(link.nodeA);
            const int indexB = FindNodeIndex(link.nodeB);
            if (indexA < 0 || indexB < 0)
            {
                continue;
            }
            const LinkageNode& nodeA = nodes[static_cast<std::size_t>(indexA)];
            const LinkageNode& nodeB = nodes[static_cast<std::size_t>(indexB)];
            if (nodeA.fixed && nodeB.fixed)
            {
                // Ground/frame link: drawn and editable, but both ends are
                // static so no redundant constraint needs to be added.
                continue;
            }
            if (!world.CreateDistanceLink(
                    nodeHandles[static_cast<std::size_t>(indexA)],
                    nodeA.x, nodeA.y,
                    nodeHandles[static_cast<std::size_t>(indexB)],
                    nodeB.x, nodeB.y,
                    link.restLength))
            {
                lastError = "创建连杆 DistanceConstraint 失败";
                return false;
            }
        }
        accumulatorSeconds = 0.0;
        timeSeconds = 0.0f;
        world.SetPaused(!running);
        return true;
    }
};

LinkageSystem::LinkageSystem() = default;
LinkageSystem::~LinkageSystem() = default;

bool LinkageSystem::Initialize(std::string* errorMessage)
{
    if (impl_ != nullptr && impl_->initialized)
    {
        return true;
    }
    impl_ = std::make_unique<Impl>();
    impl_->initialized = true;
    if (!impl_->Rebuild())
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = impl_->lastError;
        }
        return false;
    }
    if (errorMessage != nullptr)
    {
        errorMessage->clear();
    }
    return true;
}

void LinkageSystem::Shutdown()
{
    if (impl_ != nullptr)
    {
        impl_->world.Shutdown();
    }
    impl_.reset();
}

bool LinkageSystem::IsInitialized() const
{
    return impl_ != nullptr && impl_->initialized;
}

const std::string& LinkageSystem::GetLastError() const
{
    static const std::string empty;
    return impl_ != nullptr ? impl_->lastError : empty;
}

int LinkageSystem::AddNode(const float x, const float y, const float mass, const bool fixed)
{
    if (!IsInitialized() || !std::isfinite(x) || !std::isfinite(y)
        || !std::isfinite(mass) || mass <= 0.0f)
    {
        return 0;
    }
    LinkageNode node;
    node.id = impl_->nextNodeId++;
    node.x = x;
    node.y = y;
    node.mass = mass;
    node.fixed = fixed;
    impl_->nodes.push_back(node);
    if (!impl_->Rebuild())
    {
        impl_->nodes.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return node.id;
}

bool LinkageSystem::RemoveNode(const int id)
{
    if (!IsInitialized())
    {
        return false;
    }
    const int index = impl_->FindNodeIndex(id);
    if (index < 0)
    {
        return false;
    }
    impl_->nodes.erase(impl_->nodes.begin() + index);
    impl_->links.erase(
        std::remove_if(impl_->links.begin(), impl_->links.end(),
            [id](const LinkageLink& link) { return link.nodeA == id || link.nodeB == id; }),
        impl_->links.end());
    return impl_->Rebuild();
}

bool LinkageSystem::SetNodeFixed(const int id, const bool fixed)
{
    if (!IsInitialized())
    {
        return false;
    }
    const int index = impl_->FindNodeIndex(id);
    if (index < 0)
    {
        return false;
    }
    if (impl_->nodes[static_cast<std::size_t>(index)].fixed == fixed)
    {
        return true;
    }
    impl_->nodes[static_cast<std::size_t>(index)].fixed = fixed;
    return impl_->Rebuild();
}

bool LinkageSystem::SetNodeMass(const int id, const float mass)
{
    if (!IsInitialized() || !std::isfinite(mass) || mass <= 0.0f)
    {
        return false;
    }
    const int index = impl_->FindNodeIndex(id);
    if (index < 0)
    {
        return false;
    }
    impl_->nodes[static_cast<std::size_t>(index)].mass = mass;
    return impl_->Rebuild();
}

bool LinkageSystem::SetNodePosition(const int id, const float x, const float y)
{
    if (!IsInitialized() || !std::isfinite(x) || !std::isfinite(y))
    {
        return false;
    }
    const int index = impl_->FindNodeIndex(id);
    if (index < 0)
    {
        return false;
    }
    impl_->nodes[static_cast<std::size_t>(index)].x = x;
    impl_->nodes[static_cast<std::size_t>(index)].y = y;
    return impl_->Rebuild();
}

int LinkageSystem::AddLink(const int nodeA, const int nodeB, float restLength)
{
    if (!IsInitialized() || nodeA == nodeB)
    {
        return 0;
    }
    const int indexA = impl_->FindNodeIndex(nodeA);
    const int indexB = impl_->FindNodeIndex(nodeB);
    if (indexA < 0 || indexB < 0)
    {
        return 0;
    }
    if (impl_->HasLinkBetween(nodeA, nodeB))
    {
        impl_->lastError = "这两个关节点之间已经有一根连杆";
        return 0;
    }
    const LinkageNode& a = impl_->nodes[static_cast<std::size_t>(indexA)];
    const LinkageNode& b = impl_->nodes[static_cast<std::size_t>(indexB)];
    if (!(restLength > 0.0f))
    {
        restLength = std::hypot(a.x - b.x, a.y - b.y);
    }
    if (!(restLength > kMinLength) || !std::isfinite(restLength))
    {
        return 0;
    }
    LinkageLink link;
    link.id = impl_->nextLinkId++;
    link.nodeA = nodeA;
    link.nodeB = nodeB;
    link.restLength = restLength;
    link.enabled = true;
    impl_->links.push_back(link);
    if (!impl_->Rebuild())
    {
        impl_->links.pop_back();
        (void)impl_->Rebuild();
        return 0;
    }
    return link.id;
}

bool LinkageSystem::RemoveLink(const int id)
{
    if (!IsInitialized())
    {
        return false;
    }
    const int index = impl_->FindLinkIndex(id);
    if (index < 0)
    {
        return false;
    }
    impl_->links.erase(impl_->links.begin() + index);
    return impl_->Rebuild();
}

bool LinkageSystem::SetLinkLength(const int id, const float restLength)
{
    if (!IsInitialized() || !std::isfinite(restLength) || restLength <= kMinLength)
    {
        return false;
    }
    const int index = impl_->FindLinkIndex(id);
    if (index < 0)
    {
        return false;
    }
    impl_->links[static_cast<std::size_t>(index)].restLength = restLength;
    return impl_->Rebuild();
}

bool LinkageSystem::SetLinkEnabled(const int id, const bool enabled)
{
    if (!IsInitialized())
    {
        return false;
    }
    const int index = impl_->FindLinkIndex(id);
    if (index < 0)
    {
        return false;
    }
    impl_->links[static_cast<std::size_t>(index)].enabled = enabled;
    return impl_->Rebuild();
}

bool LinkageSystem::SetLinkEndpoints(const int id, const int nodeA, const int nodeB)
{
    if (!IsInitialized() || nodeA == nodeB)
    {
        return false;
    }
    const int index = impl_->FindLinkIndex(id);
    if (index < 0 || impl_->FindNodeIndex(nodeA) < 0 || impl_->FindNodeIndex(nodeB) < 0)
    {
        return false;
    }
    LinkageLink& link = impl_->links[static_cast<std::size_t>(index)];
    if ((link.nodeA == nodeA && link.nodeB == nodeB)
        || (link.nodeA == nodeB && link.nodeB == nodeA))
    {
        return true;
    }
    for (const LinkageLink& other : impl_->links)
    {
        if (other.id == id)
        {
            continue;
        }
        if ((other.nodeA == nodeA && other.nodeB == nodeB)
            || (other.nodeA == nodeB && other.nodeB == nodeA))
        {
            impl_->lastError = "目标关节点对已经有另一根连杆";
            return false;
        }
    }
    link.nodeA = nodeA;
    link.nodeB = nodeB;
    return impl_->Rebuild();
}

const std::vector<LinkageNode>& LinkageSystem::GetNodes() const
{
    static const std::vector<LinkageNode> empty;
    return impl_ != nullptr ? impl_->nodes : empty;
}

const std::vector<LinkageLink>& LinkageSystem::GetLinks() const
{
    static const std::vector<LinkageLink> empty;
    return impl_ != nullptr ? impl_->links : empty;
}

bool LinkageSystem::GetNodeState(
    const int id,
    float& outX,
    float& outY,
    float& outVelocityX,
    float& outVelocityY) const
{
    outX = outY = outVelocityX = outVelocityY = 0.0f;
    if (!IsInitialized())
    {
        return false;
    }
    const int index = impl_->FindNodeIndex(id);
    if (index < 0 || static_cast<std::size_t>(index) >= impl_->nodeHandles.size())
    {
        return false;
    }
    const unsigned int handle = impl_->nodeHandles[static_cast<std::size_t>(index)];
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float vx = 0.0f, vy = 0.0f, vz = 0.0f;
    if (!impl_->world.GetBodyPosition(handle, x, y, z)
        || !impl_->world.GetBodyLinearVelocity(handle, vx, vy, vz))
    {
        return false;
    }
    outX = x;
    outY = y;
    if (!impl_->nodes[static_cast<std::size_t>(index)].fixed)
    {
        outVelocityX = vx;
        outVelocityY = vy;
    }
    return true;
}

void LinkageSystem::SetRunning(const bool running)
{
    if (!IsInitialized())
    {
        return;
    }
    impl_->running = running;
    impl_->world.SetPaused(!running);
}

bool LinkageSystem::IsRunning() const
{
    return IsInitialized() && impl_->running;
}

void LinkageSystem::SetGravityScale(const float scale)
{
    if (IsInitialized() && std::isfinite(scale))
    {
        impl_->gravityScale = std::clamp(scale, 0.0f, 4.0f);
    }
}

float LinkageSystem::GetGravityScale() const
{
    return IsInitialized() ? impl_->gravityScale : 0.0f;
}

bool LinkageSystem::SetExternalForce(const int id, const float forceX, const float forceY)
{
    if (!IsInitialized() || !std::isfinite(forceX) || !std::isfinite(forceY))
    {
        return false;
    }
    const int index = impl_->FindNodeIndex(id);
    if (index < 0 || impl_->nodes[static_cast<std::size_t>(index)].fixed)
    {
        return false;
    }
    impl_->externalForceX[static_cast<std::size_t>(index)] = forceX;
    impl_->externalForceY[static_cast<std::size_t>(index)] = forceY;
    return true;
}

void LinkageSystem::ClearExternalForces()
{
    if (!IsInitialized())
    {
        return;
    }
    std::fill(impl_->externalForceX.begin(), impl_->externalForceX.end(), 0.0f);
    std::fill(impl_->externalForceY.begin(), impl_->externalForceY.end(), 0.0f);
}

void LinkageSystem::Advance(const double frameDeltaSeconds)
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
        for (std::size_t i = 0; i < impl_->nodes.size(); ++i)
        {
            const LinkageNode& node = impl_->nodes[i];
            if (node.fixed || i >= impl_->nodeHandles.size())
            {
                continue;
            }
            const unsigned int handle = impl_->nodeHandles[i];
            if (impl_->gravityScale > 0.0f)
            {
                impl_->world.AddBodyForce(
                    handle, 0.0f, kGravity * node.mass * impl_->gravityScale);
            }
            const float fx = impl_->externalForceX[i];
            const float fy = impl_->externalForceY[i];
            if (fx != 0.0f || fy != 0.0f)
            {
                impl_->world.AddBodyForce(handle, fx, fy);
            }
        }
        impl_->world.Step(static_cast<float>(kFixedStepSeconds));
        impl_->accumulatorSeconds -= kFixedStepSeconds;
        impl_->timeSeconds += static_cast<float>(kFixedStepSeconds);
        ++steps;
    }
    if (steps >= 240)
    {
        impl_->accumulatorSeconds = 0.0;
    }
    // A drag impulse belongs to this frame only; the next frame must reapply.
    ClearExternalForces();
}

void LinkageSystem::Reset()
{
    if (!IsInitialized())
    {
        return;
    }
    impl_->running = false;
    impl_->externalForceX.clear();
    impl_->externalForceY.clear();
    (void)impl_->Rebuild();
}

void LinkageSystem::Clear()
{
    if (!IsInitialized())
    {
        return;
    }
    impl_->nodes.clear();
    impl_->links.clear();
    impl_->nodeHandles.clear();
    impl_->externalForceX.clear();
    impl_->externalForceY.clear();
    impl_->nextNodeId = 1;
    impl_->nextLinkId = 1;
    impl_->running = false;
    impl_->gravityScale = 1.0f;
    (void)impl_->Rebuild();
}

float LinkageSystem::GetTimeSeconds() const
{
    return IsInitialized() ? impl_->timeSeconds : 0.0f;
}

float LinkageSystem::GetMaxConstraintError() const
{
    if (!IsInitialized())
    {
        return 0.0f;
    }
    float maxError = 0.0f;
    for (const LinkageLink& link : impl_->links)
    {
        if (!link.enabled)
        {
            continue;
        }
        const int a = impl_->FindNodeIndex(link.nodeA);
        const int b = impl_->FindNodeIndex(link.nodeB);
        if (a < 0 || b < 0)
        {
            continue;
        }
        if (impl_->nodes[static_cast<std::size_t>(a)].fixed
            && impl_->nodes[static_cast<std::size_t>(b)].fixed)
        {
            continue;
        }
        float ax = 0, ay = 0, avx = 0, avy = 0;
        float bx = 0, by = 0, bvx = 0, bvy = 0;
        if (GetNodeState(link.nodeA, ax, ay, avx, avy)
            && GetNodeState(link.nodeB, bx, by, bvx, bvy))
        {
            const float actual = std::hypot(ax - bx, ay - by);
            maxError = std::max(maxError, std::abs(actual - link.restLength));
        }
    }
    return maxError;
}

} // namespace gunforge
