#pragma once

#include <memory>
#include <string>
#include <vector>

namespace gunforge
{

struct LinkageNode
{
    int id = 0;
    float x = 0.0f;
    float y = 0.0f;
    float mass = 1.0f;
    bool fixed = false;
};

struct LinkageLink
{
    int id = 0;
    int nodeA = 0;
    int nodeB = 0;
    float restLength = 0.0f;
    bool enabled = true;
};

// Authorable rigid-link graph solved in a real Jolt world.
//
// Nodes are pin joints: fixed nodes are static anchors, free nodes are small
// dynamic point-mass bodies. Links are constant-length DistanceConstraints
// between two node centres. Multiple links share a node body, so chains,
// four-bars and branched networks are genuinely coupled by the solver.
class LinkageSystem
{
public:
    LinkageSystem();
    ~LinkageSystem();

    LinkageSystem(const LinkageSystem&) = delete;
    LinkageSystem& operator=(const LinkageSystem&) = delete;

    bool Initialize(std::string* errorMessage = nullptr);
    void Shutdown();
    [[nodiscard]] bool IsInitialized() const;
    [[nodiscard]] const std::string& GetLastError() const;

    int AddNode(float x, float y, float mass = 1.0f, bool fixed = false);
    bool RemoveNode(int id);
    bool SetNodeFixed(int id, bool fixed);
    bool SetNodeMass(int id, float mass);
    // Edits the authored rest pose and rebuilds the solver at rest.
    bool SetNodePosition(int id, float x, float y);

    // restLength <= 0 uses the current authored centre distance.
    int AddLink(int nodeA, int nodeB, float restLength = 0.0f);
    bool RemoveLink(int id);
    bool SetLinkLength(int id, float restLength);
    bool SetLinkEnabled(int id, bool enabled);
    bool SetLinkEndpoints(int id, int nodeA, int nodeB);

    [[nodiscard]] const std::vector<LinkageNode>& GetNodes() const;
    [[nodiscard]] const std::vector<LinkageLink>& GetLinks() const;
    [[nodiscard]] bool GetNodeState(
        int id, float& outX, float& outY, float& outVelocityX, float& outVelocityY) const;

    void SetRunning(bool running);
    [[nodiscard]] bool IsRunning() const;
    void SetGravityScale(float scale);
    [[nodiscard]] float GetGravityScale() const;
    // External force for the next Advance() call (persistent across its fixed
    // substeps, cleared when the frame is finished). Used for studio dragging.
    bool SetExternalForce(int id, float forceX, float forceY);
    void ClearExternalForces();

    void Advance(double frameDeltaSeconds);
    // Restores all joints to their authored positions, zero velocities and
    // starts paused; topology and lengths are retained.
    void Reset();
    // Removes every authored joint and link, restarting blank and paused.
    void Clear();
    [[nodiscard]] float GetTimeSeconds() const;
    [[nodiscard]] float GetMaxConstraintError() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gunforge
