#include <cmath>
#include <iostream>
#include <string>

#include "modules/LinkageSystem.hpp"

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

bool Near(const float a, const float b, const float epsilon)
{
    return std::abs(a - b) <= epsilon;
}

struct NodePose
{
    float x = 0.0f;
    float y = 0.0f;
    float vx = 0.0f;
    float vy = 0.0f;
};

NodePose Read(const LinkageSystem& system, const int id)
{
    NodePose pose;
    (void)system.GetNodeState(id, pose.x, pose.y, pose.vx, pose.vy);
    return pose;
}

} // namespace

int main()
{
    int failures = 0;
    LinkageSystem system;
    std::string error;
    failures += Expect(system.Initialize(&error), "linkage studio solver initializes");

    // Free fall and pause/reset.
    const int falling = system.AddNode(0.0f, 1.0f, 1.0f, false);
    failures += Expect(falling != 0 && system.GetNodes().size() == 1,
        "studio can create a free joint");
    system.SetRunning(true);
    for (int i = 0; i < 120; ++i)
    {
        system.Advance(1.0 / 480.0);
    }
    const NodePose afterFall = Read(system, falling);
    failures += Expect(afterFall.y < 0.97f && afterFall.vy < -0.1f && system.GetTimeSeconds() > 0.2f,
        "created joint falls under real gravity force");
    system.SetRunning(false);
    const float pausedY = Read(system, falling).y;
    system.Advance(0.1);
    failures += Expect(Near(Read(system, falling).y, pausedY, 0.00001f),
        "pausing the studio linkage freezes the Jolt world");
    system.Reset();
    const NodePose reset = Read(system, falling);
    failures += Expect(Near(reset.y, 1.0f, 0.0001f) && Near(reset.vy, 0.0f, 0.0001f)
                           && Near(system.GetTimeSeconds(), 0.0f, 0.0001f),
        "reset restores authored joint pose, zero velocity and time");

    // A rigid link between a fixed hinge and dynamic bob.
    LinkageSystem pendulum;
    (void)pendulum.Initialize(&error);
    const int pivot = pendulum.AddNode(0.0f, 0.0f, 1.0f, true);
    const int bob = pendulum.AddNode(0.4f, 0.0f, 0.8f, false);
    const int rod = pendulum.AddLink(pivot, bob, 0.0f);
    failures += Expect(rod != 0 && Near(pendulum.GetLinks()[0].restLength, 0.4f, 0.0001f),
        "link creation uses current joint distance as the rigid rest length");
    pendulum.SetGravityScale(1.0f);
    pendulum.SetRunning(true);
    for (int i = 0; i < 240; ++i)
    {
        pendulum.Advance(1.0 / 480.0);
    }
    const NodePose bobPose = Read(pendulum, bob);
    const float bobRadius = std::hypot(bobPose.x, bobPose.y);
    failures += Expect(bobPose.y < -0.02f && Near(bobRadius, 0.4f, 0.002f)
                           && pendulum.GetMaxConstraintError() < 0.003f,
        "dynamic joint swings under gravity while DistanceConstraint keeps rod length");

    // Created links share joints into a real four-bar network.
    LinkageSystem linkage;
    (void)linkage.Initialize(&error);
    const int groundA = linkage.AddNode(-0.55f, 0.0f, 1.0f, true);
    const int groundB = linkage.AddNode(0.55f, 0.0f, 1.0f, true);
    const int jointA = linkage.AddNode(-0.39f, 0.277128f, 0.6f, false);
    const int jointB = linkage.AddNode(0.528547f, 0.519557f, 0.8f, false);
    const int groundLink = linkage.AddLink(groundA, groundB, 1.10f);
    const int crankLink = linkage.AddLink(groundA, jointA, 0.32f);
    const int couplerLink = linkage.AddLink(jointA, jointB, 0.95f);
    const int rockerLink = linkage.AddLink(groundB, jointB, 0.52f);
    failures += Expect(groundA && groundB && jointA && jointB && groundLink && crankLink
                           && couplerLink && rockerLink && linkage.GetLinks().size() == 4,
        "studio creates four links sharing four joints as an interconnected graph");
    failures += Expect(linkage.AddLink(jointA, jointB, 0.9f) == 0
                           && !linkage.GetLastError().empty(),
        "duplicate link between the same two joints is rejected with feedback");
    linkage.SetGravityScale(1.0f);
    linkage.SetRunning(true);
    const NodePose aStart = Read(linkage, jointA);
    const NodePose bStart = Read(linkage, jointB);
    for (int i = 0; i < 240; ++i)
    {
        linkage.Advance(1.0 / 480.0);
    }
    const NodePose aGravity = Read(linkage, jointA);
    const NodePose bGravity = Read(linkage, jointB);
    failures += Expect(std::hypot(aGravity.x - aStart.x, aGravity.y - aStart.y) > 0.002f
                           && std::hypot(bGravity.x - bStart.x, bGravity.y - bStart.y) > 0.002f
                           && linkage.GetMaxConstraintError() < 0.006f,
        "four-bar shared joints move together under solver while all rod lengths hold");

    // With gravity off, a force on the input joint must move the output through the coupler.
    linkage.Reset();
    linkage.SetGravityScale(0.0f);
    linkage.SetRunning(true);
    const NodePose aBefore = Read(linkage, jointA);
    const NodePose bBefore = Read(linkage, jointB);
    for (int i = 0; i < 240; ++i)
    {
        (void)linkage.SetExternalForce(jointA, 1.5f, 0.3f);
        linkage.Advance(1.0 / 480.0);
    }
    const NodePose aForced = Read(linkage, jointA);
    const NodePose bForced = Read(linkage, jointB);
    failures += Expect(std::hypot(aForced.x - aBefore.x, aForced.y - aBefore.y) > 0.003f
                           && std::hypot(bForced.x - bBefore.x, bForced.y - bBefore.y) > 0.003f
                           && linkage.GetMaxConstraintError() < 0.006f,
        "force on one created link joint is transmitted to coupled links through constraints");

    // Editing length, endpoints and deletion.
    const float oldLength = couplerLink != 0
        ? [&linkage, couplerLink]() {
              for (const LinkageLink& link : linkage.GetLinks())
                  if (link.id == couplerLink) return link.restLength;
              return 0.0f;
          }()
        : 0.0f;
    failures += Expect(linkage.SetLinkLength(couplerLink, 0.90f) && !Near(oldLength, 0.90f, 0.0001f),
        "studio modifies a created link rest length");
    failures += Expect(linkage.SetLinkEnabled(couplerLink, false)
                           && !linkage.GetLinks()[static_cast<std::size_t>(couplerLink - 1)].enabled,
        "studio can toggle a created link's participation in solving");
    const int spare = linkage.AddNode(0.1f, -0.2f, 0.4f, false);
    failures += Expect(spare != 0 && linkage.SetLinkEndpoints(rockerLink, groundB, spare),
        "studio can rewire an existing link endpoint to another joint");
    failures += Expect(linkage.RemoveLink(crankLink)
                           && linkage.GetLinks().size() == 3
                           && linkage.RemoveNode(jointA)
                           && linkage.GetNodes().size() == 4,
        "studio deletes links and removing a joint also drops attached links");

    // A custom two-rod chain connected at a shared dynamic elbow.
    LinkageSystem chain;
    (void)chain.Initialize(&error);
    const int root = chain.AddNode(0.0f, 0.0f, 1.0f, true);
    const int elbow = chain.AddNode(0.3f, 0.0f, 0.5f, false);
    const int end = chain.AddNode(0.6f, 0.0f, 0.5f, false);
    failures += Expect(chain.AddLink(root, elbow, 0.30f) != 0
                           && chain.AddLink(elbow, end, 0.30f) != 0
                           && chain.GetLinks().size() == 2,
        "two newly created links connect through a shared moving joint");
    chain.SetGravityScale(1.0f);
    chain.SetRunning(true);
    for (int i = 0; i < 480; ++i)
    {
        chain.Advance(1.0 / 480.0);
    }
    const NodePose elbowPose = Read(chain, elbow);
    const NodePose endPose = Read(chain, end);
    failures += Expect(std::hypot(elbowPose.x, elbowPose.y) < 0.305f
                           && std::hypot(elbowPose.x - endPose.x, elbowPose.y - endPose.y) < 0.305f
                           && endPose.y < -0.1f && chain.GetMaxConstraintError() < 0.006f,
        "interconnected two-link chain swings as a double pendulum with both rod constraints active");

    return failures == 0 ? 0 : 1;
}
