#pragma once

#include <memory>
#include <vector>

namespace gunforge
{

class PhysicsWorld
{
public:
    // Mechanism bodies live in "Mechanism" and only collide with the static
    // world (as before). ContactA/ContactB (hammer/pin) and ContactA/ContactC
    // (hammer/sear) form explicit moving-vs-moving pairs for live experiments.
    enum class CollisionGroup
    {
        Mechanism,
        ContactA,
        ContactB,
        ContactC,
        Design,
    };

    struct Settings
    {
        int fixedStepsPerSecond = 240;
        int collisionSteps = 1;
        bool startPaused = false;
    };

    struct BodyContact
    {
        unsigned int bodyA = 0;
        unsigned int bodyB = 0;
    };

    // One child box of a painted part's compound collision shape, relative to
    // the part's body origin (authored painted-mass centre).
    struct LocalCollisionBox
    {
        float centerX = 0.0f;
        float centerY = 0.0f;
        float halfWidth = 0.05f;
        float halfHeight = 0.05f;
    };

    // One child box of a true 3D compound rigid body. All values are relative
    // to the body origin; euler angles are XYZ radians.
    struct LocalCollisionBox3D
    {
        float centerX = 0.0f;
        float centerY = 0.0f;
        float centerZ = 0.0f;
        float halfX = 0.05f;
        float halfY = 0.05f;
        float halfZ = 0.05f;
        float rotationX = 0.0f;
        float rotationY = 0.0f;
        float rotationZ = 0.0f;
    };

    PhysicsWorld();
    ~PhysicsWorld();

    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    bool Initialize(const Settings& settings);
    void Step(float fixedDeltaSeconds);
    void Shutdown();

    [[nodiscard]] bool IsInitialized() const;
    [[nodiscard]] bool IsPaused() const;
    void SetPaused(bool paused);

    // Bodies are referenced by opaque handles (0 = invalid). Both mechanism
    // parts are dynamic Jolt bodies attached to a hidden static frame:
    // the bolt with a prismatic slider along +X, the hammer with a revolute
    // hinge around +Z.
    bool CreateBoltBody(
        float startX,
        float minX,
        float maxX,
        float halfY,
        float halfZ,
        float mass,
        unsigned int& outHandle);
    // Generic dynamic box on a world-X slider (used by the bolt group baker
    // for both the bolt body and its isolated firing-pin strike track).
    bool CreateSliderBody(
        float startX,
        float minX,
        float maxX,
        float halfX,
        float halfY,
        float halfZ,
        float mass,
        unsigned int& outHandle,
        CollisionGroup collisionGroup = CollisionGroup::Mechanism,
        float centerY = 1.0f,
        float centerZ = 0.0f,
        float rotationZ = 0.0f);
    bool CreateHammerBody(
        float pivotX,
        float pivotY,
        float length,
        float halfHeight,
        float halfDepth,
        float mass,
        float initialAngle,
        float minAngle,
        float maxAngle,
        unsigned int& outHandle,
        CollisionGroup collisionGroup = CollisionGroup::Mechanism);
    // Static obstacle that collides with all non-static contact groups.
    // Used for the realtime primer boundary.
    bool CreateStaticBox(
        float centerX,
        float centerY,
        float centerZ,
        float halfX,
        float halfY,
        float halfZ,
        unsigned int& outHandle);
    // Optional compound trigger lever + attached sear arm (body-local X lever,
    // sear arm starting at the hinge at searLocalAngle); ContactC layer.
    bool CreateTriggerWithSearBody(
        float pivotX,
        float pivotY,
        float length,
        float halfHeight,
        float halfDepth,
        float mass,
        float initialAngle,
        float minAngle,
        float maxAngle,
        float searLength,
        float searHalfHeight,
        float searHalfDepth,
        float searLocalAngle,
        unsigned int& outHandle);
    void ReleaseBody(unsigned int handle);
    // Changes which collision filter group a body belongs to. Used by the
    // realtime sear to stay disengaged while the hammer cocks/falls.
    bool SetBodyCollisionGroup(unsigned int handle, CollisionGroup collisionGroup);
    // Rigid distance link (constant rod length) between world-space anchor
    // points on two existing dynamic bodies. Used for the trigger->sear link.
    bool CreateDistanceLink(
        unsigned int handleA,
        float worldPointAX,
        float worldPointAY,
        unsigned int handleB,
        float worldPointBX,
        float worldPointBY,
        float distance);
    // Generic tiny point-mass joint for the behavior-studio linkage solver.
    // Fixed joints are static anchors; free joints are dynamic bodies. The
    // tiny collider is isolated to Mechanism/Moving or NonMoving so the
    // distance-constraint graph, not contact, carries all linkage forces.
    bool CreatePointMassBody(
        float x,
        float y,
        float mass,
        bool fixed,
        unsigned int& outHandle);
    // True 3D rigid body: full XYZ box half extents and quaternion rotation.
    bool CreateBoxBody3D(
        float centerX, float centerY, float centerZ,
        float halfX, float halfY, float halfZ,
        float quatX, float quatY, float quatZ, float quatW,
        float mass, bool fixed, unsigned int& outHandle);
    [[nodiscard]] bool GetBodyRotationQuaternion(
        unsigned int handle, float& outX, float& outY, float& outZ, float& outW) const;
    // Rigid body for a hand-painted gun part. The user-authored collision
    // boxes become a Jolt StaticCompoundShape; dynamic parts use Design layer
    // so painted parts can collide with each other and with static parts.
    bool CreateCompoundBoxBody(
        float originX,
        float originY,
        const std::vector<LocalCollisionBox>& boxes,
        float mass,
        float halfDepth,
        bool fixed,
        unsigned int& outHandle,
        CollisionGroup collisionGroup = CollisionGroup::Design);
    // True 3D StaticCompoundShape from editable XYZ collision boxes.
    bool CreateCompoundBoxBody3D(
        float originX,
        float originY,
        float originZ,
        const std::vector<LocalCollisionBox3D>& boxes,
        float mass,
        bool fixed,
        unsigned int& outHandle,
        CollisionGroup collisionGroup = CollisionGroup::Design);
    // Revolute pin joint around +Z between two bodies (handleB == 0 attaches
    // handleA to the hidden static frame at worldPointAX/AY).
    bool CreateRevoluteJoint(
        unsigned int handleA,
        float worldPointAX,
        float worldPointAY,
        unsigned int handleB,
        float worldPointBX,
        float worldPointBY);
    // True 3D hinge with an arbitrary world-space hinge axis. Point A/B are
    // full XYZ world anchors; handleB==0 attaches to the hidden static frame.
    bool CreateHingeJoint3D(unsigned int handleA,
        float worldPointAX, float worldPointAY, float worldPointAZ,
        unsigned int handleB,
        float worldPointBX, float worldPointBY, float worldPointBZ,
        float axisX, float axisY, float axisZ);
    // True 3D rigid rod: fixed distance between full XYZ anchors. handleB==0
    // anchors to the hidden static frame.
    bool CreateDistanceLink3D(unsigned int handleA,
        float worldPointAX, float worldPointAY, float worldPointAZ,
        unsigned int handleB,
        float worldPointBX, float worldPointBY, float worldPointBZ,
        float distance);

    [[nodiscard]] bool IsValidBody(unsigned int handle) const;
    // -1 = invalid handle, else JPH::EMotionType (0 static, 1 kinematic, 2 dynamic)
    [[nodiscard]] int GetBodyMotionType(unsigned int handle) const;
    [[nodiscard]] bool GetBodyPosition(
        unsigned int handle,
        float& outX,
        float& outY,
        float& outZ) const;
    [[nodiscard]] float GetBodyPositionX(unsigned int handle) const;
    [[nodiscard]] float GetBodyVelocityX(unsigned int handle) const;
    bool GetBodyLinearVelocity(
        unsigned int handle, float& outX, float& outY, float& outZ) const;
    bool GetBodyAngularVelocity(
        unsigned int handle, float& outX, float& outY, float& outZ) const;
    // Rotation around the hinge axis (+Z), in radians.
    [[nodiscard]] float GetBodyAngleZ(unsigned int handle) const;
    [[nodiscard]] float GetBodyAngularVelocityZ(unsigned int handle) const;
    [[nodiscard]] float GetSimulatedTime() const;
    // Pairs that gained a real Jolt contact during the most recent Step.
    // Filled by OnContactAdded; cleared at the start of every Step.
    [[nodiscard]] const std::vector<BodyContact>& GetContactEvents() const;
    // Pairs whose last contact manifold disappeared during the most recent
    // Step (OnContactRemoved). Also cleared at the start of every Step.
    [[nodiscard]] const std::vector<BodyContact>& GetContactRemovedEvents() const;

    // Slider limits are world-space X positions. If the new range no longer
    // contains the constraint origin the slider is rebuilt at the clamped
    // bolt position, so the body is always safely inside its limits.
    bool SetBoltLimits(unsigned int handle, float minX, float maxX);
    // Teleports a slider body along its axis and clears its velocity. Used
    // when switching the main app between live and baked bolt playback.
    bool SetBodyPositionX(unsigned int handle, float x);
    // Hinge limits are absolute hammer angles in radians. The passed range is
    // widened if needed so that the constraint's zero/reference angle remains
    // reachable, as required by Jolt.
    bool SetHammerLimits(unsigned int handle, float minAngle, float maxAngle);

    // Velocity servo for the bolt: drives toward targetX with a proportional
    // gain, capped at maxSpeed. Targets outside the slider limits are clamped.
    bool SetBodyServoTarget(unsigned int handle, float targetX, float maxSpeed);
    // Angular velocity servo for the hammer, in radians and radians/second.
    bool SetHammerServoTarget(unsigned int handle, float targetAngle, float maxAngularSpeed);
    // Apply a Z-axis torque for the next Step (Jolt clears accumulated forces
    // after each update, so call this again every fixed step for a spring).
    bool AddBodyTorqueZ(unsigned int handle, float torque);
    // X-axis force/impulse for the isolated firing-pin spring and hammer blow.
    bool AddBodyForceX(unsigned int handle, float force);
    bool AddBodyForce(unsigned int handle, float forceX, float forceY);
    bool AddBodyForce3D(unsigned int handle, float forceX, float forceY, float forceZ);
    bool AddBodyForceAtPoint(
        unsigned int handle, float forceX, float forceY, float worldX, float worldY);
    bool AddBodyForceAtPoint3D(unsigned int handle,
        float forceX, float forceY, float forceZ,
        float worldX, float worldY, float worldZ);
    // Teleports a generic point-mass joint and clears its velocity. Used by
    // the studio editor while paused and by its reset operation.
    bool SetPointBodyPosition(unsigned int handle, float x, float y);
    bool AddBodyImpulseX(unsigned int handle, float impulse);
    // Brings a mechanism body to rest and disables any hinge motor.
    bool StopBody(unsigned int handle);

private:
    struct Impl;

    Settings settings_{};
    std::unique_ptr<Impl> impl_;
    bool initialized_ = false;
    bool paused_ = false;
    float simulatedTime_ = 0.0f;
};

} // namespace gunforge
