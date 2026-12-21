#pragma once

#include <string>
#include <vector>

#include "modules/BulletModule.hpp"

namespace gunforge
{

enum class BulletAssemblyState
{
    Idle,
    BoreTravel,
    Downrange,
    Exited,
};

const char* ToString(BulletAssemblyState state);

struct BulletPose
{
    float bulletX = 0.0f;
    float bulletVelocityX = 0.0f;
    CollisionBox collisionBox{};
};

struct BulletAssemblyEvent
{
    double hostTimeSeconds = 0.0;
    double trackTimeSeconds = 0.0;
    BulletEventType type = BulletEventType::Ignited;
    float velocityX = 0.0f;
};

// Physics-free bullet runtime.
//
//   Idle --Launch()--> BoreTravel --(MuzzleExit)--> Downrange
//        --(DownrangeEnd)--> Exited
//
// Advance() clamps to MuzzleExit and DownrangeEnd so the event timing is
// independent of the caller frame rate.
class BulletAssembly
{
public:
    explicit BulletAssembly(const BulletBehaviorPackage& package);

    [[nodiscard]] bool IsValid() const;
    [[nodiscard]] const std::string& GetInvalidReason() const;

    bool Launch();
    void Reset();
    void Advance(double deltaSeconds);

    [[nodiscard]] BulletAssemblyState GetState() const;
    [[nodiscard]] const BulletPose& GetPose() const;
    [[nodiscard]] const std::vector<BulletAssemblyEvent>& GetEvents() const;
    [[nodiscard]] double GetHostTimeSeconds() const;
    [[nodiscard]] double GetTrackTimeSeconds() const;

private:
    void SetIdlePose();
    void SetPoseFromTime(double trackTime);

    const BulletBehaviorPackage* package_ = nullptr;
    const BulletEvent* ignitedEvent_ = nullptr;
    const BulletEvent* muzzleEvent_ = nullptr;
    const BulletEvent* endEvent_ = nullptr;

    bool valid_ = false;
    std::string invalidReason_;
    BulletAssemblyState state_ = BulletAssemblyState::Idle;
    BulletPose pose_{};
    std::vector<BulletAssemblyEvent> events_;
    double hostTimeSeconds_ = 0.0;
    double trackTimeSeconds_ = 0.0;
};

} // namespace gunforge
