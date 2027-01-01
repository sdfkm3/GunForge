#pragma once

#include <array>
#include <string>
#include <vector>

#include "modules/TriggerModule.hpp"

namespace gunforge
{

enum class TriggerAssemblyState
{
    Idle,
    Pulling,
    Held,
    Returning,
};

const char* ToString(TriggerAssemblyState state);

struct TriggerPose
{
    float angle = 0.0f;
    float angularVelocity = 0.0f;
    std::array<CollisionBox, kTriggerCollisionBoxCount> collisionBoxes{};
    // 0.8.2: actual authored blueprint collision boxes rotated with the hinge.
    std::vector<CollisionBox> blueprintBoxes;
};

struct TriggerAssemblyEvent
{
    double hostTimeSeconds = 0.0;
    double trackTimeSeconds = 0.0;
    TriggerEventType type = TriggerEventType::Break;
    float angularVelocity = 0.0f;
};

// Physics-free, commandable trigger runtime.
//
//   Idle --Pull()--> Pulling --(Break, then Pulled)--> Held
//   Held --Release()--> Returning --(Reset)--> Idle
//
// Advance() clamps exactly to Break so the assembly can schedule hammer
// release at the precise baked sear moment. A second Advance() continues the
// pull through bottom-out (Pulled).
class TriggerAssembly
{
public:
    explicit TriggerAssembly(const TriggerBehaviorPackage& package);

    [[nodiscard]] bool IsValid() const;
    [[nodiscard]] const std::string& GetInvalidReason() const;

    bool Pull();
    bool Release();
    void Reset();
    void Advance(double deltaSeconds);

    [[nodiscard]] TriggerAssemblyState GetState() const;
    [[nodiscard]] const TriggerPose& GetPose() const;
    [[nodiscard]] const std::vector<TriggerAssemblyEvent>& GetEvents() const;
    [[nodiscard]] double GetHostTimeSeconds() const;
    [[nodiscard]] double GetTrackTimeSeconds() const;
    [[nodiscard]] bool IsBreakDelivered() const;

private:
    void SetIdlePose();
    void SetPoseFromTime(double trackTime);

    const TriggerBehaviorPackage* package_ = nullptr;
    const TriggerEvent* breakEvent_ = nullptr;
    const TriggerEvent* pulledEvent_ = nullptr;
    const TriggerEvent* resetEvent_ = nullptr;

    bool valid_ = false;
    std::string invalidReason_;
    TriggerAssemblyState state_ = TriggerAssemblyState::Idle;
    TriggerPose pose_{};
    std::vector<TriggerAssemblyEvent> events_;
    double hostTimeSeconds_ = 0.0;
    double trackTimeSeconds_ = 0.0;
    bool breakDelivered_ = false;
};

} // namespace gunforge
