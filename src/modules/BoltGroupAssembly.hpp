#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "modules/BoltModule.hpp"

namespace gunforge
{

// Physics-free consumer of a bolt-group behavior package.
//
// Commands:
//   Closed --OpenBolt()--> Opening --> Open (held)
//   Open   --CloseBolt()--> Closing --> Closed
//   Closed --StrikeFiringPin()--> PinDriving --> PinReturning --> Closed
//
// The firing-pin track raises PrimerStruck when the pin reaches the forward
// stop. The caller (main app / whole-gun assembly) uses that event as the
// actual firing trigger for the chambered round.

enum class BoltGroupState
{
    Closed,
    Opening,
    Open,
    Closing,
    PinDriving,
    PinReturning,
};

const char* ToString(BoltGroupState state);

enum class BoltGroupAssemblyEventType
{
    BoltOpened,
    BoltClosed,
    PrimerStruck,
    PinReturned,
};

const char* ToString(BoltGroupAssemblyEventType type);

struct BoltGroupPose
{
    float boltX = 0.0f;
    float boltVelocityX = 0.0f;
    float pinOffset = 0.0f;
    float pinVelocity = 0.0f;
    // 0 = bolt body, 1 = bolt handle, 2 = firing pin (at rest or in flight).
    std::array<CollisionBox, kBoltGroupCollisionBoxCount> collisionBoxes{};
};

struct BoltGroupAssemblyEvent
{
    double hostTimeSeconds = 0.0;
    double trackTimeSeconds = 0.0;
    BoltGroupAssemblyEventType type = BoltGroupAssemblyEventType::BoltOpened;
    float velocity = 0.0f;
};

struct BoltGroupTimelineSample
{
    bool onPinTrack = false;
    float trackTimeSeconds = 0.0f;
    BoltGroupPose pose{};
};

// Samples a combined showcase timeline: bolt track followed immediately by
// the pin-strike track. Used by the package studio preview (no physics).
[[nodiscard]] std::optional<BoltGroupTimelineSample> EvaluateBoltGroupTimeline(
    const BoltGroupBehaviorPackage& package,
    double timelineSeconds);

class BoltGroupAssembly
{
public:
    // package must outlive this runtime (non-owning).
    explicit BoltGroupAssembly(const BoltGroupBehaviorPackage& package);

    [[nodiscard]] bool IsValid() const;
    [[nodiscard]] const std::string& GetInvalidReason() const;

    bool OpenBolt();
    bool CloseBolt();
    bool StrikeFiringPin();
    void Reset();

    // Advances the active command track. Like HammerAssembly, transitions are
    // clamped exactly to event times and excess delta is dropped at each
    // command boundary (Open, PrimerStruck, Closed, PinReturned).
    void Advance(double deltaSeconds);

    [[nodiscard]] BoltGroupState GetState() const;
    [[nodiscard]] const BoltGroupPose& GetPose() const;
    [[nodiscard]] const std::vector<BoltGroupAssemblyEvent>& GetEvents() const;
    [[nodiscard]] double GetHostTimeSeconds() const;
    [[nodiscard]] double GetTrackTimeSeconds() const;
    [[nodiscard]] float GetBoltOffsetX() const;
    [[nodiscard]] float GetPinOffset() const;

private:
    void SetClosedRestPose();
    void SetPoseFromBoltTime(double trackTime);
    void SetPoseFromPinTime(double trackTime);

    const BoltGroupBehaviorPackage* package_ = nullptr;
    const BoltGroupEvent* openedEvent_ = nullptr;
    const BoltGroupEvent* closedEvent_ = nullptr;
    const BoltGroupEvent* primerEvent_ = nullptr;
    const BoltGroupEvent* pinReturnedEvent_ = nullptr;
    double closingStartTime_ = 0.0;

    bool valid_ = false;
    std::string invalidReason_;
    BoltGroupState state_ = BoltGroupState::Closed;
    BoltGroupPose pose_{};
    std::vector<BoltGroupAssemblyEvent> events_;
    double hostTimeSeconds_ = 0.0;
    double trackTimeSeconds_ = 0.0;
};

} // namespace gunforge
