#pragma once

#include <optional>
#include <string>
#include <vector>

#include "modules/HammerPlayback.hpp"

namespace gunforge
{

// ---------------------------------------------------------------------------
// First physics-free module consumer: a hammer module assembled against an
// external firing-pin proxy.
//
// The runtime deliberately does not play the baked cycle as an animation. It
// splits the package into commandable pieces:
//   Rest --Cock()--> Cocking --(reaches baked Cocked time)--> Cocked
//        --Release()--> Falling --(proxy overlap)--> Struck
//        --(no overlap before RestImpact)--> MissedNoContact
//
// The external firing pin interrupts the baked falling track at the first
// proxy contact, emits FiringPinStruck, and holds that contact pose. This is
// how a full-gun assembler is expected to turn a cached module cycle into a
// usable neighbour-aware behavior.
// ---------------------------------------------------------------------------

enum class HammerAssemblyState
{
    Rest,
    Cocking,
    Cocked,
    Falling,
    Struck,
    MissedNoContact,
};

const char* ToString(HammerAssemblyState state);

enum class HammerAssemblyEventType
{
    Cocked,
    Released,
    FiringPinStruck,
    FiringPinMissed,
};

const char* ToString(HammerAssemblyEventType type);

struct HammerAssemblyEvent
{
    double hostTimeSeconds = 0.0;  // runtime clock since Reset()
    double cycleTimeSeconds = 0.0; // lookup time in the baked package
    HammerAssemblyEventType type = HammerAssemblyEventType::Cocked;
    float angularVelocity = 0.0f;  // hammer angular velocity at the event
};

class HammerAssembly
{
public:
    // package must stay alive for the lifetime of this runtime (non-owning).
    HammerAssembly(const HammerBehaviorPackage& package, CollisionBox firingPinBox);

    [[nodiscard]] bool IsValid() const;
    [[nodiscard]] const std::string& GetInvalidReason() const;

    // Rest -> Cocking. Only valid in Rest (call Reset() first for another shot).
    bool Cock();
    // Cocked -> Falling. Recomputes the planned contact time for the current
    // static firing-pin proxy before the first falling step.
    bool Release();

    // Advances the cached module timeline. Delta is host time; the runtime
    // clamps exactly to event times, so contact timing is independent of the
    // caller's frame rate. Excess delta after a transition is intentionally
    // dropped: Cocked is a commandable hold state, Struck/Missed are terminal.
    void Advance(double deltaSeconds);

    void Reset();

    [[nodiscard]] HammerAssemblyState GetState() const;
    [[nodiscard]] const HammerPlaybackPose& GetPose() const;
    [[nodiscard]] const CollisionBox& GetFiringPinBox() const;
    [[nodiscard]] const std::vector<HammerAssemblyEvent>& GetEvents() const;
    [[nodiscard]] double GetHostTimeSeconds() const;
    [[nodiscard]] double GetCycleTimeSeconds() const;
    [[nodiscard]] const std::optional<double>& GetPlannedStrikeCycleTime() const;

private:
    const HammerBehaviorPackage* package_ = nullptr;
    CollisionBox firingPinBox_{};
    const HammerEvent* cockedEvent_ = nullptr;
    const HammerEvent* releasedEvent_ = nullptr;
    const HammerEvent* restImpactEvent_ = nullptr;

    bool valid_ = false;
    std::string invalidReason_;
    HammerAssemblyState state_ = HammerAssemblyState::Rest;
    HammerPlaybackPose pose_{};
    std::vector<HammerAssemblyEvent> events_;
    std::optional<double> plannedStrikeCycleTime_;
    double hostTimeSeconds_ = 0.0;
    double cycleTimeSeconds_ = 0.0;
};

} // namespace gunforge
