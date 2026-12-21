#include "modules/HammerAssembly.hpp"

#include <algorithm>
#include <cmath>

namespace gunforge
{

const char* ToString(const HammerAssemblyState state)
{
    switch (state)
    {
    case HammerAssemblyState::Rest:
        return "Rest";
    case HammerAssemblyState::Cocking:
        return "Cocking";
    case HammerAssemblyState::Cocked:
        return "Cocked";
    case HammerAssemblyState::Falling:
        return "Falling";
    case HammerAssemblyState::Struck:
        return "Struck";
    case HammerAssemblyState::MissedNoContact:
        return "MissedNoContact";
    }
    return "Unknown";
}

const char* ToString(const HammerAssemblyEventType type)
{
    switch (type)
    {
    case HammerAssemblyEventType::Cocked:
        return "Cocked";
    case HammerAssemblyEventType::Released:
        return "Released";
    case HammerAssemblyEventType::FiringPinStruck:
        return "FiringPinStruck";
    case HammerAssemblyEventType::FiringPinMissed:
        return "FiringPinMissed";
    }
    return "Unknown";
}

HammerAssembly::HammerAssembly(
    const HammerBehaviorPackage& package,
    const CollisionBox firingPinBox)
    : package_(&package)
    , firingPinBox_(firingPinBox)
{
    if (package.frames.empty())
    {
        invalidReason_ = "behavior package has no frames";
        return;
    }

    const auto initialPose = EvaluateHammerPlayback(package, 0.0);
    if (!initialPose)
    {
        invalidReason_ = "behavior package cannot be evaluated";
        return;
    }

    cockedEvent_ = package.FindEvent(HammerEventType::Cocked);
    releasedEvent_ = package.FindEvent(HammerEventType::Released);
    restImpactEvent_ = package.FindEvent(HammerEventType::RestImpact);
    if (cockedEvent_ == nullptr || releasedEvent_ == nullptr || restImpactEvent_ == nullptr)
    {
        invalidReason_ = "behavior package is missing Cocked, Released or RestImpact events";
        return;
    }
    if (!(cockedEvent_->timeSeconds < releasedEvent_->timeSeconds
          && releasedEvent_->timeSeconds < restImpactEvent_->timeSeconds))
    {
        invalidReason_ = "behavior package event times are not in Cocked < Released < RestImpact order";
        return;
    }

    valid_ = true;
    Reset();
}

bool HammerAssembly::IsValid() const
{
    return valid_;
}

const std::string& HammerAssembly::GetInvalidReason() const
{
    return invalidReason_;
}

bool HammerAssembly::Cock()
{
    if (!valid_ || state_ != HammerAssemblyState::Rest)
    {
        return false;
    }

    state_ = HammerAssemblyState::Cocking;
    cycleTimeSeconds_ = 0.0;
    plannedStrikeCycleTime_.reset();
    pose_ = *EvaluateHammerPlayback(*package_, cycleTimeSeconds_);
    return true;
}

bool HammerAssembly::Release()
{
    if (!valid_ || state_ != HammerAssemblyState::Cocked)
    {
        return false;
    }

    cycleTimeSeconds_ = releasedEvent_->timeSeconds;
    pose_ = *EvaluateHammerPlayback(*package_, cycleTimeSeconds_);
    state_ = HammerAssemblyState::Falling;

    // The external firing pin can only intercept the hammer while the baked
    // module is between its own release and its internal rest stop. Contacts
    // predicted after RestImpact are not a valid firing-pin interaction.
    plannedStrikeCycleTime_ = PredictHammerStrikeFromProxy(
        *package_, firingPinBox_, static_cast<float>(cycleTimeSeconds_));
    if (plannedStrikeCycleTime_
        && (*plannedStrikeCycleTime_ < cycleTimeSeconds_ - 1.0e-5
            || *plannedStrikeCycleTime_ > restImpactEvent_->timeSeconds + 1.0e-5))
    {
        plannedStrikeCycleTime_.reset();
    }

    events_.push_back(HammerAssemblyEvent{
        hostTimeSeconds_,
        cycleTimeSeconds_,
        HammerAssemblyEventType::Released,
        pose_.angularVelocity,
    });
    return true;
}

void HammerAssembly::Advance(const double deltaSeconds)
{
    if (!valid_ || !(deltaSeconds > 0.0) || !std::isfinite(deltaSeconds))
    {
        return;
    }

    if (state_ == HammerAssemblyState::Cocking)
    {
        const double targetTime = cockedEvent_->timeSeconds;
        const double nextTime = std::min(cycleTimeSeconds_ + deltaSeconds, targetTime);
        hostTimeSeconds_ += nextTime - cycleTimeSeconds_;
        cycleTimeSeconds_ = nextTime;
        const auto pose = EvaluateHammerPlayback(*package_, cycleTimeSeconds_);
        if (pose)
        {
            pose_ = *pose;
        }

        if (cycleTimeSeconds_ >= targetTime - 1.0e-9)
        {
            state_ = HammerAssemblyState::Cocked;
            events_.push_back(HammerAssemblyEvent{
                hostTimeSeconds_,
                cycleTimeSeconds_,
                HammerAssemblyEventType::Cocked,
                pose_.angularVelocity,
            });
        }
        return;
    }

    if (state_ != HammerAssemblyState::Falling)
    {
        // Cocked is a deliberate commandable hold state; Struck and
        // MissedNoContact are terminal until Reset(). Neither advances time.
        return;
    }

    const double restImpactTime = restImpactEvent_->timeSeconds;
    const double nextTime = std::min(cycleTimeSeconds_ + deltaSeconds, restImpactTime);

    if (plannedStrikeCycleTime_ && nextTime + 1.0e-9 >= *plannedStrikeCycleTime_)
    {
        const double timeToContact = std::max(0.0, *plannedStrikeCycleTime_ - cycleTimeSeconds_);
        hostTimeSeconds_ += timeToContact;
        cycleTimeSeconds_ = *plannedStrikeCycleTime_;
        const auto pose = EvaluateHammerPlayback(*package_, cycleTimeSeconds_);
        if (pose)
        {
            pose_ = *pose;
        }
        state_ = HammerAssemblyState::Struck;
        events_.push_back(HammerAssemblyEvent{
            hostTimeSeconds_,
            cycleTimeSeconds_,
            HammerAssemblyEventType::FiringPinStruck,
            pose_.angularVelocity,
        });
        return;
    }

    hostTimeSeconds_ += nextTime - cycleTimeSeconds_;
    cycleTimeSeconds_ = nextTime;
    const auto pose = EvaluateHammerPlayback(*package_, cycleTimeSeconds_);
    if (pose)
    {
        pose_ = *pose;
    }

    if (cycleTimeSeconds_ >= restImpactTime - 1.0e-9)
    {
        state_ = HammerAssemblyState::MissedNoContact;
        events_.push_back(HammerAssemblyEvent{
            hostTimeSeconds_,
            cycleTimeSeconds_,
            HammerAssemblyEventType::FiringPinMissed,
            pose_.angularVelocity,
        });
    }
}

void HammerAssembly::Reset()
{
    events_.clear();
    plannedStrikeCycleTime_.reset();
    hostTimeSeconds_ = 0.0;
    cycleTimeSeconds_ = 0.0;
    state_ = HammerAssemblyState::Rest;
    if (!valid_)
    {
        return;
    }
    const auto pose = EvaluateHammerPlayback(*package_, 0.0);
    if (pose)
    {
        pose_ = *pose;
    }
}

HammerAssemblyState HammerAssembly::GetState() const
{
    return state_;
}

const HammerPlaybackPose& HammerAssembly::GetPose() const
{
    return pose_;
}

const CollisionBox& HammerAssembly::GetFiringPinBox() const
{
    return firingPinBox_;
}

const std::vector<HammerAssemblyEvent>& HammerAssembly::GetEvents() const
{
    return events_;
}

double HammerAssembly::GetHostTimeSeconds() const
{
    return hostTimeSeconds_;
}

double HammerAssembly::GetCycleTimeSeconds() const
{
    return cycleTimeSeconds_;
}

const std::optional<double>& HammerAssembly::GetPlannedStrikeCycleTime() const
{
    return plannedStrikeCycleTime_;
}

} // namespace gunforge
