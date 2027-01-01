#include "modules/TriggerAssembly.hpp"

#include <algorithm>
#include <cmath>

namespace gunforge
{

namespace
{

struct TriggerSample
{
    float angle = 0.0f;
    float angularVelocity = 0.0f;
};

[[nodiscard]] TriggerSample SampleTriggerTrack(
    const TriggerBehaviorPackage& package,
    const double timeSeconds)
{
    const auto& frames = package.frames;
    if (frames.empty())
    {
        return {};
    }
    const double wanted = std::clamp(
        timeSeconds,
        static_cast<double>(frames.front().timeSeconds),
        static_cast<double>(frames.back().timeSeconds));
    const auto upper = std::upper_bound(
        frames.begin(),
        frames.end(),
        wanted,
        [](const double time, const TriggerFrame& frame)
        {
            return time < static_cast<double>(frame.timeSeconds);
        });
    if (upper == frames.begin())
    {
        return {frames.front().angle, frames.front().angularVelocity};
    }
    if (upper == frames.end())
    {
        return {frames.back().angle, frames.back().angularVelocity};
    }
    const TriggerFrame& next = *upper;
    const TriggerFrame& previous = *(upper - 1);
    const double span = static_cast<double>(next.timeSeconds) - previous.timeSeconds;
    const double alpha = span > 0.0
        ? std::clamp((wanted - previous.timeSeconds) / span, 0.0, 1.0)
        : 0.0;
    return {
        static_cast<float>(previous.angle + (next.angle - previous.angle) * alpha),
        static_cast<float>(
            previous.angularVelocity
            + (next.angularVelocity - previous.angularVelocity) * alpha),
    };
}

} // namespace

const char* ToString(const TriggerAssemblyState state)
{
    switch (state)
    {
    case TriggerAssemblyState::Idle:
        return "Idle";
    case TriggerAssemblyState::Pulling:
        return "Pulling";
    case TriggerAssemblyState::Held:
        return "Held";
    case TriggerAssemblyState::Returning:
        return "Returning";
    }
    return "Unknown";
}

TriggerAssembly::TriggerAssembly(const TriggerBehaviorPackage& package)
    : package_(&package)
{
    if (package.frames.empty())
    {
        invalidReason_ = "trigger package has no frames";
        return;
    }
    breakEvent_ = package.FindEvent(TriggerEventType::Break);
    pulledEvent_ = package.FindEvent(TriggerEventType::Pulled);
    resetEvent_ = package.FindEvent(TriggerEventType::Reset);
    if (breakEvent_ == nullptr || pulledEvent_ == nullptr || resetEvent_ == nullptr)
    {
        invalidReason_ = "trigger package is missing Break, Pulled or Reset";
        return;
    }
    if (!(breakEvent_->timeSeconds <= pulledEvent_->timeSeconds
          && pulledEvent_->timeSeconds < resetEvent_->timeSeconds))
    {
        invalidReason_ = "trigger event times are not ordered";
        return;
    }
    valid_ = true;
    Reset();
}

bool TriggerAssembly::IsValid() const
{
    return valid_;
}

const std::string& TriggerAssembly::GetInvalidReason() const
{
    return invalidReason_;
}

void TriggerAssembly::SetIdlePose()
{
    pose_ = TriggerPose{};
    pose_.angle = package_->design.restAngle;
    pose_.angularVelocity = 0.0f;
    pose_.collisionBoxes = ComputeTriggerCollisionBoxes(package_->design, pose_.angle);
    // Keep the editable blueprint collision proxies populated in the Idle
    // pose too. Without this, the prototype only receives blueprintBoxes after
    // Pull() switches to SetPoseFromTime(), so the model's collision wireframes
    // appeared to exist only while the trigger was moving.
    pose_.blueprintBoxes.clear();
    if (package_->usesBlueprintShape)
    {
        for (const PaintCollisionBox& box : package_->blueprintBoxes)
        {
            CollisionBox posed;
            posed.centerX = box.centerX;
            posed.centerY = box.centerY;
            posed.centerZ = 0.0f;
            posed.halfX = box.halfWidth;
            posed.halfY = box.halfHeight;
            posed.halfZ = package_->design.halfDepth;
            posed.rotationZ = 0.0f;
            pose_.blueprintBoxes.push_back(posed);
        }
    }
}

void TriggerAssembly::SetPoseFromTime(const double trackTime)
{
    const TriggerSample sample = SampleTriggerTrack(*package_, trackTime);
    pose_.angle = sample.angle;
    pose_.angularVelocity = sample.angularVelocity;
    pose_.collisionBoxes = ComputeTriggerCollisionBoxes(package_->design, sample.angle);
    pose_.blueprintBoxes.clear();
    if (package_->usesBlueprintShape)
    {
        const float delta = sample.angle - package_->design.restAngle;
        const float cosine = std::cos(delta);
        const float sine = std::sin(delta);
        for (const PaintCollisionBox& box : package_->blueprintBoxes)
        {
            const float localX = box.centerX - package_->blueprintPivotX;
            const float localY = box.centerY - package_->blueprintPivotY;
            CollisionBox posed;
            posed.centerX = package_->blueprintPivotX + cosine * localX - sine * localY;
            posed.centerY = package_->blueprintPivotY + sine * localX + cosine * localY;
            posed.centerZ = 0.0f;
            posed.halfX = box.halfWidth;
            posed.halfY = box.halfHeight;
            posed.halfZ = package_->design.halfDepth;
            posed.rotationZ = delta;
            pose_.blueprintBoxes.push_back(posed);
        }
    }
}

bool TriggerAssembly::Pull()
{
    if (!valid_ || state_ != TriggerAssemblyState::Idle)
    {
        return false;
    }
    state_ = TriggerAssemblyState::Pulling;
    trackTimeSeconds_ = 0.0;
    breakDelivered_ = false;
    SetPoseFromTime(0.0);
    return true;
}

bool TriggerAssembly::Release()
{
    if (!valid_ || state_ != TriggerAssemblyState::Held)
    {
        return false;
    }
    state_ = TriggerAssemblyState::Returning;
    trackTimeSeconds_ = pulledEvent_->timeSeconds;
    SetPoseFromTime(trackTimeSeconds_);
    return true;
}

void TriggerAssembly::Reset()
{
    events_.clear();
    hostTimeSeconds_ = 0.0;
    trackTimeSeconds_ = 0.0;
    breakDelivered_ = false;
    state_ = TriggerAssemblyState::Idle;
    if (valid_)
    {
        SetIdlePose();
    }
    else
    {
        pose_ = TriggerPose{};
    }
}

void TriggerAssembly::Advance(const double deltaSeconds)
{
    if (!valid_ || !(deltaSeconds > 0.0) || !std::isfinite(deltaSeconds))
    {
        return;
    }
    const auto appendEvent = [&](const TriggerEventType type, const float angularVelocity)
    {
        events_.push_back(TriggerAssemblyEvent{
            hostTimeSeconds_,
            trackTimeSeconds_,
            type,
            angularVelocity,
        });
    };

    switch (state_)
    {
    case TriggerAssemblyState::Pulling:
    {
        if (!breakDelivered_)
        {
            const double target = breakEvent_->timeSeconds;
            const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
            hostTimeSeconds_ += next - trackTimeSeconds_;
            trackTimeSeconds_ = next;
            SetPoseFromTime(trackTimeSeconds_);
            if (trackTimeSeconds_ >= target - 1.0e-9)
            {
                breakDelivered_ = true;
                appendEvent(TriggerEventType::Break, breakEvent_->angularVelocity);
            }
            break;
        }
        const double target = pulledEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = TriggerAssemblyState::Held;
            appendEvent(TriggerEventType::Pulled, pulledEvent_->angularVelocity);
        }
        break;
    }
    case TriggerAssemblyState::Returning:
    {
        const double target = resetEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = TriggerAssemblyState::Idle;
            SetIdlePose();
            appendEvent(TriggerEventType::Reset, resetEvent_->angularVelocity);
        }
        break;
    }
    case TriggerAssemblyState::Idle:
    case TriggerAssemblyState::Held:
        break;
    }
}

TriggerAssemblyState TriggerAssembly::GetState() const
{
    return state_;
}

const TriggerPose& TriggerAssembly::GetPose() const
{
    return pose_;
}

const std::vector<TriggerAssemblyEvent>& TriggerAssembly::GetEvents() const
{
    return events_;
}

double TriggerAssembly::GetHostTimeSeconds() const
{
    return hostTimeSeconds_;
}

double TriggerAssembly::GetTrackTimeSeconds() const
{
    return trackTimeSeconds_;
}

bool TriggerAssembly::IsBreakDelivered() const
{
    return breakDelivered_;
}

} // namespace gunforge
