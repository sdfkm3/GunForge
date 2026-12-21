#include "modules/BulletAssembly.hpp"

#include <algorithm>
#include <cmath>

namespace gunforge
{

namespace
{

struct BulletSample
{
    float x = 0.0f;
    float velocity = 0.0f;
};

[[nodiscard]] BulletSample SampleBulletTrack(
    const BulletBehaviorPackage& package,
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
        [](const double time, const BulletFrame& frame)
        {
            return time < static_cast<double>(frame.timeSeconds);
        });
    if (upper == frames.begin())
    {
        return {frames.front().bulletX, frames.front().bulletVelocityX};
    }
    if (upper == frames.end())
    {
        return {frames.back().bulletX, frames.back().bulletVelocityX};
    }
    const BulletFrame& next = *upper;
    const BulletFrame& previous = *(upper - 1);
    const double span = static_cast<double>(next.timeSeconds) - previous.timeSeconds;
    const double alpha = span > 0.0
        ? std::clamp((wanted - previous.timeSeconds) / span, 0.0, 1.0)
        : 0.0;
    return {
        static_cast<float>(
            previous.bulletX + (next.bulletX - previous.bulletX) * alpha),
        static_cast<float>(
            previous.bulletVelocityX
            + (next.bulletVelocityX - previous.bulletVelocityX) * alpha),
    };
}

} // namespace

const char* ToString(const BulletAssemblyState state)
{
    switch (state)
    {
    case BulletAssemblyState::Idle:
        return "Idle";
    case BulletAssemblyState::BoreTravel:
        return "BoreTravel";
    case BulletAssemblyState::Downrange:
        return "Downrange";
    case BulletAssemblyState::Exited:
        return "Exited";
    }
    return "Unknown";
}

BulletAssembly::BulletAssembly(const BulletBehaviorPackage& package)
    : package_(&package)
{
    if (package.frames.empty())
    {
        invalidReason_ = "bullet package has no frames";
        return;
    }
    ignitedEvent_ = package.FindEvent(BulletEventType::Ignited);
    muzzleEvent_ = package.FindEvent(BulletEventType::MuzzleExit);
    endEvent_ = package.FindEvent(BulletEventType::DownrangeEnd);
    if (ignitedEvent_ == nullptr || muzzleEvent_ == nullptr || endEvent_ == nullptr)
    {
        invalidReason_ = "bullet package is missing Ignited, MuzzleExit or DownrangeEnd";
        return;
    }
    if (!(ignitedEvent_->timeSeconds <= muzzleEvent_->timeSeconds
          && muzzleEvent_->timeSeconds < endEvent_->timeSeconds))
    {
        invalidReason_ = "bullet event times are not ordered";
        return;
    }
    valid_ = true;
    Reset();
}

bool BulletAssembly::IsValid() const
{
    return valid_;
}

const std::string& BulletAssembly::GetInvalidReason() const
{
    return invalidReason_;
}

void BulletAssembly::SetIdlePose()
{
    pose_ = BulletPose{};
    pose_.bulletX = package_->design.startX;
    pose_.bulletVelocityX = 0.0f;
    pose_.collisionBox =
        ComputeBulletCollisionBox(package_->design, pose_.bulletX);
}

void BulletAssembly::SetPoseFromTime(const double trackTime)
{
    const BulletSample sample = SampleBulletTrack(*package_, trackTime);
    pose_.bulletX = sample.x;
    pose_.bulletVelocityX = sample.velocity;
    pose_.collisionBox = ComputeBulletCollisionBox(package_->design, sample.x);
}

bool BulletAssembly::Launch()
{
    if (!valid_ || state_ != BulletAssemblyState::Idle)
    {
        return false;
    }
    state_ = BulletAssemblyState::BoreTravel;
    trackTimeSeconds_ = 0.0;
    SetPoseFromTime(0.0);
    events_.push_back(BulletAssemblyEvent{
        hostTimeSeconds_,
        trackTimeSeconds_,
        BulletEventType::Ignited,
        ignitedEvent_->velocityX,
    });
    return true;
}

void BulletAssembly::Reset()
{
    events_.clear();
    hostTimeSeconds_ = 0.0;
    trackTimeSeconds_ = 0.0;
    state_ = BulletAssemblyState::Idle;
    if (valid_)
    {
        SetIdlePose();
    }
    else
    {
        pose_ = BulletPose{};
    }
}

void BulletAssembly::Advance(const double deltaSeconds)
{
    if (!valid_ || !(deltaSeconds > 0.0) || !std::isfinite(deltaSeconds))
    {
        return;
    }
    const auto appendEvent = [&](const BulletEventType type, const float velocity)
    {
        events_.push_back(BulletAssemblyEvent{
            hostTimeSeconds_,
            trackTimeSeconds_,
            type,
            velocity,
        });
    };

    switch (state_)
    {
    case BulletAssemblyState::BoreTravel:
    {
        const double target = muzzleEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = BulletAssemblyState::Downrange;
            appendEvent(BulletEventType::MuzzleExit, muzzleEvent_->velocityX);
        }
        break;
    }
    case BulletAssemblyState::Downrange:
    {
        const double target = endEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = BulletAssemblyState::Exited;
            appendEvent(BulletEventType::DownrangeEnd, endEvent_->velocityX);
        }
        break;
    }
    case BulletAssemblyState::Idle:
    case BulletAssemblyState::Exited:
        break;
    }
}

BulletAssemblyState BulletAssembly::GetState() const
{
    return state_;
}

const BulletPose& BulletAssembly::GetPose() const
{
    return pose_;
}

const std::vector<BulletAssemblyEvent>& BulletAssembly::GetEvents() const
{
    return events_;
}

double BulletAssembly::GetHostTimeSeconds() const
{
    return hostTimeSeconds_;
}

double BulletAssembly::GetTrackTimeSeconds() const
{
    return trackTimeSeconds_;
}

} // namespace gunforge
