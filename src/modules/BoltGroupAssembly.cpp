#include "modules/BoltGroupAssembly.hpp"

#include <algorithm>
#include <cmath>

namespace gunforge
{

namespace
{

struct BoltSample
{
    float boltX = 0.0f;
    float boltVelocityX = 0.0f;
};

BoltSample SampleBoltTrack(const BoltGroupBehaviorPackage& package, const double timeSeconds)
{
    const auto& frames = package.boltFrames;
    if (frames.empty())
    {
        return {};
    }
    const double firstTime = frames.front().timeSeconds;
    const double lastTime = frames.back().timeSeconds;
    const double wanted = std::clamp(timeSeconds, firstTime, lastTime);
    const auto upper = std::upper_bound(
        frames.begin(),
        frames.end(),
        wanted,
        [](const double time, const BoltCycleFrame& frame)
        {
            return time < static_cast<double>(frame.timeSeconds);
        });

    if (upper == frames.begin())
    {
        return {frames.front().boltX, frames.front().boltVelocityX};
    }
    if (upper == frames.end())
    {
        return {frames.back().boltX, frames.back().boltVelocityX};
    }
    const BoltCycleFrame& next = *upper;
    const BoltCycleFrame& previous = *(upper - 1);
    const double span = static_cast<double>(next.timeSeconds) - previous.timeSeconds;
    const double alpha = span > 0.0
        ? std::clamp((wanted - previous.timeSeconds) / span, 0.0, 1.0)
        : 0.0;
    return {
        static_cast<float>(previous.boltX + (next.boltX - previous.boltX) * alpha),
        static_cast<float>(
            previous.boltVelocityX
            + (next.boltVelocityX - previous.boltVelocityX) * alpha),
    };
}

struct PinSample
{
    float pinOffset = 0.0f;
    float pinVelocity = 0.0f;
};

PinSample SamplePinTrack(const BoltGroupBehaviorPackage& package, const double timeSeconds)
{
    const auto& frames = package.pinFrames;
    if (frames.empty())
    {
        return {};
    }
    const double firstTime = frames.front().timeSeconds;
    const double lastTime = frames.back().timeSeconds;
    const double wanted = std::clamp(timeSeconds, firstTime, lastTime);
    const auto upper = std::upper_bound(
        frames.begin(),
        frames.end(),
        wanted,
        [](const double time, const PinStrikeFrame& frame)
        {
            return time < static_cast<double>(frame.timeSeconds);
        });

    if (upper == frames.begin())
    {
        return {frames.front().pinOffset, frames.front().pinVelocity};
    }
    if (upper == frames.end())
    {
        return {frames.back().pinOffset, frames.back().pinVelocity};
    }
    const PinStrikeFrame& next = *upper;
    const PinStrikeFrame& previous = *(upper - 1);
    const double span = static_cast<double>(next.timeSeconds) - previous.timeSeconds;
    const double alpha = span > 0.0
        ? std::clamp((wanted - previous.timeSeconds) / span, 0.0, 1.0)
        : 0.0;
    return {
        static_cast<float>(previous.pinOffset + (next.pinOffset - previous.pinOffset) * alpha),
        static_cast<float>(
            previous.pinVelocity + (next.pinVelocity - previous.pinVelocity) * alpha),
    };
}

} // namespace

std::optional<BoltGroupTimelineSample> EvaluateBoltGroupTimeline(
    const BoltGroupBehaviorPackage& package,
    const double timelineSeconds)
{
    if (package.boltFrames.empty() || !std::isfinite(timelineSeconds))
    {
        return std::nullopt;
    }

    const double boltDuration = package.boltTrackDurationSeconds;
    const double pinDuration = package.pinTrackDurationSeconds;
    const double totalDuration = boltDuration + pinDuration;
    const double wanted = std::clamp(timelineSeconds, 0.0, totalDuration);

    BoltGroupTimelineSample sample{};
    if (wanted < boltDuration || package.pinFrames.empty())
    {
        sample.onPinTrack = false;
        sample.trackTimeSeconds = static_cast<float>(wanted);
        const BoltSample bolt = SampleBoltTrack(package, wanted);
        sample.pose.boltX = bolt.boltX;
        sample.pose.boltVelocityX = bolt.boltVelocityX;
        sample.pose.pinOffset = 0.0f;
        sample.pose.pinVelocity = 0.0f;
        sample.pose.collisionBoxes =
            ComputeBoltCycleCollisionBoxes(package.design, bolt.boltX);
        return sample;
    }

    sample.onPinTrack = true;
    const double pinTime = std::clamp(wanted - boltDuration, 0.0, pinDuration);
    sample.trackTimeSeconds = static_cast<float>(pinTime);
    const PinSample pin = SamplePinTrack(package, pinTime);
    sample.pose.boltX = package.design.closedX;
    sample.pose.boltVelocityX = 0.0f;
    sample.pose.pinOffset = pin.pinOffset;
    sample.pose.pinVelocity = pin.pinVelocity;
    sample.pose.collisionBoxes =
        ComputeBoltCycleCollisionBoxes(package.design, package.design.closedX);
    sample.pose.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::PinAtRest)] =
        ComputePinStrikeCollisionBox(package.design, pin.pinOffset);
    return sample;
}

const char* ToString(const BoltGroupState state)
{
    switch (state)
    {
    case BoltGroupState::Closed:
        return "Closed";
    case BoltGroupState::Opening:
        return "Opening";
    case BoltGroupState::Open:
        return "Open";
    case BoltGroupState::Closing:
        return "Closing";
    case BoltGroupState::PinDriving:
        return "PinDriving";
    case BoltGroupState::PinReturning:
        return "PinReturning";
    }
    return "Unknown";
}

const char* ToString(const BoltGroupAssemblyEventType type)
{
    switch (type)
    {
    case BoltGroupAssemblyEventType::BoltOpened:
        return "BoltOpened";
    case BoltGroupAssemblyEventType::BoltClosed:
        return "BoltClosed";
    case BoltGroupAssemblyEventType::PrimerStruck:
        return "PrimerStruck";
    case BoltGroupAssemblyEventType::PinReturned:
        return "PinReturned";
    }
    return "Unknown";
}

BoltGroupAssembly::BoltGroupAssembly(const BoltGroupBehaviorPackage& package)
    : package_(&package)
{
    if (package.boltFrames.empty() || package.pinFrames.empty())
    {
        invalidReason_ = "bolt-group package has no bolt or pin frames";
        return;
    }

    openedEvent_ = package.FindEvent(BoltGroupEventType::Opened);
    closedEvent_ = package.FindEvent(BoltGroupEventType::Closed);
    primerEvent_ = package.FindEvent(BoltGroupEventType::PrimerStruck);
    pinReturnedEvent_ = package.FindEvent(BoltGroupEventType::PinReturned);
    if (openedEvent_ == nullptr || closedEvent_ == nullptr || primerEvent_ == nullptr
        || pinReturnedEvent_ == nullptr)
    {
        invalidReason_ = "bolt-group package is missing one of its four lifecycle events";
        return;
    }
    if (!(openedEvent_->timeSeconds < closedEvent_->timeSeconds
          && primerEvent_->timeSeconds < pinReturnedEvent_->timeSeconds))
    {
        invalidReason_ = "bolt-group event times are not ordered";
        return;
    }

    const auto closingFrame = std::find_if(
        package.boltFrames.begin(),
        package.boltFrames.end(),
        [](const BoltCycleFrame& frame) { return frame.phase == BoltCyclePhase::Closing; });
    if (closingFrame == package.boltFrames.end())
    {
        invalidReason_ = "bolt-group package has no Closing frames";
        return;
    }
    closingStartTime_ = closingFrame->timeSeconds;

    valid_ = true;
    Reset();
}

bool BoltGroupAssembly::IsValid() const
{
    return valid_;
}

const std::string& BoltGroupAssembly::GetInvalidReason() const
{
    return invalidReason_;
}

void BoltGroupAssembly::SetClosedRestPose()
{
    pose_ = BoltGroupPose{};
    pose_.boltX = package_->design.closedX;
    pose_.boltVelocityX = 0.0f;
    pose_.pinOffset = 0.0f;
    pose_.pinVelocity = 0.0f;
    pose_.collisionBoxes = ComputeBoltCycleCollisionBoxes(package_->design, pose_.boltX);
}

void BoltGroupAssembly::SetPoseFromBoltTime(const double trackTime)
{
    const BoltSample sample = SampleBoltTrack(*package_, trackTime);
    pose_ = BoltGroupPose{};
    pose_.boltX = sample.boltX;
    pose_.boltVelocityX = sample.boltVelocityX;
    pose_.pinOffset = 0.0f;
    pose_.pinVelocity = 0.0f;
    pose_.collisionBoxes = ComputeBoltCycleCollisionBoxes(package_->design, pose_.boltX);
}

void BoltGroupAssembly::SetPoseFromPinTime(const double trackTime)
{
    const PinSample sample = SamplePinTrack(*package_, trackTime);
    pose_ = BoltGroupPose{};
    pose_.boltX = package_->design.closedX;
    pose_.boltVelocityX = 0.0f;
    pose_.pinOffset = sample.pinOffset;
    pose_.pinVelocity = sample.pinVelocity;
    pose_.collisionBoxes = ComputeBoltCycleCollisionBoxes(package_->design, pose_.boltX);
    pose_.collisionBoxes[static_cast<std::size_t>(BoltProxyIndex::PinAtRest)] =
        ComputePinStrikeCollisionBox(package_->design, pose_.pinOffset);
}

bool BoltGroupAssembly::OpenBolt()
{
    if (!valid_ || state_ != BoltGroupState::Closed)
    {
        return false;
    }
    state_ = BoltGroupState::Opening;
    trackTimeSeconds_ = 0.0;
    SetPoseFromBoltTime(0.0);
    return true;
}

bool BoltGroupAssembly::CloseBolt()
{
    if (!valid_ || state_ != BoltGroupState::Open)
    {
        return false;
    }
    state_ = BoltGroupState::Closing;
    trackTimeSeconds_ = closingStartTime_;
    SetPoseFromBoltTime(trackTimeSeconds_);
    return true;
}

bool BoltGroupAssembly::StrikeFiringPin()
{
    if (!valid_ || state_ != BoltGroupState::Closed)
    {
        return false;
    }
    state_ = BoltGroupState::PinDriving;
    trackTimeSeconds_ = 0.0;
    SetPoseFromPinTime(0.0);
    return true;
}

void BoltGroupAssembly::Reset()
{
    events_.clear();
    hostTimeSeconds_ = 0.0;
    trackTimeSeconds_ = 0.0;
    state_ = BoltGroupState::Closed;
    if (valid_)
    {
        SetClosedRestPose();
    }
    else
    {
        pose_ = BoltGroupPose{};
    }
}

void BoltGroupAssembly::Advance(const double deltaSeconds)
{
    if (!valid_ || !(deltaSeconds > 0.0) || !std::isfinite(deltaSeconds))
    {
        return;
    }

    const auto appendEvent = [&](const BoltGroupAssemblyEventType type, const float velocity)
    {
        events_.push_back(BoltGroupAssemblyEvent{
            hostTimeSeconds_,
            trackTimeSeconds_,
            type,
            velocity,
        });
    };

    switch (state_)
    {
    case BoltGroupState::Opening:
    {
        const double target = openedEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromBoltTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = BoltGroupState::Open;
            appendEvent(BoltGroupAssemblyEventType::BoltOpened, openedEvent_->velocity);
        }
        break;
    }
    case BoltGroupState::Closing:
    {
        const double target = closedEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromBoltTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = BoltGroupState::Closed;
            SetClosedRestPose();
            appendEvent(BoltGroupAssemblyEventType::BoltClosed, closedEvent_->velocity);
        }
        break;
    }
    case BoltGroupState::PinDriving:
    {
        const double target = primerEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromPinTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = BoltGroupState::PinReturning;
            appendEvent(BoltGroupAssemblyEventType::PrimerStruck, primerEvent_->velocity);
        }
        break;
    }
    case BoltGroupState::PinReturning:
    {
        const double target = pinReturnedEvent_->timeSeconds;
        const double next = std::min(trackTimeSeconds_ + deltaSeconds, target);
        hostTimeSeconds_ += next - trackTimeSeconds_;
        trackTimeSeconds_ = next;
        SetPoseFromPinTime(trackTimeSeconds_);
        if (trackTimeSeconds_ >= target - 1.0e-9)
        {
            state_ = BoltGroupState::Closed;
            SetClosedRestPose();
            appendEvent(BoltGroupAssemblyEventType::PinReturned, pinReturnedEvent_->velocity);
        }
        break;
    }
    case BoltGroupState::Open:
    case BoltGroupState::Closed:
        break;
    }
}

BoltGroupState BoltGroupAssembly::GetState() const
{
    return state_;
}

const BoltGroupPose& BoltGroupAssembly::GetPose() const
{
    return pose_;
}

const std::vector<BoltGroupAssemblyEvent>& BoltGroupAssembly::GetEvents() const
{
    return events_;
}

double BoltGroupAssembly::GetHostTimeSeconds() const
{
    return hostTimeSeconds_;
}

double BoltGroupAssembly::GetTrackTimeSeconds() const
{
    return trackTimeSeconds_;
}

float BoltGroupAssembly::GetBoltOffsetX() const
{
    return pose_.boltX - (package_ != nullptr ? package_->design.closedX : 0.0f);
}

float BoltGroupAssembly::GetPinOffset() const
{
    return pose_.pinOffset;
}

} // namespace gunforge
