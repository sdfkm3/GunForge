#include "modules/HammerPlayback.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gunforge
{

std::optional<HammerPlaybackPose> EvaluateHammerPlayback(
    const HammerBehaviorPackage& package,
    const double timeSeconds)
{
    if (package.frames.empty() || !std::isfinite(timeSeconds))
    {
        return std::nullopt;
    }

    const double firstTime = package.frames.front().timeSeconds;
    const double lastTime = package.frames.back().timeSeconds;
    const double clampedTime = std::clamp(timeSeconds, firstTime, lastTime);

    const auto upper = std::upper_bound(
        package.frames.begin(),
        package.frames.end(),
        clampedTime,
        [](const double time, const HammerFrame& frame)
        {
            return time < static_cast<double>(frame.timeSeconds);
        });

    HammerPlaybackPose pose{};
    pose.timeSeconds = static_cast<float>(clampedTime);
    if (upper == package.frames.begin())
    {
        pose.angle = package.frames.front().angle;
        pose.angularVelocity = package.frames.front().angularVelocity;
    }
    else if (upper == package.frames.end())
    {
        pose.angle = package.frames.back().angle;
        pose.angularVelocity = package.frames.back().angularVelocity;
    }
    else
    {
        const HammerFrame& next = *upper;
        const HammerFrame& previous = *(upper - 1);
        const double span = static_cast<double>(next.timeSeconds) - previous.timeSeconds;
        const double alpha = span > 0.0
            ? std::clamp((clampedTime - previous.timeSeconds) / span, 0.0, 1.0)
            : 0.0;
        pose.angle = static_cast<float>(
            previous.angle + (next.angle - previous.angle) * alpha);
        pose.angularVelocity = static_cast<float>(
            previous.angularVelocity
            + (next.angularVelocity - previous.angularVelocity) * alpha);
    }
    pose.collisionBoxes = ComputeHammerCollisionBoxes(package.design, pose.angle);
    pose.blueprintBoxes.clear();
    if (package.usesBlueprintShape)
    {
        const float delta = pose.angle - package.design.restAngle;
        const float cosine = std::cos(delta);
        const float sine = std::sin(delta);
        for (const PaintCollisionBox& authored : package.blueprintBoxes)
        {
            const float lx = authored.centerX - package.blueprintPivotX;
            const float ly = authored.centerY - package.blueprintPivotY;
            CollisionBox box{};
            box.centerX = package.blueprintPivotX + cosine * lx - sine * ly;
            box.centerY = package.blueprintPivotY + sine * lx + cosine * ly;
            box.centerZ = 0.0f;
            box.halfX = authored.halfWidth;
            box.halfY = authored.halfHeight;
            box.halfZ = package.design.halfDepth;
            box.rotationZ = delta;
            pose.blueprintBoxes.push_back(box);
        }
    }
    return pose;
}

bool CollisionBoxesOverlap(const CollisionBox& a, const CollisionBox& b)
{
    // Z intervals are always axis aligned because both boxes only rotate in XY.
    if (std::abs(a.centerZ - b.centerZ) > a.halfZ + b.halfZ + 1.0e-5f)
    {
        return false;
    }

    // Local axes of an XY box rotated by rotationZ.
    const float aCos = std::cos(a.rotationZ);
    const float aSin = std::sin(a.rotationZ);
    const float bCos = std::cos(b.rotationZ);
    const float bSin = std::sin(b.rotationZ);

    const float deltaX = b.centerX - a.centerX;
    const float deltaY = b.centerY - a.centerY;
    constexpr float kEpsilon = 1.0e-5f;

    const auto separatedOnAxis = [&](const float axisX, const float axisY)
    {
        // Project both rectangles onto a candidate separating axis. A box's
        // half-extent projected on an axis is hx*|axis.u| + hy*|axis.v|.
        const float radiusA =
            a.halfX * std::abs(axisX * aCos + axisY * aSin)
            + a.halfY * std::abs(axisX * -aSin + axisY * aCos);
        const float radiusB =
            b.halfX * std::abs(axisX * bCos + axisY * bSin)
            + b.halfY * std::abs(axisX * -bSin + axisY * bCos);
        return std::abs(deltaX * axisX + deltaY * axisY) > radiusA + radiusB - kEpsilon;
    };

    if (separatedOnAxis(aCos, aSin) || separatedOnAxis(-aSin, aCos)
        || separatedOnAxis(bCos, bSin) || separatedOnAxis(-bSin, bCos))
    {
        return false;
    }
    return true;
}

const CollisionBox& DefaultHammerFiringPinProbe()
{
    static const CollisionBox probe = MakeHammerFiringPinProbe(HammerDesign{});
    return probe;
}

CollisionBox MakeHammerFiringPinProbe(const HammerDesign& design)
{
    // A thin block facing the hammer's rest face. It is oriented like the
    // hammer at rest so contact is not triggered by a rotated corner grazing an
    // axis-aligned box many degrees early.
    const float headHalfX = std::max(0.06f, design.length * 0.16f);
    const float headHalfY = std::max(0.07f, design.halfHeight * 1.7f);
    const float headLocalX = design.length * 0.88f;
    const float headLocalY = design.halfHeight * 0.5f;
    const float pinHalfX = 0.07f;
    const float pinHalfY = std::max(0.012f, headHalfY * 0.2353f);
    const float pinHalfZ = design.halfDepth * 1.125f;
    const float backLocalX = headLocalX + headHalfX - 0.001f;
    const float centerLocalX = backLocalX + pinHalfX;

    const float cosine = std::cos(design.restAngle);
    const float sine = std::sin(design.restAngle);
    return CollisionBox{
        design.pivotX + centerLocalX * cosine - headLocalY * sine,
        design.pivotY + centerLocalX * sine + headLocalY * cosine,
        0.0f,
        pinHalfX,
        pinHalfY,
        pinHalfZ,
        design.restAngle,
    };
}

std::optional<float> PredictHammerStrikeFromProxy(
    const HammerBehaviorPackage& package,
    const CollisionBox& externalBox,
    const float startTimeSeconds)
{
    if (package.frames.empty() || !std::isfinite(startTimeSeconds))
    {
        return std::nullopt;
    }

    const double endTime = package.frames.back().timeSeconds;
    const double startTime = std::clamp(
        static_cast<double>(startTimeSeconds),
        static_cast<double>(package.frames.front().timeSeconds),
        endTime);
    const double scanStep = std::max(
        1.0e-4, static_cast<double>(package.fixedDeltaSeconds) * 0.25);

    const auto overlapsAt = [&](const double time) -> bool
    {
        const auto pose = EvaluateHammerPlayback(package, time);
        if (!pose)
        {
            return false;
        }
        return CollisionBoxesOverlap(
            pose->collisionBoxes[static_cast<std::size_t>(HammerProxyIndex::Head)],
            externalBox);
    };

    if (overlapsAt(startTime))
    {
        return static_cast<float>(startTime);
    }

    double previousTime = startTime;
    for (double time = startTime + scanStep; ; time += scanStep)
    {
        const double currentTime = std::min(time, endTime);
        if (overlapsAt(currentTime))
        {
            // Refine the crossing so playback precision is not tied to the
            // animated proxy sampling rate.
            double low = previousTime;
            double high = currentTime;
            for (int iteration = 0; iteration < 20; ++iteration)
            {
                const double middle = (low + high) * 0.5;
                if (overlapsAt(middle))
                {
                    high = middle;
                }
                else
                {
                    low = middle;
                }
            }
            // The caller receives a float, which may round a double crossing
            // time just below the overlap. Nudge by ULPs until the exported
            // pose itself is actually overlapping when sampled at that time.
            float contactTime = static_cast<float>(high);
            while (static_cast<double>(contactTime) < endTime
                   && !overlapsAt(static_cast<double>(contactTime)))
            {
                contactTime = std::nextafter(
                    contactTime, std::numeric_limits<float>::infinity());
            }
            return contactTime;
        }
        previousTime = currentTime;
        if (currentTime >= endTime)
        {
            break;
        }
    }
    return std::nullopt;
}

} // namespace gunforge
