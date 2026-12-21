#include "modules/HammerModule.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <system_error>
#include <type_traits>

#include "physics/PhysicsWorld.hpp"

namespace gunforge
{

namespace
{

constexpr float kCockedTolerance = 0.015f;
constexpr float kStrikeAngleTolerance = 0.015f;
constexpr float kMaxHingeSweep = 3.1415925f;

template <typename T>
void HashAppend(std::uint32_t& hash, const T& value)
{
    static_assert(std::is_trivially_copyable_v<T>);
    unsigned char bytes[sizeof(T)]{};
    std::memcpy(bytes, &value, sizeof(T));
    for (const unsigned char byte : bytes)
    {
        hash ^= byte;
        hash *= 16777619u;
    }
}

[[nodiscard]] std::uint32_t ComputeDesignHash(const HammerDesign& design)
{
    std::uint32_t hash = 2166136261u;
    HashAppend(hash, design.pivotX);
    HashAppend(hash, design.pivotY);
    HashAppend(hash, design.length);
    HashAppend(hash, design.halfHeight);
    HashAppend(hash, design.halfDepth);
    HashAppend(hash, design.mass);
    HashAppend(hash, design.restAngle);
    HashAppend(hash, design.cockedAngle);
    HashAppend(hash, design.springStiffness);
    HashAppend(hash, design.springDamping);
    HashAppend(hash, design.cockingSpeed);
    HashAppend(hash, design.holdSeconds);
    HashAppend(hash, design.settleSeconds);
    HashAppend(hash, design.sampleRate);
    return hash;
}

[[nodiscard]] bool ValidateHammerDesign(const HammerDesign& design, std::string* errorMessage)
{
    const auto fail = [&](const char* message)
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = message;
        }
        return false;
    };

    const float floats[] = {
        design.pivotX,
        design.pivotY,
        design.length,
        design.halfHeight,
        design.halfDepth,
        design.mass,
        design.restAngle,
        design.cockedAngle,
        design.springStiffness,
        design.springDamping,
        design.cockingSpeed,
        design.holdSeconds,
        design.settleSeconds,
    };
    for (const float value : floats)
    {
        if (!std::isfinite(value))
        {
            return fail("hammer design contains a non-finite value");
        }
    }

    if (design.sampleRate < 60 || design.sampleRate > 2000)
    {
        return fail("sampleRate must be between 60 and 2000 Hz");
    }
    if (design.length <= 0.0f || design.halfHeight <= 0.0f
        || design.halfDepth <= 0.0f || design.mass <= 0.0f)
    {
        return fail("hammer dimensions and mass must be positive");
    }

    const float sweep = design.cockedAngle - design.restAngle;
    if (sweep <= 0.20f)
    {
        return fail("cockedAngle must exceed restAngle by at least 0.20 rad");
    }
    if (sweep > kMaxHingeSweep)
    {
        return fail("hinge sweep must stay within Jolt's pi limit");
    }
    if (design.springStiffness <= 0.0f || design.springDamping < 0.0f)
    {
        return fail("spring stiffness must be positive and damping non-negative");
    }
    if (design.cockingSpeed <= 0.1f)
    {
        return fail("cockingSpeed must be greater than 0.1 rad/s");
    }
    if (design.holdSeconds < 0.0f || design.settleSeconds < 0.0f)
    {
        return fail("holdSeconds and settleSeconds cannot be negative");
    }
    return true;
}

} // namespace

const char* ToString(const HammerPhase phase)
{
    switch (phase)
    {
    case HammerPhase::Cocking:
        return "Cocking";
    case HammerPhase::Cocked:
        return "Cocked";
    case HammerPhase::Falling:
        return "Falling";
    case HammerPhase::Settling:
        return "Settling";
    }
    return "Unknown";
}

const char* ToString(const HammerEventType type)
{
    switch (type)
    {
    case HammerEventType::Cocked:
        return "Cocked";
    case HammerEventType::Released:
        return "Released";
    case HammerEventType::RestImpact:
        return "RestImpact";
    case HammerEventType::Settled:
        return "Settled";
    }
    return "Unknown";
}

const HammerEvent* HammerBehaviorPackage::FindEvent(const HammerEventType type) const
{
    const auto it = std::find_if(
        events.begin(),
        events.end(),
        [type](const HammerEvent& event) { return event.type == type; });
    return it == events.end() ? nullptr : &*it;
}

std::array<CollisionBox, kHammerCollisionBoxCount> ComputeHammerCollisionBoxes(
    const HammerDesign& design,
    const float angle)
{
    const float cosine = std::cos(angle);
    const float sine = std::sin(angle);
    const auto worldCenter = [&](const float localX, const float localY)
    {
        return std::array<float, 2>{
            design.pivotX + localX * cosine - localY * sine,
            design.pivotY + localX * sine + localY * cosine,
        };
    };

    std::array<CollisionBox, kHammerCollisionBoxCount> boxes{};

    const float shankLocalX = design.length * 0.5f;
    const auto shankCenter = worldCenter(shankLocalX, 0.0f);
    boxes[static_cast<int>(HammerProxyIndex::Shank)] = CollisionBox{
        shankCenter[0],
        shankCenter[1],
        0.0f,
        design.length * 0.5f,
        design.halfHeight,
        design.halfDepth,
        angle,
    };

    const float headLocalX = design.length * 0.88f;
    const float headLocalY = design.halfHeight * 0.5f;
    const auto headCenter = worldCenter(headLocalX, headLocalY);
    boxes[static_cast<int>(HammerProxyIndex::Head)] = CollisionBox{
        headCenter[0],
        headCenter[1],
        0.0f,
        std::max(0.06f, design.length * 0.16f),
        std::max(0.07f, design.halfHeight * 1.7f),
        design.halfDepth * 1.25f,
        angle,
    };

    return boxes;
}

std::optional<HammerBehaviorPackage> BakeHammerBehavior(
    const HammerDesign& design,
    std::string* errorMessage)
{
    if (errorMessage != nullptr)
    {
        errorMessage->clear();
    }
    if (!ValidateHammerDesign(design, errorMessage))
    {
        return std::nullopt;
    }

    const auto fail = [&](const char* message) -> std::optional<HammerBehaviorPackage>
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = message;
        }
        return std::nullopt;
    };

    PhysicsWorld::Settings physicsSettings{};
    physicsSettings.fixedStepsPerSecond = design.sampleRate;
    physicsSettings.collisionSteps = 1;

    PhysicsWorld world{};
    if (!world.Initialize(physicsSettings))
    {
        return fail("failed to initialize the isolated hammer physics world");
    }

    unsigned int hammerHandle = 0;
    if (!world.CreateHammerBody(
            design.pivotX,
            design.pivotY,
            design.length,
            design.halfHeight,
            design.halfDepth,
            design.mass,
            design.restAngle,
            design.restAngle,
            design.cockedAngle,
            hammerHandle))
    {
        return fail("failed to create the dynamic hammer body and hinge constraint");
    }

    HammerBehaviorPackage package{};
    package.design = design;
    package.designHash = ComputeDesignHash(design);
    package.fixedDeltaSeconds = 1.0f / static_cast<float>(design.sampleRate);

    const float delta = package.fixedDeltaSeconds;
    const float rest = design.restAngle;
    const float cocked = design.cockedAngle;
    const float sweep = cocked - rest;
    double time = 0.0;

    const auto appendFrame = [&](const HammerPhase phase,
                                 const float progress,
                                 const float angle,
                                 const float angularVelocity)
    {
        HammerFrame frame{};
        frame.timeSeconds = static_cast<float>(time);
        frame.phase = phase;
        frame.phaseProgress = std::clamp(progress, 0.0f, 1.0f);
        frame.angle = angle;
        frame.angularVelocity = angularVelocity;
        frame.collisionBoxes = ComputeHammerCollisionBoxes(design, angle);
        package.frames.push_back(frame);
    };

    const auto appendEvent = [&](const HammerEventType type,
                                 const HammerPhase phase,
                                 const float progress,
                                 const float angularVelocity)
    {
        HammerEvent event{};
        event.timeSeconds = static_cast<float>(time);
        event.type = type;
        event.phase = phase;
        event.phaseProgress = std::clamp(progress, 0.0f, 1.0f);
        event.angularVelocity = angularVelocity;
        package.events.push_back(event);
    };

    appendFrame(HammerPhase::Cocking, 0.0f, rest, 0.0f);

    // 1) Cocking: external motor pulls the hammer from rest to the sear notch.
    const int maxCockSteps = std::max(
        design.sampleRate,
        static_cast<int>(std::ceil(
            ((sweep / design.cockingSpeed) * 6.0f + 0.5f) * design.sampleRate)));
    float angle = rest;
    float angularVelocity = 0.0f;
    bool reachedCocked = false;
    for (int step = 0; step < maxCockSteps; ++step)
    {
        world.SetHammerServoTarget(hammerHandle, cocked, design.cockingSpeed);
        world.Step(delta);
        time += delta;
        angle = world.GetBodyAngleZ(hammerHandle);
        angularVelocity = world.GetBodyAngularVelocityZ(hammerHandle);
        const float progress = std::clamp((angle - rest) / sweep, 0.0f, 1.0f);
        appendFrame(HammerPhase::Cocking, progress, angle, angularVelocity);

        if (cocked - angle <= kCockedTolerance && std::abs(angularVelocity) <= 0.8f)
        {
            reachedCocked = true;
            break;
        }
    }
    if (!reachedCocked)
    {
        return fail("hammer did not reach its cocked angle within the expected time");
    }
    appendEvent(HammerEventType::Cocked, HammerPhase::Cocking, 1.0f, angularVelocity);

    // 2) Latched hold: the sear/motor keeps the hammer at the cocked angle.
    const int holdSteps = std::max(
        0, static_cast<int>(std::lround(design.holdSeconds * design.sampleRate)));
    for (int step = 0; step < holdSteps; ++step)
    {
        world.SetHammerServoTarget(hammerHandle, cocked, design.cockingSpeed);
        world.Step(delta);
        time += delta;
        angle = world.GetBodyAngleZ(hammerHandle);
        angularVelocity = world.GetBodyAngularVelocityZ(hammerHandle);
        appendFrame(
            HammerPhase::Cocked,
            static_cast<float>(step + 1) / static_cast<float>(holdSteps),
            angle,
            angularVelocity);
    }
    appendEvent(HammerEventType::Released, HammerPhase::Cocked, 1.0f, angularVelocity);

    // 3) Release: motor off, pure spring/damper torque until the rest stop.
    world.StopBody(hammerHandle);
    bool struck = false;
    const int maxFallSteps = std::max(120, design.sampleRate * 3);
    for (int step = 0; step < maxFallSteps; ++step)
    {
        const float angleBefore = world.GetBodyAngleZ(hammerHandle);
        const float omegaBefore = world.GetBodyAngularVelocityZ(hammerHandle);
        const float torque =
            -design.springStiffness * (angleBefore - rest)
            - design.springDamping * omegaBefore;
        world.AddBodyTorqueZ(hammerHandle, torque);
        world.Step(delta);
        time += delta;

        const float angleAfter = world.GetBodyAngleZ(hammerHandle);
        const float omegaAfter = world.GetBodyAngularVelocityZ(hammerHandle);
        const bool hitRestStop =
            angleAfter <= rest + kStrikeAngleTolerance
            && omegaBefore < -0.5f;

        if (hitRestStop)
        {
            package.impactAngularVelocity = omegaBefore;
            appendFrame(HammerPhase::Settling, 0.0f, angleAfter, omegaAfter);
            appendEvent(HammerEventType::RestImpact, HammerPhase::Falling, 1.0f, omegaBefore);
            struck = true;
            break;
        }

        const float progress = std::clamp((cocked - angleAfter) / sweep, 0.0f, 1.0f);
        appendFrame(HammerPhase::Falling, progress, angleAfter, omegaAfter);
    }
    if (!struck)
    {
        return fail("hammer did not strike its rest stop within three seconds");
    }

    // 4) Settling: keep the spring/damper active and observe the held rest pose.
    const int settleSteps = std::max(
        1, static_cast<int>(std::lround(design.settleSeconds * design.sampleRate)));
    for (int step = 0; step < settleSteps; ++step)
    {
        const float angleBefore = world.GetBodyAngleZ(hammerHandle);
        const float omegaBefore = world.GetBodyAngularVelocityZ(hammerHandle);
        const float torque =
            -design.springStiffness * (angleBefore - rest)
            - design.springDamping * omegaBefore;
        world.AddBodyTorqueZ(hammerHandle, torque);
        world.Step(delta);
        time += delta;
        angle = world.GetBodyAngleZ(hammerHandle);
        angularVelocity = world.GetBodyAngularVelocityZ(hammerHandle);
        appendFrame(
            HammerPhase::Settling,
            static_cast<float>(step + 1) / static_cast<float>(settleSteps),
            angle,
            angularVelocity);
    }
    appendEvent(HammerEventType::Settled, HammerPhase::Settling, 1.0f, angularVelocity);

    package.durationSeconds = static_cast<float>(time);
    return package;
}

std::string SerializeHammerBehaviorJson(const HammerBehaviorPackage& package)
{
    const HammerDesign& design = package.design;
    std::ostringstream out;
    out << std::fixed << std::setprecision(6);

    out << "{\n";
    out << "  \"format\": \"" << HammerBehaviorPackage::kFormat << "\",\n";
    out << "  \"version\": " << HammerBehaviorPackage::kVersion << ",\n";
    out << "  \"designHash\": \"0x" << std::hex << std::setw(8) << std::setfill('0')
        << package.designHash << std::dec << "\",\n";
    out << "  \"solver\": {\"fixedDeltaSeconds\": " << package.fixedDeltaSeconds
        << ", \"sampleRate\": " << design.sampleRate << "},\n";
    out << "  \"ports\": {\"pivot\": [" << design.pivotX << ", " << design.pivotY
        << ", 0.000000], \"proxies\": [\"shank\", \"head\"], \"strikeFaceProxy\": 1},\n";

    out << "  \"design\": {\n";
    out << "    \"pivotX\": " << design.pivotX << ",\n";
    out << "    \"pivotY\": " << design.pivotY << ",\n";
    out << "    \"length\": " << design.length << ",\n";
    out << "    \"halfHeight\": " << design.halfHeight << ",\n";
    out << "    \"halfDepth\": " << design.halfDepth << ",\n";
    out << "    \"mass\": " << design.mass << ",\n";
    out << "    \"restAngle\": " << design.restAngle << ",\n";
    out << "    \"cockedAngle\": " << design.cockedAngle << ",\n";
    out << "    \"springStiffness\": " << design.springStiffness << ",\n";
    out << "    \"springDamping\": " << design.springDamping << ",\n";
    out << "    \"cockingSpeed\": " << design.cockingSpeed << ",\n";
    out << "    \"holdSeconds\": " << design.holdSeconds << ",\n";
    out << "    \"settleSeconds\": " << design.settleSeconds << "\n";
    out << "  },\n";

    const float sweep = design.cockedAngle - design.restAngle;
    out << "  \"cycle\": {\n";
    out << "    \"durationSeconds\": " << package.durationSeconds << ",\n";
    out << "    \"frameCount\": " << package.frames.size() << ",\n";
    out << "    \"impactAngularVelocity\": " << package.impactAngularVelocity << ",\n";
    out << "    \"springEnergyAtCockJoules\": " << 0.5f * design.springStiffness * sweep * sweep
        << "\n";
    out << "  },\n";

    out << "  \"events\": [\n";
    for (std::size_t i = 0; i < package.events.size(); ++i)
    {
        const HammerEvent& event = package.events[i];
        out << "    {\"type\": \"" << ToString(event.type) << "\", \"phase\": \""
            << ToString(event.phase) << "\", \"timeSeconds\": " << event.timeSeconds
            << ", \"phaseProgress\": " << event.phaseProgress
            << ", \"angularVelocity\": " << event.angularVelocity << "}";
        out << (i + 1 < package.events.size() ? ",\n" : "\n");
    }
    out << "  ],\n";

    out << "  \"frames\": [\n";
    for (std::size_t i = 0; i < package.frames.size(); ++i)
    {
        const HammerFrame& frame = package.frames[i];
        out << "    {\"timeSeconds\": " << frame.timeSeconds << ", \"phase\": \""
            << ToString(frame.phase) << "\", \"phaseProgress\": " << frame.phaseProgress
            << ", \"angle\": " << frame.angle << ", \"angularVelocity\": "
            << frame.angularVelocity << ", \"boxes\": [";
        for (int boxIndex = 0; boxIndex < kHammerCollisionBoxCount; ++boxIndex)
        {
            const CollisionBox& box = frame.collisionBoxes[static_cast<std::size_t>(boxIndex)];
            out << "{\"center\": [" << box.centerX << ", " << box.centerY << ", "
                << box.centerZ << "], \"halfExtents\": [" << box.halfX << ", "
                << box.halfY << ", " << box.halfZ << "], \"rotationZ\": "
                << box.rotationZ << "}";
            if (boxIndex + 1 < kHammerCollisionBoxCount)
            {
                out << ", ";
            }
        }
        out << "]}";
        out << (i + 1 < package.frames.size() ? ",\n" : "\n");
    }
    out << "  ],\n";

    out << "  \"validity\": {\n";
    out << "    \"scope\": \"baked nominal design only; regenerate when any design field changes\",\n";
    out << "    \"springModel\": \"constant stiffness and viscous damping torque; hinge hard stop at restAngle\",\n";
    out << "    \"solver\": \"Jolt Physics hinge constraint + velocity motor + Z torque + fixed step\"\n";
    out << "  }\n";
    out << "}\n";
    return out.str();
}

bool SaveHammerBehaviorJson(
    const HammerBehaviorPackage& package,
    const std::filesystem::path& path,
    std::string* errorMessage)
{
    if (errorMessage != nullptr)
    {
        errorMessage->clear();
    }

    std::error_code directoryError;
    const std::filesystem::path parent = path.parent_path();
    if (!parent.empty())
    {
        std::filesystem::create_directories(parent, directoryError);
        if (directoryError)
        {
            if (errorMessage != nullptr)
            {
                *errorMessage = "failed to create output directory: " + directoryError.message();
            }
            return false;
        }
    }

    const std::string text = SerializeHammerBehaviorJson(package);
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file)
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = "failed to open output file: " + path.string();
        }
        return false;
    }
    file.write(text.data(), static_cast<std::streamsize>(text.size()));
    if (!file)
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = "failed to write output file: " + path.string();
        }
        return false;
    }
    return true;
}

} // namespace gunforge
