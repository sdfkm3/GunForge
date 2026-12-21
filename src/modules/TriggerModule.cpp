#include "modules/TriggerModule.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <system_error>
#include <type_traits>

#include "physics/PhysicsWorld.hpp"

namespace gunforge
{

namespace
{

constexpr float kTriggerTargetTolerance = 0.005f;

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

[[nodiscard]] std::uint32_t ComputeDesignHash(const TriggerDesign& design)
{
    std::uint32_t hash = 2166136261u;
    HashAppend(hash, design.pivotX);
    HashAppend(hash, design.pivotY);
    HashAppend(hash, design.length);
    HashAppend(hash, design.halfHeight);
    HashAppend(hash, design.halfDepth);
    HashAppend(hash, design.mass);
    HashAppend(hash, design.restAngle);
    HashAppend(hash, design.pulledAngle);
    HashAppend(hash, design.pullSpeed);
    HashAppend(hash, design.returnSpeed);
    HashAppend(hash, design.breakProgress);
    HashAppend(hash, design.sampleRate);
    return hash;
}

[[nodiscard]] bool ValidateTriggerDesign(
    const TriggerDesign& design,
    std::string* errorMessage)
{
    const auto fail = [&](const char* message)
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = message;
        }
        return false;
    };

    const float values[] = {
        design.pivotX, design.pivotY, design.length, design.halfHeight,
        design.halfDepth, design.mass, design.restAngle, design.pulledAngle,
        design.pullSpeed, design.returnSpeed, design.breakProgress,
    };
    for (const float value : values)
    {
        if (!std::isfinite(value))
        {
            return fail("trigger design contains a non-finite value");
        }
    }
    if (design.sampleRate < 60 || design.sampleRate > 2000)
    {
        return fail("sampleRate must be between 60 and 2000 Hz");
    }
    if (design.length <= 0.05f || design.halfHeight <= 0.0f || design.halfDepth <= 0.0f
        || design.mass <= 0.0f)
    {
        return fail("trigger dimensions and mass must be positive");
    }
    if (design.restAngle - design.pulledAngle <= 0.02f)
    {
        return fail("pulledAngle must be at least 0.02 rad below restAngle");
    }
    if (design.pullSpeed <= 0.1f || design.returnSpeed <= 0.1f)
    {
        return fail("trigger pull/return speeds must be greater than 0.1 rad/s");
    }
    if (design.breakProgress <= 0.05f || design.breakProgress >= 0.95f)
    {
        return fail("breakProgress must lie between 0.05 and 0.95");
    }
    return true;
}

[[nodiscard]] std::array<CollisionBox, kTriggerCollisionBoxCount>
computeBoxes(const TriggerDesign& design, const float angle)
{
    const float directionX = std::cos(angle);
    const float directionY = std::sin(angle);
    std::array<CollisionBox, kTriggerCollisionBoxCount> boxes{};
    boxes[static_cast<int>(TriggerProxyIndex::Lever)] = CollisionBox{
        design.pivotX + directionX * design.length * 0.55f,
        design.pivotY + directionY * design.length * 0.55f,
        0.0f,
        design.length * 0.26f,
        design.halfHeight,
        design.halfDepth,
        angle,
    };
    boxes[static_cast<int>(TriggerProxyIndex::Shoe)] = CollisionBox{
        design.pivotX + directionX * design.length * 0.92f,
        design.pivotY + directionY * design.length * 0.92f,
        0.0f,
        design.length * 0.20f,
        design.halfHeight * 1.25f,
        design.halfDepth,
        angle,
    };
    return boxes;
}

} // namespace

const char* ToString(const TriggerPhase phase)
{
    switch (phase)
    {
    case TriggerPhase::Pulling:
        return "Pulling";
    case TriggerPhase::Returning:
        return "Returning";
    }
    return "Unknown";
}

const char* ToString(const TriggerEventType type)
{
    switch (type)
    {
    case TriggerEventType::Break:
        return "Break";
    case TriggerEventType::Pulled:
        return "Pulled";
    case TriggerEventType::Reset:
        return "Reset";
    }
    return "Unknown";
}

const TriggerEvent* TriggerBehaviorPackage::FindEvent(const TriggerEventType type) const
{
    const auto it = std::find_if(
        events.begin(),
        events.end(),
        [type](const TriggerEvent& event) { return event.type == type; });
    return it == events.end() ? nullptr : &*it;
}

std::array<CollisionBox, kTriggerCollisionBoxCount> ComputeTriggerCollisionBoxes(
    const TriggerDesign& design,
    const float angle)
{
    return computeBoxes(design, angle);
}

std::optional<TriggerBehaviorPackage> BakeTriggerBehavior(
    const TriggerDesign& design,
    std::string* errorMessage)
{
    if (errorMessage != nullptr)
    {
        errorMessage->clear();
    }
    if (!ValidateTriggerDesign(design, errorMessage))
    {
        return std::nullopt;
    }

    const auto fail = [&](const char* message) -> std::optional<TriggerBehaviorPackage>
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = message;
        }
        return std::nullopt;
    };

    PhysicsWorld::Settings settings{};
    settings.fixedStepsPerSecond = design.sampleRate;
    settings.collisionSteps = 1;
    PhysicsWorld world{};
    if (!world.Initialize(settings))
    {
        return fail("failed to initialize the isolated trigger physics world");
    }

    unsigned int handle = 0;
    if (!world.CreateHammerBody(
            design.pivotX,
            design.pivotY,
            design.length,
            design.halfHeight,
            design.halfDepth,
            design.mass,
            design.restAngle,
            std::min(design.pulledAngle - 0.06f, design.restAngle - 0.06f),
            design.restAngle + 0.06f,
            handle))
    {
        return fail("failed to create the dynamic trigger hinge body");
    }

    TriggerBehaviorPackage package{};
    package.design = design;
    package.designHash = ComputeDesignHash(design);
    package.fixedDeltaSeconds = 1.0f / static_cast<float>(design.sampleRate);
    package.breakAngle = design.restAngle
        + (design.pulledAngle - design.restAngle) * design.breakProgress;
    const float delta = package.fixedDeltaSeconds;

    double time = 0.0;
    const auto appendFrame = [&](const TriggerPhase phase,
                                 const float progress,
                                 const float angle,
                                 const float angularVelocity)
    {
        TriggerFrame frame{};
        frame.timeSeconds = static_cast<float>(time);
        frame.phase = phase;
        frame.phaseProgress = std::clamp(progress, 0.0f, 1.0f);
        frame.angle = angle;
        frame.angularVelocity = angularVelocity;
        frame.collisionBoxes = computeBoxes(design, angle);
        package.frames.push_back(frame);
    };
    const auto appendEvent = [&](const TriggerEventType type, const float angularVelocity)
    {
        TriggerEvent event{};
        event.timeSeconds = static_cast<float>(time);
        event.type = type;
        event.angularVelocity = angularVelocity;
        package.events.push_back(event);
    };

    appendFrame(TriggerPhase::Pulling, 0.0f, design.restAngle, 0.0f);

    bool breakLogged = false;
    bool pulled = false;
    const int maxSteps = std::max(design.sampleRate, design.sampleRate * 2);
    float angle = design.restAngle;
    float omega = 0.0f;
    for (int step = 0; step < maxSteps; ++step)
    {
        world.SetHammerServoTarget(handle, design.pulledAngle, design.pullSpeed);
        world.Step(delta);
        time += delta;
        angle = world.GetBodyAngleZ(handle);
        omega = world.GetBodyAngularVelocityZ(handle);
        appendFrame(
            TriggerPhase::Pulling,
            (design.restAngle - angle) / (design.restAngle - design.pulledAngle),
            angle,
            omega);

        if (!breakLogged && angle <= package.breakAngle)
        {
            appendEvent(TriggerEventType::Break, omega);
            breakLogged = true;
        }
        if (std::abs(angle - design.pulledAngle) <= kTriggerTargetTolerance
            && std::abs(omega) <= 0.6f)
        {
            pulled = true;
            break;
        }
    }
    if (!breakLogged)
    {
        return fail("trigger never crossed its break point");
    }
    if (!pulled)
    {
        return fail("trigger did not reach the pulled position in the expected time");
    }

    world.StopBody(handle);
    appendEvent(TriggerEventType::Pulled, omega);
    package.pullDurationSeconds = static_cast<float>(time);

    bool returned = false;
    for (int step = 0; step < maxSteps; ++step)
    {
        world.SetHammerServoTarget(handle, design.restAngle, design.returnSpeed);
        world.Step(delta);
        time += delta;
        angle = world.GetBodyAngleZ(handle);
        omega = world.GetBodyAngularVelocityZ(handle);
        appendFrame(
            TriggerPhase::Returning,
            (angle - design.pulledAngle) / (design.restAngle - design.pulledAngle),
            angle,
            omega);
        if (std::abs(angle - design.restAngle) <= kTriggerTargetTolerance
            && std::abs(omega) <= 0.6f)
        {
            returned = true;
            break;
        }
    }
    if (!returned)
    {
        return fail("trigger did not return to its rest position in the expected time");
    }

    world.StopBody(handle);
    appendEvent(TriggerEventType::Reset, omega);
    package.returnDurationSeconds =
        static_cast<float>(time) - package.pullDurationSeconds;
    package.durationSeconds = static_cast<float>(time);
    return package;
}

std::string SerializeTriggerBehaviorJson(const TriggerBehaviorPackage& package)
{
    const TriggerDesign& design = package.design;
    std::ostringstream out;
    out << std::fixed << std::setprecision(6);
    out << "{\n";
    out << "  \"format\": \"" << TriggerBehaviorPackage::kFormat << "\",\n";
    out << "  \"version\": " << TriggerBehaviorPackage::kVersion << ",\n";
    out << "  \"designHash\": \"0x" << std::hex << std::setw(8) << std::setfill('0')
        << package.designHash << std::dec << "\",\n";
    out << "  \"solver\": {\"fixedDeltaSeconds\": " << package.fixedDeltaSeconds
        << ", \"sampleRate\": " << design.sampleRate << "},\n";
    out << "  \"design\": {\n";
    out << "    \"pivotX\": " << design.pivotX << ", \"pivotY\": " << design.pivotY
        << ", \"length\": " << design.length << ",\n";
    out << "    \"halfHeight\": " << design.halfHeight << ", \"halfDepth\": "
        << design.halfDepth << ", \"mass\": " << design.mass << ",\n";
    out << "    \"restAngle\": " << design.restAngle << ", \"pulledAngle\": "
        << design.pulledAngle << ", \"breakProgress\": " << design.breakProgress << ",\n";
    out << "    \"pullSpeed\": " << design.pullSpeed << ", \"returnSpeed\": "
        << design.returnSpeed << "\n";
    out << "  },\n";
    out << "  \"timing\": {\"durationSeconds\": " << package.durationSeconds
        << ", \"pullDurationSeconds\": " << package.pullDurationSeconds
        << ", \"returnDurationSeconds\": " << package.returnDurationSeconds
        << ", \"breakAngle\": " << package.breakAngle << "},\n";
    out << "  \"events\": [\n";
    for (std::size_t i = 0; i < package.events.size(); ++i)
    {
        const TriggerEvent& event = package.events[i];
        out << "    {\"type\": \"" << ToString(event.type) << "\", \"timeSeconds\": "
            << event.timeSeconds << ", \"angularVelocity\": " << event.angularVelocity << "}";
        out << (i + 1 < package.events.size() ? ",\n" : "\n");
    }
    out << "  ],\n";
    out << "  \"frames\": [\n";
    for (std::size_t i = 0; i < package.frames.size(); ++i)
    {
        const TriggerFrame& frame = package.frames[i];
        out << "    {\"timeSeconds\": " << frame.timeSeconds << ", \"phase\": \""
            << ToString(frame.phase) << "\", \"phaseProgress\": " << frame.phaseProgress
            << ", \"angle\": " << frame.angle << ", \"angularVelocity\": "
            << frame.angularVelocity << ", \"boxes\": [";
        for (int boxIndex = 0; boxIndex < kTriggerCollisionBoxCount; ++boxIndex)
        {
            const CollisionBox& box = frame.collisionBoxes[static_cast<std::size_t>(boxIndex)];
            out << "{\"center\": [" << box.centerX << ", " << box.centerY << ", "
                << box.centerZ << "], \"halfExtents\": [" << box.halfX << ", "
                << box.halfY << ", " << box.halfZ << "], \"rotationZ\": "
                << box.rotationZ << "}";
            if (boxIndex + 1 < kTriggerCollisionBoxCount)
            {
                out << ", ";
            }
        }
        out << "]}";
        out << (i + 1 < package.frames.size() ? ",\n" : "\n");
    }
    out << "  ],\n";
    out << "  \"validity\": {\n";
    out << "    \"scope\": \"baked nominal trigger design; regenerate after changing geometry, mass, angles, speeds, breakProgress or sampleRate\",\n";
    out << "    \"model\": \"Jolt dynamic lever on Z hinge; fingertip servo pulls to pulledAngle, return servo resets to restAngle\",\n";
    out << "    \"interface\": \"Break is the sear-release event; Pulled/Held and Reset delimit one complete trigger stroke\"\n";
    out << "  }\n";
    out << "}\n";
    return out.str();
}

bool SaveTriggerBehaviorJson(
    const TriggerBehaviorPackage& package,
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
    const std::string text = SerializeTriggerBehaviorJson(package);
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
