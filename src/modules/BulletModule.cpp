#include "modules/BulletModule.hpp"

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

[[nodiscard]] std::uint32_t ComputeDesignHash(const BulletDesign& design)
{
    std::uint32_t hash = 2166136261u;
    HashAppend(hash, design.startX);
    HashAppend(hash, design.muzzleX);
    HashAppend(hash, design.endX);
    HashAppend(hash, design.halfX);
    HashAppend(hash, design.halfY);
    HashAppend(hash, design.halfZ);
    HashAppend(hash, design.mass);
    HashAppend(hash, design.propulsionForce);
    HashAppend(hash, design.propulsionDuration);
    HashAppend(hash, design.dragCoefficient);
    HashAppend(hash, design.sampleRate);
    return hash;
}

[[nodiscard]] bool ValidateBulletDesign(
    const BulletDesign& design,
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
        design.startX, design.muzzleX, design.endX, design.halfX, design.halfY,
        design.halfZ, design.mass, design.propulsionForce, design.propulsionDuration,
        design.dragCoefficient,
    };
    for (const float value : values)
    {
        if (!std::isfinite(value))
        {
            return fail("bullet design contains a non-finite value");
        }
    }
    if (design.sampleRate < 60 || design.sampleRate > 2000)
    {
        return fail("sampleRate must be between 60 and 2000 Hz");
    }
    if (design.muzzleX - design.startX < 0.1f)
    {
        return fail("muzzleX must be at least 0.1 world units beyond startX");
    }
    if (design.endX - design.muzzleX < 0.1f)
    {
        return fail("endX must be at least 0.1 world units beyond muzzleX");
    }
    if (design.halfX <= 0.0f || design.halfY <= 0.0f || design.halfZ <= 0.0f
        || design.mass <= 0.0f)
    {
        return fail("bullet dimensions and mass must be positive");
    }
    if (design.propulsionForce <= 0.0f || design.propulsionDuration <= 0.001f)
    {
        return fail("propulsion force must be positive and its duration greater than 0.001 s");
    }
    if (design.dragCoefficient < 0.0f)
    {
        return fail("dragCoefficient must be non-negative");
    }
    return true;
}

} // namespace

const char* ToString(const BulletPhase phase)
{
    switch (phase)
    {
    case BulletPhase::Accelerating:
        return "Accelerating";
    case BulletPhase::Coasting:
        return "Coasting";
    case BulletPhase::Downrange:
        return "Downrange";
    }
    return "Unknown";
}

const char* ToString(const BulletEventType type)
{
    switch (type)
    {
    case BulletEventType::Ignited:
        return "Ignited";
    case BulletEventType::MuzzleExit:
        return "MuzzleExit";
    case BulletEventType::DownrangeEnd:
        return "DownrangeEnd";
    }
    return "Unknown";
}

const BulletEvent* BulletBehaviorPackage::FindEvent(const BulletEventType type) const
{
    const auto it = std::find_if(
        events.begin(),
        events.end(),
        [type](const BulletEvent& event) { return event.type == type; });
    return it == events.end() ? nullptr : &*it;
}

CollisionBox ComputeBulletCollisionBox(const BulletDesign& design, const float bulletX)
{
    return CollisionBox{
        bulletX, 1.0f, 0.0f,
        design.halfX, design.halfY, design.halfZ, 0.0f,
    };
}

std::optional<BulletBehaviorPackage> BakeBulletBehavior(
    const BulletDesign& design,
    std::string* errorMessage)
{
    if (errorMessage != nullptr)
    {
        errorMessage->clear();
    }
    if (!ValidateBulletDesign(design, errorMessage))
    {
        return std::nullopt;
    }
    const auto fail = [&](const char* message) -> std::optional<BulletBehaviorPackage>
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
        return fail("failed to initialize the isolated bullet physics world");
    }

    unsigned int handle = 0;
    if (!world.CreateSliderBody(
            design.startX,
            design.startX - 0.25f,
            design.endX + 0.5f,
            design.halfX,
            design.halfY,
            design.halfZ,
            design.mass,
            handle))
    {
        return fail("failed to create the dynamic bullet slider body");
    }

    BulletBehaviorPackage package{};
    package.design = design;
    package.designHash = ComputeDesignHash(design);
    package.fixedDeltaSeconds = 1.0f / static_cast<float>(design.sampleRate);
    const float delta = package.fixedDeltaSeconds;

    double time = 0.0;
    const auto appendFrame = [&](const float bulletX, const float velocity)
    {
        BulletFrame frame{};
        frame.timeSeconds = static_cast<float>(time);
        if (bulletX >= design.muzzleX)
        {
            frame.phase = BulletPhase::Downrange;
            frame.phaseProgress = std::clamp(
                (bulletX - design.muzzleX) / (design.endX - design.muzzleX), 0.0f, 1.0f);
        }
        else if (time <= design.propulsionDuration)
        {
            frame.phase = BulletPhase::Accelerating;
            frame.phaseProgress = std::clamp(
                static_cast<float>(time) / design.propulsionDuration, 0.0f, 1.0f);
        }
        else
        {
            frame.phase = BulletPhase::Coasting;
            frame.phaseProgress = std::clamp(
                (bulletX - design.startX) / (design.muzzleX - design.startX), 0.0f, 1.0f);
        }
        frame.bulletX = bulletX;
        frame.bulletVelocityX = velocity;
        frame.collisionBox = ComputeBulletCollisionBox(design, bulletX);
        package.frames.push_back(frame);
    };
    const auto appendEvent = [&](const BulletEventType type, const float velocity)
    {
        BulletEvent event{};
        event.timeSeconds = static_cast<float>(time);
        event.type = type;
        event.velocityX = velocity;
        package.events.push_back(event);
    };

    appendFrame(design.startX, 0.0f);
    appendEvent(BulletEventType::Ignited, 0.0f);

    bool muzzleLogged = false;
    bool finished = false;
    const int maxSteps = std::max(design.sampleRate, design.sampleRate * 5);
    for (int step = 0; step < maxSteps; ++step)
    {
        const float xBefore = world.GetBodyPositionX(handle);
        const float vBefore = world.GetBodyVelocityX(handle);
        const float propulsion =
            (time < design.propulsionDuration) ? design.propulsionForce : 0.0f;
        world.AddBodyForceX(handle, propulsion - design.dragCoefficient * vBefore);
        world.Step(delta);
        time += delta;
        const float xAfter = world.GetBodyPositionX(handle);
        const float vAfter = world.GetBodyVelocityX(handle);
        appendFrame(xAfter, vAfter);

        if (!muzzleLogged && xBefore < design.muzzleX && xAfter >= design.muzzleX)
        {
            package.muzzleExitSeconds = static_cast<float>(time);
            package.muzzleVelocityX = vAfter;
            appendEvent(BulletEventType::MuzzleExit, vAfter);
            muzzleLogged = true;
        }
        if (xAfter >= design.endX)
        {
            appendEvent(BulletEventType::DownrangeEnd, vAfter);
            finished = true;
            break;
        }
    }
    if (!muzzleLogged)
    {
        return fail("bullet did not reach the muzzle within five seconds");
    }
    if (!finished)
    {
        return fail("bullet did not reach the downrange end point within five seconds");
    }
    world.StopBody(handle);
    package.durationSeconds = static_cast<float>(time);
    package.downrangeEndSeconds = static_cast<float>(time);
    return package;
}

std::string SerializeBulletBehaviorJson(const BulletBehaviorPackage& package)
{
    const BulletDesign& design = package.design;
    std::ostringstream out;
    out << std::fixed << std::setprecision(6);
    out << "{\n";
    out << "  \"format\": \"" << BulletBehaviorPackage::kFormat << "\",\n";
    out << "  \"version\": " << BulletBehaviorPackage::kVersion << ",\n";
    out << "  \"designHash\": \"0x" << std::hex << std::setw(8) << std::setfill('0')
        << package.designHash << std::dec << "\",\n";
    out << "  \"solver\": {\"fixedDeltaSeconds\": " << package.fixedDeltaSeconds
        << ", \"sampleRate\": " << design.sampleRate << "},\n";
    out << "  \"design\": {\n";
    out << "    \"startX\": " << design.startX << ", \"muzzleX\": " << design.muzzleX
        << ", \"endX\": " << design.endX << ",\n";
    out << "    \"halfX\": " << design.halfX << ", \"halfY\": " << design.halfY
        << ", \"halfZ\": " << design.halfZ << ", \"mass\": " << design.mass << ",\n";
    out << "    \"propulsionForce\": " << design.propulsionForce
        << ", \"propulsionDuration\": " << design.propulsionDuration
        << ", \"dragCoefficient\": " << design.dragCoefficient << "\n";
    out << "  },\n";
    out << "  \"timing\": {\"durationSeconds\": " << package.durationSeconds
        << ", \"muzzleExitSeconds\": " << package.muzzleExitSeconds
        << ", \"muzzleVelocityX\": " << package.muzzleVelocityX
        << ", \"downrangeEndSeconds\": " << package.downrangeEndSeconds << "},\n";
    out << "  \"events\": [\n";
    for (std::size_t i = 0; i < package.events.size(); ++i)
    {
        const BulletEvent& event = package.events[i];
        out << "    {\"type\": \"" << ToString(event.type) << "\", \"timeSeconds\": "
            << event.timeSeconds << ", \"velocityX\": " << event.velocityX << "}";
        out << (i + 1 < package.events.size() ? ",\n" : "\n");
    }
    out << "  ],\n";
    out << "  \"frames\": [\n";
    for (std::size_t i = 0; i < package.frames.size(); ++i)
    {
        const BulletFrame& frame = package.frames[i];
        const CollisionBox& box = frame.collisionBox;
        out << "    {\"timeSeconds\": " << frame.timeSeconds << ", \"phase\": \""
            << ToString(frame.phase) << "\", \"phaseProgress\": " << frame.phaseProgress
            << ", \"bulletX\": " << frame.bulletX << ", \"bulletVelocityX\": "
            << frame.bulletVelocityX << ", \"box\": {\"center\": [" << box.centerX
            << ", " << box.centerY << ", " << box.centerZ << "], \"halfExtents\": ["
            << box.halfX << ", " << box.halfY << ", " << box.halfZ
            << "], \"rotationZ\": " << box.rotationZ << "}}";
        out << (i + 1 < package.frames.size() ? ",\n" : "\n");
    }
    out << "  ],\n";
    out << "  \"validity\": {\n";
    out << "    \"scope\": \"baked nominal bullet design; regenerate after changing mass, force profile, drag, geometry or sampleRate\",\n";
    out << "    \"model\": \"Jolt dynamic box on world-X slider; propellant force for propulsionDuration then drag-only coasting\",\n";
    out << "    \"interface\": \"Ignited starts the flight, MuzzleExit marks crossing muzzleX, DownrangeEnd holds at endX\"\n";
    out << "  }\n";
    out << "}\n";
    return out.str();
}

bool SaveBulletBehaviorJson(
    const BulletBehaviorPackage& package,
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
    const std::string text = SerializeBulletBehaviorJson(package);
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
