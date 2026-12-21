#include "modules/BoltModule.hpp"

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

constexpr float kBoltTargetTolerance = 0.005f;
constexpr float kPinRestTolerance = 0.004f;
constexpr float kPinImpactTolerance = 0.004f;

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

[[nodiscard]] std::uint32_t ComputeDesignHash(const BoltGroupDesign& design)
{
    std::uint32_t hash = 2166136261u;
    HashAppend(hash, design.closedX);
    HashAppend(hash, design.openX);
    HashAppend(hash, design.boltHalfX);
    HashAppend(hash, design.boltHalfY);
    HashAppend(hash, design.boltHalfZ);
    HashAppend(hash, design.boltMass);
    HashAppend(hash, design.handleLocalY);
    HashAppend(hash, design.handleHalfX);
    HashAppend(hash, design.handleHalfY);
    HashAppend(hash, design.handleHalfZ);
    HashAppend(hash, design.boltCycleSpeed);
    HashAppend(hash, design.pinRestLocalX);
    HashAppend(hash, design.pinHalfX);
    HashAppend(hash, design.pinHalfY);
    HashAppend(hash, design.pinHalfZ);
    HashAppend(hash, design.pinMass);
    HashAppend(hash, design.pinTravel);
    HashAppend(hash, design.hammerImpulse);
    HashAppend(hash, design.pinSpringStiffness);
    HashAppend(hash, design.pinSpringDamping);
    HashAppend(hash, design.sampleRate);
    return hash;
}

[[nodiscard]] bool ValidateBoltGroupDesign(
    const BoltGroupDesign& design,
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
        design.closedX,
        design.openX,
        design.boltHalfX,
        design.boltHalfY,
        design.boltHalfZ,
        design.boltMass,
        design.handleLocalY,
        design.handleHalfX,
        design.handleHalfY,
        design.handleHalfZ,
        design.boltCycleSpeed,
        design.pinRestLocalX,
        design.pinHalfX,
        design.pinHalfY,
        design.pinHalfZ,
        design.pinMass,
        design.pinTravel,
        design.hammerImpulse,
        design.pinSpringStiffness,
        design.pinSpringDamping,
    };
    for (const float value : values)
    {
        if (!std::isfinite(value))
        {
            return fail("bolt group design contains a non-finite value");
        }
    }

    if (design.sampleRate < 60 || design.sampleRate > 2000)
    {
        return fail("sampleRate must be between 60 and 2000 Hz");
    }
    if (design.closedX - design.openX <= 0.05f)
    {
        return fail("closedX must exceed openX by at least 0.05 world units");
    }
    if (design.boltHalfX <= 0.0f || design.boltHalfY <= 0.0f || design.boltHalfZ <= 0.0f
        || design.boltMass <= 0.0f)
    {
        return fail("bolt dimensions and mass must be positive");
    }
    if (design.handleHalfX <= 0.0f || design.handleHalfY <= 0.0f || design.handleHalfZ <= 0.0f)
    {
        return fail("handle proxy dimensions must be positive");
    }
    if (design.boltCycleSpeed <= 0.1f)
    {
        return fail("boltCycleSpeed must be greater than 0.1 world units/s");
    }
    if (design.pinHalfX <= 0.0f || design.pinHalfY <= 0.0f || design.pinHalfZ <= 0.0f
        || design.pinMass <= 0.0f)
    {
        return fail("firing-pin dimensions and mass must be positive");
    }
    if (design.pinTravel <= 0.005f)
    {
        return fail("firing-pin travel must be greater than 0.005 world units");
    }
    if (design.hammerImpulse <= 0.0f)
    {
        return fail("hammerImpulse must be positive");
    }
    if (design.pinSpringStiffness <= 0.0f || design.pinSpringDamping < 0.0f)
    {
        return fail("pin spring stiffness must be positive and damping non-negative");
    }
    return true;
}

[[nodiscard]] std::array<CollisionBox, kBoltGroupCollisionBoxCount>
computeBoxes(const BoltGroupDesign& design, const float boltX)
{
    std::array<CollisionBox, kBoltGroupCollisionBoxCount> boxes{};
    boxes[static_cast<int>(BoltProxyIndex::Body)] = CollisionBox{
        boltX, 1.0f, 0.0f,
        design.boltHalfX, design.boltHalfY, design.boltHalfZ, 0.0f,
    };
    boxes[static_cast<int>(BoltProxyIndex::Handle)] = CollisionBox{
        boltX, 1.0f + design.handleLocalY, 0.0f,
        design.handleHalfX, design.handleHalfY, design.handleHalfZ, 0.0f,
    };
    boxes[static_cast<int>(BoltProxyIndex::PinAtRest)] = CollisionBox{
        boltX + design.pinRestLocalX, 1.0f, 0.0f,
        design.pinHalfX, design.pinHalfY, design.pinHalfZ, 0.0f,
    };
    return boxes;
}

[[nodiscard]] CollisionBox pinBoxAtOffset(
    const BoltGroupDesign& design,
    const float pinOffset)
{
    return CollisionBox{
        design.closedX + design.pinRestLocalX + pinOffset,
        1.0f,
        0.0f,
        design.pinHalfX,
        design.pinHalfY,
        design.pinHalfZ,
        0.0f,
    };
}

} // namespace

const char* ToString(const BoltCyclePhase phase)
{
    switch (phase)
    {
    case BoltCyclePhase::Opening:
        return "Opening";
    case BoltCyclePhase::Closing:
        return "Closing";
    }
    return "Unknown";
}

const char* ToString(const PinStrikePhase phase)
{
    switch (phase)
    {
    case PinStrikePhase::Driving:
        return "Driving";
    case PinStrikePhase::Returning:
        return "Returning";
    }
    return "Unknown";
}

const char* ToString(const BoltGroupEventType type)
{
    switch (type)
    {
    case BoltGroupEventType::Opened:
        return "Opened";
    case BoltGroupEventType::Closed:
        return "Closed";
    case BoltGroupEventType::PrimerStruck:
        return "PrimerStruck";
    case BoltGroupEventType::PinReturned:
        return "PinReturned";
    }
    return "Unknown";
}

const BoltGroupEvent* BoltGroupBehaviorPackage::FindEvent(const BoltGroupEventType type) const
{
    const auto it = std::find_if(
        events.begin(),
        events.end(),
        [type](const BoltGroupEvent& event) { return event.type == type; });
    return it == events.end() ? nullptr : &*it;
}

std::array<CollisionBox, kBoltGroupCollisionBoxCount> ComputeBoltCycleCollisionBoxes(
    const BoltGroupDesign& design,
    const float boltX)
{
    return computeBoxes(design, boltX);
}

CollisionBox ComputePinStrikeCollisionBox(
    const BoltGroupDesign& design,
    const float pinOffset)
{
    return pinBoxAtOffset(design, pinOffset);
}

std::optional<BoltGroupBehaviorPackage> BakeBoltGroupBehavior(
    const BoltGroupDesign& design,
    std::string* errorMessage)
{
    if (errorMessage != nullptr)
    {
        errorMessage->clear();
    }
    if (!ValidateBoltGroupDesign(design, errorMessage))
    {
        return std::nullopt;
    }

    const auto fail = [&](const char* message) -> std::optional<BoltGroupBehaviorPackage>
    {
        if (errorMessage != nullptr)
        {
            *errorMessage = message;
        }
        return std::nullopt;
    };

    BoltGroupBehaviorPackage package{};
    package.design = design;
    package.designHash = ComputeDesignHash(design);
    package.fixedDeltaSeconds = 1.0f / static_cast<float>(design.sampleRate);
    const float delta = package.fixedDeltaSeconds;

    PhysicsWorld::Settings physicsSettings{};
    physicsSettings.fixedStepsPerSecond = design.sampleRate;
    physicsSettings.collisionSteps = 1;

    // ---------------------------------------------------------------------
    // Track 1: bolt closed -> open -> closed, on a real Jolt slider.
    // ---------------------------------------------------------------------
    {
        PhysicsWorld world{};
        if (!world.Initialize(physicsSettings))
        {
            return fail("failed to initialize the isolated bolt-cycle physics world");
        }

        unsigned int boltHandle = 0;
        if (!world.CreateSliderBody(
                design.closedX,
                design.openX,
                design.closedX,
                design.boltHalfX,
                design.boltHalfY,
                design.boltHalfZ,
                design.boltMass,
                boltHandle))
        {
            return fail("failed to create the dynamic bolt slider body");
        }

        double time = 0.0;
        const float travel = design.closedX - design.openX;
        const auto appendBoltFrame = [&](const BoltCyclePhase phase,
                                         const float progress,
                                         const float boltX,
                                         const float velocity)
        {
            BoltCycleFrame frame{};
            frame.timeSeconds = static_cast<float>(time);
            frame.phase = phase;
            frame.phaseProgress = std::clamp(progress, 0.0f, 1.0f);
            frame.boltX = boltX;
            frame.boltVelocityX = velocity;
            frame.collisionBoxes = computeBoxes(design, boltX);
            package.boltFrames.push_back(frame);
        };
        const auto appendBoltEvent = [&](const BoltGroupEventType type, const float velocity)
        {
            BoltGroupEvent event{};
            event.timeSeconds = static_cast<float>(time);
            event.type = type;
            event.velocity = velocity;
            package.events.push_back(event);
        };

        appendBoltFrame(BoltCyclePhase::Opening, 0.0f, design.closedX, 0.0f);

        const int maxLegSteps = std::max(
            design.sampleRate,
            static_cast<int>(std::ceil(
                ((travel / design.boltCycleSpeed) * 6.0f + 0.5f) * design.sampleRate)));

        bool opened = false;
        float boltX = design.closedX;
        float velocity = 0.0f;
        for (int step = 0; step < maxLegSteps; ++step)
        {
            world.SetBodyServoTarget(boltHandle, design.openX, design.boltCycleSpeed);
            world.Step(delta);
            time += delta;
            boltX = world.GetBodyPositionX(boltHandle);
            velocity = world.GetBodyVelocityX(boltHandle);
            appendBoltFrame(
                BoltCyclePhase::Opening,
                (design.closedX - boltX) / travel,
                boltX,
                velocity);
            if (std::abs(boltX - design.openX) <= kBoltTargetTolerance
                && std::abs(velocity) <= 0.6f)
            {
                opened = true;
                break;
            }
        }
        if (!opened)
        {
            return fail("bolt did not reach the open position within the expected time");
        }
        world.StopBody(boltHandle);
        appendBoltEvent(BoltGroupEventType::Opened, velocity);

        bool closed = false;
        for (int step = 0; step < maxLegSteps; ++step)
        {
            world.SetBodyServoTarget(boltHandle, design.closedX, design.boltCycleSpeed);
            world.Step(delta);
            time += delta;
            boltX = world.GetBodyPositionX(boltHandle);
            velocity = world.GetBodyVelocityX(boltHandle);
            appendBoltFrame(
                BoltCyclePhase::Closing,
                (boltX - design.openX) / travel,
                boltX,
                velocity);
            if (std::abs(boltX - design.closedX) <= kBoltTargetTolerance
                && std::abs(velocity) <= 0.6f)
            {
                closed = true;
                break;
            }
        }
        if (!closed)
        {
            return fail("bolt did not return to the closed position within the expected time");
        }
        world.StopBody(boltHandle);
        appendBoltEvent(BoltGroupEventType::Closed, velocity);
        package.boltTrackDurationSeconds = static_cast<float>(time);
    }

    // ---------------------------------------------------------------------
    // Track 2: firing pin launched by hammer impulse, resisted by a return
    // spring. The pin lives in its own relative-to-bolt slider world.
    // ---------------------------------------------------------------------
    {
        PhysicsWorld world{};
        if (!world.Initialize(physicsSettings))
        {
            return fail("failed to initialize the isolated firing-pin physics world");
        }

        unsigned int pinHandle = 0;
        if (!world.CreateSliderBody(
                0.0f,
                0.0f,
                design.pinTravel,
                design.pinHalfX,
                design.pinHalfY,
                design.pinHalfZ,
                design.pinMass,
                pinHandle))
        {
            return fail("failed to create the dynamic firing-pin slider body");
        }

        double time = 0.0;
        const auto appendPinFrame = [&](const PinStrikePhase phase,
                                        const float progress,
                                        const float pinOffset,
                                        const float pinVelocity)
        {
            PinStrikeFrame frame{};
            frame.timeSeconds = static_cast<float>(time);
            frame.phase = phase;
            frame.phaseProgress = std::clamp(progress, 0.0f, 1.0f);
            frame.pinOffset = pinOffset;
            frame.pinVelocity = pinVelocity;
            frame.pinCollisionBox = pinBoxAtOffset(design, pinOffset);
            package.pinFrames.push_back(frame);
        };
        const auto appendPinEvent = [&](const BoltGroupEventType type, const float velocity)
        {
            BoltGroupEvent event{};
            event.timeSeconds = static_cast<float>(time);
            event.type = type;
            event.velocity = velocity;
            package.events.push_back(event);
        };

        const float launchVelocity = design.hammerImpulse / design.pinMass;
        appendPinFrame(PinStrikePhase::Driving, 0.0f, 0.0f, launchVelocity);
        world.AddBodyImpulseX(pinHandle, design.hammerImpulse);

        bool primerStruck = false;
        const int maxPinSteps = std::max(design.sampleRate, design.sampleRate * 2);
        for (int step = 0; step < maxPinSteps; ++step)
        {
            const float xBefore = world.GetBodyPositionX(pinHandle);
            const float vBefore = world.GetBodyVelocityX(pinHandle);
            world.AddBodyForceX(
                pinHandle,
                -design.pinSpringStiffness * xBefore - design.pinSpringDamping * vBefore);
            world.Step(delta);
            time += delta;
            const float xAfter = world.GetBodyPositionX(pinHandle);
            const float vAfter = world.GetBodyVelocityX(pinHandle);

            if (xAfter >= design.pinTravel - kPinImpactTolerance && vBefore > 0.5f)
            {
                package.primerImpactVelocity = vBefore;
                appendPinFrame(PinStrikePhase::Returning, 0.0f, xAfter, vAfter);
                appendPinEvent(BoltGroupEventType::PrimerStruck, vBefore);
                primerStruck = true;
                break;
            }
            appendPinFrame(
                PinStrikePhase::Driving,
                xAfter / design.pinTravel,
                xAfter,
                vAfter);
        }
        if (!primerStruck)
        {
            return fail("firing pin did not reach the primer stop within two seconds");
        }

        bool returned = false;
        const int maxReturnSteps = std::max(design.sampleRate, design.sampleRate * 2);
        for (int step = 0; step < maxReturnSteps; ++step)
        {
            const float xBefore = world.GetBodyPositionX(pinHandle);
            const float vBefore = world.GetBodyVelocityX(pinHandle);
            world.AddBodyForceX(
                pinHandle,
                -design.pinSpringStiffness * xBefore - design.pinSpringDamping * vBefore);
            world.Step(delta);
            time += delta;
            const float xAfter = world.GetBodyPositionX(pinHandle);
            const float vAfter = world.GetBodyVelocityX(pinHandle);
            appendPinFrame(
                PinStrikePhase::Returning,
                1.0f - xAfter / design.pinTravel,
                xAfter,
                vAfter);
            if (xAfter <= kPinRestTolerance && std::abs(vAfter) <= 0.5f)
            {
                returned = true;
                appendPinEvent(BoltGroupEventType::PinReturned, vAfter);
                break;
            }
        }
        if (!returned)
        {
            return fail("firing pin did not return to its rest stop within two seconds");
        }
        package.pinTrackDurationSeconds = static_cast<float>(time);
    }

    return package;
}

std::string SerializeBoltGroupBehaviorJson(const BoltGroupBehaviorPackage& package)
{
    const BoltGroupDesign& design = package.design;
    std::ostringstream out;
    out << std::fixed << std::setprecision(6);

    out << "{\n";
    out << "  \"format\": \"" << BoltGroupBehaviorPackage::kFormat << "\",\n";
    out << "  \"version\": " << BoltGroupBehaviorPackage::kVersion << ",\n";
    out << "  \"designHash\": \"0x" << std::hex << std::setw(8) << std::setfill('0')
        << package.designHash << std::dec << "\",\n";
    out << "  \"solver\": {\"fixedDeltaSeconds\": " << package.fixedDeltaSeconds
        << ", \"sampleRate\": " << design.sampleRate << "},\n";
    out << "  \"design\": {\n";
    out << "    \"closedX\": " << design.closedX << ",\n";
    out << "    \"openX\": " << design.openX << ",\n";
    out << "    \"boltMass\": " << design.boltMass << ",\n";
    out << "    \"boltCycleSpeed\": " << design.boltCycleSpeed << ",\n";
    out << "    \"pinMass\": " << design.pinMass << ",\n";
    out << "    \"pinTravel\": " << design.pinTravel << ",\n";
    out << "    \"hammerImpulse\": " << design.hammerImpulse << ",\n";
    out << "    \"pinSpringStiffness\": " << design.pinSpringStiffness << ",\n";
    out << "    \"pinSpringDamping\": " << design.pinSpringDamping << "\n";
    out << "  },\n";
    out << "  \"tracks\": {\n";
    out << "    \"bolt\": {\"durationSeconds\": " << package.boltTrackDurationSeconds
        << ", \"frameCount\": " << package.boltFrames.size()
        << ", \"proxies\": [\"bolt_body\", \"bolt_handle\", \"pin_at_rest\"]},\n";
    out << "    \"pin\": {\"durationSeconds\": " << package.pinTrackDurationSeconds
        << ", \"frameCount\": " << package.pinFrames.size()
        << ", \"primerImpactVelocity\": " << package.primerImpactVelocity
        << ", \"proxies\": [\"pin\"]}\n";
    out << "  },\n";

    out << "  \"events\": [\n";
    for (std::size_t i = 0; i < package.events.size(); ++i)
    {
        const BoltGroupEvent& event = package.events[i];
        out << "    {\"type\": \"" << ToString(event.type) << "\", \"timeSeconds\": "
            << event.timeSeconds << ", \"velocity\": " << event.velocity << "}";
        out << (i + 1 < package.events.size() ? ",\n" : "\n");
    }
    out << "  ],\n";

    out << "  \"boltFrames\": [\n";
    for (std::size_t i = 0; i < package.boltFrames.size(); ++i)
    {
        const BoltCycleFrame& frame = package.boltFrames[i];
        out << "    {\"timeSeconds\": " << frame.timeSeconds << ", \"phase\": \""
            << ToString(frame.phase) << "\", \"phaseProgress\": " << frame.phaseProgress
            << ", \"boltX\": " << frame.boltX << ", \"boltVelocityX\": "
            << frame.boltVelocityX << ", \"boxes\": [";
        for (int boxIndex = 0; boxIndex < kBoltGroupCollisionBoxCount; ++boxIndex)
        {
            const CollisionBox& box = frame.collisionBoxes[static_cast<std::size_t>(boxIndex)];
            out << "{\"center\": [" << box.centerX << ", " << box.centerY << ", "
                << box.centerZ << "], \"halfExtents\": [" << box.halfX << ", "
                << box.halfY << ", " << box.halfZ << "], \"rotationZ\": "
                << box.rotationZ << "}";
            if (boxIndex + 1 < kBoltGroupCollisionBoxCount)
            {
                out << ", ";
            }
        }
        out << "]}";
        out << (i + 1 < package.boltFrames.size() ? ",\n" : "\n");
    }
    out << "  ],\n";

    out << "  \"pinFrames\": [\n";
    for (std::size_t i = 0; i < package.pinFrames.size(); ++i)
    {
        const PinStrikeFrame& frame = package.pinFrames[i];
        const CollisionBox& box = frame.pinCollisionBox;
        out << "    {\"timeSeconds\": " << frame.timeSeconds << ", \"phase\": \""
            << ToString(frame.phase) << "\", \"phaseProgress\": " << frame.phaseProgress
            << ", \"pinOffset\": " << frame.pinOffset << ", \"pinVelocity\": "
            << frame.pinVelocity << ", \"box\": {\"center\": [" << box.centerX << ", "
            << box.centerY << ", " << box.centerZ << "], \"halfExtents\": ["
            << box.halfX << ", " << box.halfY << ", " << box.halfZ
            << "], \"rotationZ\": " << box.rotationZ << "}}";
        out << (i + 1 < package.pinFrames.size() ? ",\n" : "\n");
    }
    out << "  ],\n";

    out << "  \"validity\": {\n";
    out << "    \"scope\": \"baked nominal bolt-group design; regenerate when geometry, mass, spring, impulse or sampleRate changes\",\n";
    out << "    \"boltModel\": \"Jolt dynamic box on prismatic X slider, velocity servo for opening/closing\",\n";
    out << "    \"pinModel\": \"Jolt dynamic box on relative X slider; impulse hammer blow + spring/damper return\",\n";
    out << "    \"interface\": \"pin tail geometry is supplied by the caller; PrimerStruck is the firing event\"\n";
    out << "  }\n";
    out << "}\n";
    return out.str();
}

bool SaveBoltGroupBehaviorJson(
    const BoltGroupBehaviorPackage& package,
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

    const std::string text = SerializeBoltGroupBehaviorJson(package);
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
