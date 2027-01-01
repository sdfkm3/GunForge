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

std::optional<HammerBehaviorPackage> BakeBlueprintHammerBehaviorFromAssembly(
    const PaintedPartAssembly& source, const int hammerPartId, const float springStiffness,
    const float springDamping, const float cockingSweepRadians, const float holdSeconds,
    const float settleSeconds, HammerDesign* outDesign, std::string* errorMessage)
{
    const auto fail = [&](const std::string& message) -> std::optional<HammerBehaviorPackage> {
        if (errorMessage != nullptr) *errorMessage = message;
        return std::nullopt;
    };
    if (errorMessage != nullptr) errorMessage->clear();
    if (!std::isfinite(cockingSweepRadians) || cockingSweepRadians < 0.2f
        || cockingSweepRadians >= 3.13f || !std::isfinite(springStiffness)
        || springStiffness <= 0.0f || !std::isfinite(springDamping) || springDamping < 0.0f
        || !std::isfinite(holdSeconds) || holdSeconds < 0.0f
        || !std::isfinite(settleSeconds) || settleSeconds < 0.0f)
    {
        return fail("蓝图击锤参数无效：待击行程需 0.2..3.13 rad、弹簧刚度>0、阻尼/保持/稳定时间>=0");
    }
    const std::vector<PaintedGunPart> parts = source.GetParts();
    const PaintedGunPart* hammer = nullptr;
    for (const PaintedGunPart& part : parts) if (part.id == hammerPartId) hammer = &part;
    if (hammer == nullptr) return fail("找不到当前选中的蓝图击锤零件");
    if (hammer->boxes.empty()) return fail("击锤零件需要至少一个碰撞箱才能参与 Jolt 求解");
    if (hammer->fixed) return fail("击锤零件被勾选为“固定”，不会摆动；请取消固定");
    int pivotEndpoint = 0;
    for (const PaintedConnection& c : source.GetConnections())
    {
        if (c.enabled && c.kind == PaintedConnectionKind::Hinge
            && c.partA == hammerPartId && c.partB == 0)
        {
            pivotEndpoint = c.endpointA;
            break;
        }
    }
    if (pivotEndpoint == 0) return fail("击锤零件需要一个机架铰链（端点 A 固定到机架）作为枢轴");
    float poseX = 0, poseY = 0, poseAngle = 0;
    (void)source.GetPartPose(hammerPartId, poseX, poseY, poseAngle);
    if (std::abs(poseAngle) > 0.003f)
    {
        return fail("请先把设计姿态重置为初始静止姿态（先点“重置零件姿态”）");
    }
    float pivotX = 0, pivotY = 0;
    (void)source.GetEndpointWorld(hammerPartId, pivotEndpoint, pivotX, pivotY);
    int headEndpoint = 0;
    float headX = 0, headY = 0, bestLength = 0;
    for (const PaintEndpoint& e : hammer->endpoints)
    {
        if (e.id == pivotEndpoint) continue;
        float ex = 0, ey = 0;
        (void)source.GetEndpointWorld(hammerPartId, e.id, ex, ey);
        const float d = std::hypot(ex - pivotX, ey - pivotY);
        if (d > bestLength) { bestLength = d; headEndpoint = e.id; headX = ex; headY = ey; }
    }
    if (headEndpoint == 0 || bestLength < 0.05f)
    {
        return fail("请在击锤零件上放一个离枢轴至少 0.05 m 的端点作为击锤头/撞击点");
    }
    const HammerDesign defaultStation{};
    const float offsetX = defaultStation.pivotX - pivotX;
    const float offsetY = defaultStation.pivotY - pivotY;
    HammerDesign design{};
    design.pivotX = defaultStation.pivotX;
    design.pivotY = defaultStation.pivotY;
    design.length = bestLength;
    design.halfHeight = std::clamp(hammer->boxes.front().halfHeight, 0.02f, 0.15f);
    design.halfDepth = 0.08f;
    design.mass = std::clamp(hammer->mass, 0.02f, 2.0f);
    design.restAngle = std::atan2(headY - pivotY, headX - pivotX);
    design.cockedAngle = design.restAngle + cockingSweepRadians;
    if (design.cockedAngle > 3.135f)
    {
        return fail("击锤静止方向+待击行程超过 Jolt 铰链上限；请调整击锤朝向或减小待击行程");
    }
    design.springStiffness = springStiffness;
    design.springDamping = springDamping;
    design.cockingSpeed = 7.0f;
    design.holdSeconds = holdSeconds;
    design.settleSeconds = settleSeconds;
    design.sampleRate = 480;
    std::string bakeError;
    auto baked = BakeHammerBehavior(design, &bakeError);
    if (!baked) return fail("蓝图击锤物理解算失败：" + bakeError);
    baked->usesBlueprintShape = true;
    baked->blueprintPivotX = design.pivotX;
    baked->blueprintPivotY = design.pivotY;
    for (BlueprintShape shape : hammer->shapes)
    {
        shape.startX += offsetX; shape.startY += offsetY;
        shape.endX += offsetX; shape.endY += offsetY;
        baked->blueprintShapes.push_back(shape);
    }
    for (PaintCollisionBox box : hammer->boxes)
    {
        box.centerX += offsetX; box.centerY += offsetY;
        baked->blueprintBoxes.push_back(box);
    }
    if (outDesign != nullptr) *outDesign = design;
    return baked;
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
