#include "modules/TriggerModule.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <system_error>
#include <type_traits>
#include <unordered_map>
#include <utility>

#include "physics/PhysicsWorld.hpp"
#include "modules/PaintedPartAssembly.hpp"

namespace gunforge
{

namespace
{

constexpr float kTriggerTargetTolerance = 0.005f;

struct TriggerFillPoint
{
    float x = 0.0f;
    float y = 0.0f;
};

float TriggerFillCross(const TriggerFillPoint a, const TriggerFillPoint b,
    const TriggerFillPoint c)
{
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

void BuildTriggerFillArtwork(const PaintedGunPart& part, const float offsetX,
    const float offsetY, TriggerBehaviorPackage& package)
{
    package.blueprintFillPolygon.clear();
    package.blueprintFillTriangles.clear();
    if (part.shapes.size() < 3) return;
    std::vector<TriggerFillPoint> outline;
    const BlueprintShape& first = part.shapes.front();
    if (first.type != BlueprintShapeType::Line) return;
    outline.push_back({first.startX, first.startY});
    TriggerFillPoint current{first.startX, first.startY};
    for (const BlueprintShape& shape : part.shapes)
    {
        if (shape.type != BlueprintShapeType::Line) return;
        if (std::hypot(shape.startX - current.x, shape.startY - current.y) > 0.01f) return;
        outline.push_back({shape.endX, shape.endY});
        current = {shape.endX, shape.endY};
    }
    if (outline.size() < 4
        || std::hypot(outline.back().x - outline.front().x,
               outline.back().y - outline.front().y) > 0.01f)
    {
        return;
    }
    outline.pop_back();
    if (outline.size() < 3) return;
    float twiceArea = 0.0f;
    for (std::size_t i = 0; i < outline.size(); ++i)
    {
        const TriggerFillPoint& a = outline[i];
        const TriggerFillPoint& b = outline[(i + 1) % outline.size()];
        twiceArea += a.x * b.y - b.x * a.y;
    }
    if (std::abs(twiceArea) < 1.0e-6f) return;
    if (twiceArea < 0.0f) std::reverse(outline.begin(), outline.end());

    std::vector<int> remaining(outline.size());
    for (std::size_t i = 0; i < remaining.size(); ++i) remaining[i] = static_cast<int>(i);
    std::vector<std::array<int, 3>> triangles;
    int guard = 0;
    while (remaining.size() > 3 && guard++ < 10000)
    {
        bool clipped = false;
        for (std::size_t i = 0; i < remaining.size(); ++i)
        {
            const int ia = remaining[(i + remaining.size() - 1) % remaining.size()];
            const int ib = remaining[i];
            const int ic = remaining[(i + 1) % remaining.size()];
            const TriggerFillPoint a = outline[static_cast<std::size_t>(ia)];
            const TriggerFillPoint b = outline[static_cast<std::size_t>(ib)];
            const TriggerFillPoint c = outline[static_cast<std::size_t>(ic)];
            if (TriggerFillCross(a, b, c) <= 1.0e-8f) continue;
            bool hasInside = false;
            for (const int other : remaining)
            {
                if (other == ia || other == ib || other == ic) continue;
                const TriggerFillPoint p = outline[static_cast<std::size_t>(other)];
                const float d1 = TriggerFillCross(a, b, p);
                const float d2 = TriggerFillCross(b, c, p);
                const float d3 = TriggerFillCross(c, a, p);
                if (d1 >= -1.0e-7f && d2 >= -1.0e-7f && d3 >= -1.0e-7f)
                {
                    hasInside = true;
                    break;
                }
            }
            if (hasInside) continue;
            triangles.push_back({ia, ib, ic});
            remaining.erase(remaining.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) return;
    }
    if (remaining.size() != 3) return;
    triangles.push_back({remaining[0], remaining[1], remaining[2]});
    for (const TriggerFillPoint& point : outline)
    {
        package.blueprintFillPolygon.push_back({point.x + offsetX, point.y + offsetY});
    }
    package.blueprintFillTriangles = std::move(triangles);
}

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

TriggerDesign MakeBlueprintTriggerDesign()
{
    TriggerDesign design{};
    design.pivotX = -0.85f;
    design.pivotY = 0.66f;
    design.length = 0.40f;
    design.halfHeight = 0.04f;
    design.halfDepth = 0.06f;
    design.mass = 0.80f;
    // Axis-aligned blueprint rest pose: the drawn trigger plate extends +X
    // from its frame pivot. The finger pulls clockwise to -0.34 rad (~-19 deg).
    design.restAngle = 0.0f;
    design.pulledAngle = -0.34f;
    design.pullSpeed = 8.0f;
    design.returnSpeed = 10.0f;
    design.breakProgress = 0.35f;
    design.sampleRate = 480;
    return design;
}

std::optional<TriggerBehaviorPackage> BakeBlueprintTriggerBehavior(
    const TriggerDesign& profile, std::string* errorMessage)
{
    const auto fail = [&](const std::string& message) -> std::optional<TriggerBehaviorPackage> {
        if (errorMessage != nullptr) *errorMessage = message;
        return std::nullopt;
    };
    if (errorMessage != nullptr) errorMessage->clear();
    if (!ValidateTriggerDesign(profile, errorMessage)) return std::nullopt;
    if (std::abs(profile.restAngle) > 0.001f)
    {
        return fail("blueprint trigger profile must be drawn axis-aligned with restAngle = 0");
    }
    if (profile.sampleRate != 480)
    {
        return fail("blueprint trigger bake currently requires sampleRate = 480 Hz");
    }
    constexpr float kDelta = 1.0f / 480.0f;
    PaintedPartAssembly simulation;
    std::string initError;
    if (!simulation.Initialize(&initError))
    {
        return fail("blueprint trigger world init failed: " + initError);
    }
    simulation.SetGravityScale(0.0f);

    // 1. Hand-drawn trigger plate: a blueprint rectangle, a user collision box,
    //    two endpoints and a hinge to the fixed frame.
    const int triggerPart = simulation.AddPart("蓝图扳机片");
    if (triggerPart == 0) return fail("failed to create blueprint trigger part");
    (void)simulation.AddBlueprintRectangle(
        triggerPart, profile.pivotX, profile.pivotY - profile.halfHeight,
        profile.pivotX + profile.length, profile.pivotY + profile.halfHeight);
    if (simulation.AddCollisionBox(triggerPart,
            profile.pivotX + profile.length * 0.5f, profile.pivotY,
            profile.length * 0.5f, profile.halfHeight) == 0)
    {
        return fail("failed to create trigger plate collision box");
    }
    (void)simulation.SetPartMass(triggerPart, profile.mass);
    const int pivotEndpoint = simulation.AddEndpoint(triggerPart, profile.pivotX, profile.pivotY);
    const int tipEndpoint = simulation.AddEndpoint(
        triggerPart, profile.pivotX + profile.length, profile.pivotY);
    if (pivotEndpoint == 0 || tipEndpoint == 0
        || simulation.ConnectHinge(triggerPart, pivotEndpoint, 0, 0) == 0)
    {
        return fail("failed to hinge the drawn trigger plate to the frame");
    }

    // 2. Drawn fixed spring seat above the trigger tip + real axial spring.
    const float anchorX = profile.pivotX + profile.length;
    const float anchorY = profile.pivotY + profile.length * 0.45f;
    const int springSeat = simulation.AddPart("固定弹簧座");
    (void)simulation.AddBlueprintRectangle(
        springSeat, anchorX - 0.05f, anchorY, anchorX + 0.05f, anchorY + 0.06f);
    (void)simulation.AddCollisionBox(springSeat, anchorX, anchorY + 0.03f, 0.05f, 0.03f);
    (void)simulation.SetPartFixed(springSeat, true);
    const int anchorEndpoint = simulation.AddEndpoint(springSeat, anchorX, anchorY);
    const int returnSpring = simulation.ConnectSpring(
        triggerPart, tipEndpoint, springSeat, anchorEndpoint,
        profile.length * 0.45f, profile.mass * 110.0f, profile.mass * 9.0f);
    if (returnSpring == 0)
    {
        return fail("failed to create blueprint trigger return spring");
    }

    TriggerBehaviorPackage package;
    package.design = profile;
    package.fixedDeltaSeconds = kDelta;
    package.designHash = ComputeDesignHash(profile);
    package.breakAngle = profile.restAngle
        + (profile.pulledAngle - profile.restAngle) * profile.breakProgress;
    auto appendFrame = [&](const TriggerPhase phase, const float progress,
                         const float angle, const float omega) {
        TriggerFrame frame;
        frame.timeSeconds = static_cast<float>(package.frames.size()) * kDelta;
        frame.phase = phase;
        frame.phaseProgress = std::clamp(progress, 0.0f, 1.0f);
        frame.angle = angle;
        frame.angularVelocity = omega;
        frame.collisionBoxes = ComputeTriggerCollisionBoxes(profile, angle);
        package.frames.push_back(frame);
    };
    auto appendEvent = [&](const TriggerEventType type, const float omega) {
        TriggerEvent event;
        event.timeSeconds = static_cast<float>(package.frames.size() - 1) * kDelta;
        event.type = type;
        event.angularVelocity = omega;
        package.events.push_back(event);
    };

    appendFrame(TriggerPhase::Pulling, 0.0f, profile.restAngle, 0.0f);
    simulation.SetRunning(true);
    float previousAngle = profile.restAngle;
    float angle = profile.restAngle;
    double time = 0.0;
    bool breakLogged = false;
    bool pulled = false;
    const float fingerForce = profile.mass * 20.0f; // N at the trigger tip
    for (int step = 0; step < profile.sampleRate * 2; ++step)
    {
        float tipX = 0.0f, tipY = 0.0f;
        (void)simulation.GetEndpointWorld(triggerPart, tipEndpoint, tipX, tipY);
        (void)simulation.SetExternalForceAtPoint(triggerPart, tipX, tipY, 0.0f, -fingerForce);
        simulation.Advance(kDelta);
        time += kDelta;
        float originX = 0.0f, originY = 0.0f, poseAngle = 0.0f;
        (void)simulation.GetPartPose(triggerPart, originX, originY, poseAngle);
        angle = poseAngle;
        const float omega = (angle - previousAngle) / kDelta;
        previousAngle = angle;
        const float progress = (profile.restAngle - angle)
            / (profile.restAngle - profile.pulledAngle);
        appendFrame(TriggerPhase::Pulling, progress, angle, omega);
        if (!breakLogged && angle <= package.breakAngle)
        {
            appendEvent(TriggerEventType::Break, omega);
            breakLogged = true;
        }
        if (angle <= profile.pulledAngle)
        {
            pulled = true;
            appendEvent(TriggerEventType::Pulled, omega);
            package.pullDurationSeconds = static_cast<float>(time);
            break;
        }
    }
    if (!breakLogged) return fail("blueprint trigger never crossed its break angle");
    if (!pulled)
    {
        return fail("blueprint trigger did not reach the pulled angle (reached "
            + std::to_string(angle) + " rad, breakLogged=" + (breakLogged ? "true" : "false") + ")");
    }

    // 3. Release the fingertip force; only the painted return spring drives
    //    the trigger back. Sample the entire spring-damped return.
    simulation.ClearExternalForces();
    bool returned = false;
    for (int step = 0; step < profile.sampleRate * 3; ++step)
    {
        simulation.Advance(kDelta);
        time += kDelta;
        float originX = 0.0f, originY = 0.0f, poseAngle = 0.0f;
        (void)simulation.GetPartPose(triggerPart, originX, originY, poseAngle);
        angle = poseAngle;
        const float omega = (angle - previousAngle) / kDelta;
        previousAngle = angle;
        const float progress = (angle - profile.pulledAngle)
            / (profile.restAngle - profile.pulledAngle);
        appendFrame(TriggerPhase::Returning, progress, angle, omega);
        if (angle >= profile.restAngle - 0.006f && std::abs(omega) <= 0.8f)
        {
            returned = true;
            appendEvent(TriggerEventType::Reset, omega);
            break;
        }
    }
    if (!returned) return fail("blueprint spring did not return the trigger to rest");
    package.returnDurationSeconds =
        static_cast<float>(time) - package.pullDurationSeconds;
    package.durationSeconds = static_cast<float>(time);
    return package;
}

std::optional<TriggerBehaviorPackage> BakeBlueprintTriggerBehaviorFromAssembly(
    const PaintedPartAssembly& source, const int triggerPartId, const int pressEndpointId,
    const float pullMagnitudeRadians, const float breakProgress,
    const float fingerForceNewtons, TriggerDesign* outDesign, std::string* errorMessage,
    TriggerBakeDiagnostics* outDiagnostics)
{
    const auto fail = [&](const std::string& message) -> std::optional<TriggerBehaviorPackage> {
        if (errorMessage != nullptr) *errorMessage = message;
        return std::nullopt;
    };
    if (errorMessage != nullptr) errorMessage->clear();
    if (outDiagnostics != nullptr)
    {
        *outDiagnostics = TriggerBakeDiagnostics{};
        outDiagnostics->triggerPartId = triggerPartId;
    }
    if (!std::isfinite(pullMagnitudeRadians) || pullMagnitudeRadians < 0.02f
        || pullMagnitudeRadians > 1.8f || !std::isfinite(breakProgress)
        || breakProgress <= 0.05f || breakProgress >= 0.95f
        || !std::isfinite(fingerForceNewtons) || fingerForceNewtons <= 0.0f)
    {
        return fail("蓝图扳机参数无效：扣压角 0.02..1.8 rad、Break进度 0.06..0.94、指尖力需大于0");
    }

    const std::vector<PaintedGunPart> sourceParts = source.GetParts();
    const std::vector<PaintedConnection> sourceConnections = source.GetConnections();
    const PaintedGunPart* triggerSource = nullptr;
    for (const PaintedGunPart& part : sourceParts)
    {
        if (part.id == triggerPartId) triggerSource = &part;
    }
    if (triggerSource == nullptr) return fail("找不到当前选中的蓝图扳机零件");
    if (outDiagnostics != nullptr)
    {
        outDiagnostics->triggerPartFound = true;
        outDiagnostics->hasCollisionBoxes = !triggerSource->boxes.empty();
    }
    if (triggerSource->boxes.empty()) return fail("扳机零件需要至少一个碰撞箱才能参与 Jolt 求解");
    if (triggerSource->fixed)
    {
        return fail("扳机零件被勾选为“固定”，不会转动；请取消该零件的固定勾选（固定的是弹簧座，不是扳机片）");
    }
    if (outDiagnostics != nullptr) outDiagnostics->triggerMovable = true;
    int pivotEndpointId = 0;
    for (const PaintedConnection& connection : sourceConnections)
    {
        if (connection.enabled && connection.kind == PaintedConnectionKind::Hinge
            && connection.partA == triggerPartId && connection.partB == 0)
        {
            pivotEndpointId = connection.endpointA;
            break;
        }
    }
    if (pivotEndpointId == 0)
    {
        return fail("扳机零件需要一个机架铰链（端点 A 固定到机架）作为枢轴");
    }
    if (outDiagnostics != nullptr) outDiagnostics->hasFrameHinge = true;
    bool hasReturnSpring = false;
    for (const PaintedConnection& connection : sourceConnections)
    {
        if (connection.enabled && connection.kind == PaintedConnectionKind::Spring
            && (connection.partA == triggerPartId || connection.partB == triggerPartId))
        {
            hasReturnSpring = true;
            break;
        }
    }
    if (!hasReturnSpring)
    {
        return fail("扳机零件需要连接一个启用的回位弹簧（另一端接固定机架零件）");
    }
    if (outDiagnostics != nullptr) outDiagnostics->hasReturnSpring = true;
    float poseX = 0.0f, poseY = 0.0f, poseAngle = 0.0f;
    (void)source.GetPartPose(triggerPartId, poseX, poseY, poseAngle);
    if (std::abs(poseAngle) > 0.003f)
    {
        return fail("请先把设计姿态重置为初始静止姿态（当前零件已转动，需先点“重置零件姿态”）");
    }
    if (outDiagnostics != nullptr) outDiagnostics->restPoseValid = true;
    float pivotX = 0.0f, pivotY = 0.0f;
    (void)source.GetEndpointWorld(triggerPartId, pivotEndpointId, pivotX, pivotY);
    int chosenPressEndpoint = pressEndpointId;
    float pressX = 0.0f, pressY = 0.0f;
    float bestDistance = 0.0f;
    for (const PaintEndpoint& endpoint : triggerSource->endpoints)
    {
        float ex = 0.0f, ey = 0.0f;
        (void)source.GetEndpointWorld(triggerPartId, endpoint.id, ex, ey);
        const float distance = std::hypot(ex - pivotX, ey - pivotY);
        if (pressEndpointId != 0 && endpoint.id == pressEndpointId)
        {
            chosenPressEndpoint = endpoint.id;
            pressX = ex;
            pressY = ey;
            bestDistance = distance;
        }
        else if (pressEndpointId == 0 && endpoint.id != pivotEndpointId && distance > bestDistance)
        {
            chosenPressEndpoint = endpoint.id;
            pressX = ex;
            pressY = ey;
            bestDistance = distance;
        }
    }
    if (chosenPressEndpoint == 0 || chosenPressEndpoint == pivotEndpointId
        || bestDistance < 0.05f)
    {
        return fail("按压端点无效：请给扳机零件加一个离枢轴至少 0.05 m 的端点");
    }
    if (outDiagnostics != nullptr)
    {
        outDiagnostics->pressEndpointValid = true;
        outDiagnostics->pivotEndpointId = pivotEndpointId;
        outDiagnostics->pressEndpointId = chosenPressEndpoint;
        outDiagnostics->pivotX = pivotX;
        outDiagnostics->pivotY = pivotY;
        outDiagnostics->pressX = pressX;
        outDiagnostics->pressY = pressY;
        outDiagnostics->leverLength = bestDistance;
    }

    TriggerDesign profile = MakeBlueprintTriggerDesign();
    // Place the designed trigger on the prototype's trigger station. The
    // blueprint canvas is a free design area, so authored coordinates are
    // rebased to the canonical prototype hinge while keeping the drawn shape
    // and lever vector relative to the pivot unchanged.
    const TriggerDesign prototypeStation{};
    const float blueprintOffsetX = prototypeStation.pivotX - pivotX;
    const float blueprintOffsetY = prototypeStation.pivotY - pivotY;
    profile.pivotX = prototypeStation.pivotX;
    profile.pivotY = prototypeStation.pivotY;
    profile.length = bestDistance;
    profile.halfHeight = std::clamp(triggerSource->boxes.front().halfHeight, 0.02f, 0.12f);
    profile.halfDepth = 0.06f;
    profile.mass = std::clamp(triggerSource->mass, 0.02f, 1.5f);
    profile.restAngle = std::atan2(pressY - pivotY, pressX - pivotX);
    profile.pulledAngle = profile.restAngle - pullMagnitudeRadians;
    profile.breakProgress = breakProgress;
    profile.pullSpeed = 8.0f;
    profile.returnSpeed = 10.0f;
    profile.sampleRate = 480;
    if (!ValidateTriggerDesign(profile, errorMessage)) return std::nullopt;
    if (outDiagnostics != nullptr)
    {
        outDiagnostics->profileValid = true;
        outDiagnostics->restAngle = profile.restAngle;
        outDiagnostics->pulledAngle = profile.pulledAngle;
        outDiagnostics->breakAngle = profile.restAngle
            + (profile.pulledAngle - profile.restAngle) * profile.breakProgress;
        outDiagnostics->deepestAngle = profile.restAngle;
    }

    // Re-instantiate the authored blueprint assembly in an isolated solver.
    PaintedPartAssembly simulation;
    std::string initError;
    if (!simulation.Initialize(&initError))
    {
        return fail("蓝图扳机求解世界初始化失败: " + initError);
    }
    if (outDiagnostics != nullptr)
    {
        outDiagnostics->readyToSimulate = true;
        outDiagnostics->simulated = true;
    }
    simulation.SetGravityScale(0.0f);
    std::unordered_map<int, int> partMap;
    std::map<std::pair<int, int>, int> endpointMap;
    for (const PaintedGunPart& part : sourceParts)
    {
        const int newPart = simulation.AddPart(part.name);
        if (newPart == 0) return fail("无法复制蓝图扳机零件");
        partMap[part.id] = newPart;
        (void)simulation.SetPartMass(newPart, part.mass);
        (void)simulation.SetPartFixed(newPart, part.fixed);
        for (const BlueprintShape& shape : part.shapes)
        {
            int shapeId = 0;
            if (shape.type == BlueprintShapeType::Line)
            {
                shapeId = simulation.AddBlueprintLine(newPart,
                    shape.startX, shape.startY, shape.endX, shape.endY);
            }
            else if (shape.type == BlueprintShapeType::Rectangle)
            {
                shapeId = simulation.AddBlueprintRectangle(newPart,
                    shape.startX, shape.startY, shape.endX, shape.endY);
            }
            else if (shape.type == BlueprintShapeType::Circle)
            {
                shapeId = simulation.AddBlueprintCircle(newPart, shape.startX, shape.startY,
                    std::hypot(shape.endX - shape.startX, shape.endY - shape.startY));
            }
            else
            {
                shapeId = simulation.AddBlueprintArc(newPart, shape.startX, shape.startY,
                    std::hypot(shape.endX - shape.startX, shape.endY - shape.startY),
                    std::atan2(shape.endY - shape.startY, shape.endX - shape.startX),
                    shape.sweepAngle);
            }
            if (shapeId == 0) return fail("复制蓝图扳机图元失败");
        }
        for (const PaintCollisionBox& box : part.boxes)
        {
            if (simulation.AddCollisionBox(newPart, box.centerX, box.centerY,
                    box.halfWidth, box.halfHeight) == 0)
            {
                return fail("复制蓝图扳机碰撞箱失败");
            }
        }
        for (const PaintEndpoint& endpoint : part.endpoints)
        {
            const int newEndpoint = simulation.AddEndpoint(newPart, endpoint.x, endpoint.y);
            if (newEndpoint == 0) return fail("复制蓝图扳机端点失败");
            endpointMap[{part.id, endpoint.id}] = newEndpoint;
        }
    }
    for (const PaintedConnection& connection : sourceConnections)
    {
        const auto partA = partMap.find(connection.partA);
        if (partA == partMap.end()) continue;
        auto endpointA = endpointMap.find({connection.partA, connection.endpointA});
        if (endpointA == endpointMap.end()) continue;
        int created = 0;
        if (connection.kind == PaintedConnectionKind::Hinge)
        {
            if (connection.partB == 0)
            {
                created = simulation.ConnectHinge(partA->second, endpointA->second, 0, 0);
            }
            else
            {
                const auto partB = partMap.find(connection.partB);
                const auto endpointB = endpointMap.find({connection.partB, connection.endpointB});
                if (partB == partMap.end() || endpointB == endpointMap.end()) return fail("复制蓝图铰链端点失败");
                created = simulation.ConnectHinge(partA->second, endpointA->second,
                    partB->second, endpointB->second);
            }
        }
        else
        {
            const auto partB = partMap.find(connection.partB);
            const auto endpointB = endpointMap.find({connection.partB, connection.endpointB});
            if (partB == partMap.end() || endpointB == endpointMap.end()) return fail("复制蓝图连接端点失败");
            if (connection.kind == PaintedConnectionKind::RigidLink)
            {
                created = simulation.ConnectRigidLink(partA->second, endpointA->second,
                    partB->second, endpointB->second);
            }
            else
            {
                created = simulation.ConnectSpring(partA->second, endpointA->second,
                    partB->second, endpointB->second, connection.restLength,
                    connection.stiffness, connection.damping);
            }
        }
        if (created == 0) return fail("复制蓝图连接失败（检查连接的两端是否有效）");
        if (!connection.enabled) (void)simulation.SetConnectionEnabled(created, false);
    }
    const int simTrigger = partMap.at(triggerPartId);
    const int simPivot = endpointMap.at({triggerPartId, pivotEndpointId});
    const int simPress = endpointMap.at({triggerPartId, chosenPressEndpoint});

    constexpr float kDelta = 1.0f / 480.0f;
    TriggerBehaviorPackage package;
    package.design = profile;
    package.fixedDeltaSeconds = kDelta;
    package.designHash = ComputeDesignHash(profile);
    package.usesBlueprintShape = true;
    package.blueprintPivotX = profile.pivotX;
    package.blueprintPivotY = profile.pivotY;
    for (BlueprintShape shape : triggerSource->shapes)
    {
        shape.startX += blueprintOffsetX;
        shape.startY += blueprintOffsetY;
        shape.endX += blueprintOffsetX;
        shape.endY += blueprintOffsetY;
        package.blueprintShapes.push_back(shape);
    }
    BuildTriggerFillArtwork(*triggerSource, blueprintOffsetX, blueprintOffsetY, package);
    for (PaintCollisionBox box : triggerSource->boxes)
    {
        box.centerX += blueprintOffsetX;
        box.centerY += blueprintOffsetY;
        package.blueprintBoxes.push_back(box);
    }
    package.breakAngle = profile.restAngle
        + (profile.pulledAngle - profile.restAngle) * profile.breakProgress;
    auto appendFrame = [&](const TriggerPhase phase, const float progress,
                         const float angle, const float omega) {
        TriggerFrame frame;
        frame.timeSeconds = static_cast<float>(package.frames.size()) * kDelta;
        frame.phase = phase;
        frame.phaseProgress = std::clamp(progress, 0.0f, 1.0f);
        frame.angle = angle;
        frame.angularVelocity = omega;
        frame.collisionBoxes = ComputeTriggerCollisionBoxes(profile, angle);
        if (outDiagnostics != nullptr)
        {
            TriggerBakeSample sample;
            sample.timeSeconds = frame.timeSeconds;
            sample.angle = angle;
            sample.progress = frame.phaseProgress;
            sample.returning = phase == TriggerPhase::Returning;
            outDiagnostics->samples.push_back(sample);
        }
        package.frames.push_back(frame);
    };
    auto appendEvent = [&](const TriggerEventType type, const float omega) {
        TriggerEvent event;
        event.timeSeconds = static_cast<float>(package.frames.size() - 1) * kDelta;
        event.type = type;
        event.angularVelocity = omega;
        package.events.push_back(event);
    };
    appendFrame(TriggerPhase::Pulling, 0.0f, profile.restAngle, 0.0f);
    simulation.SetRunning(true);
    float previousAngle = profile.restAngle;
    float angle = profile.restAngle;
    float deepestAngle = angle;
    double time = 0.0;
    bool breakLogged = false;
    bool pulled = false;
    for (int step = 0; step < profile.sampleRate * 3; ++step)
    {
        float pressWorldX = 0.0f, pressWorldY = 0.0f, pivotWorldX = 0.0f, pivotWorldY = 0.0f;
        (void)simulation.GetEndpointWorld(simTrigger, simPress, pressWorldX, pressWorldY);
        (void)simulation.GetEndpointWorld(simTrigger, simPivot, pivotWorldX, pivotWorldY);
        float leverX = pressWorldX - pivotWorldX;
        float leverY = pressWorldY - pivotWorldY;
        const float leverLength = std::hypot(leverX, leverY);
        if (leverLength < 0.001f) return fail("蓝图扳机按压点与枢轴重合");
        leverX /= leverLength;
        leverY /= leverLength;
        // Clockwise tangential fingertip force at the selected press endpoint.
        (void)simulation.SetExternalForceAtPoint(simTrigger, pressWorldX, pressWorldY,
            leverY * fingerForceNewtons, -leverX * fingerForceNewtons);
        simulation.Advance(kDelta);
        time += kDelta;
        float originX = 0.0f, originY = 0.0f, bodyAngle = 0.0f;
        (void)simulation.GetPartPose(simTrigger, originX, originY, bodyAngle);
        angle = profile.restAngle + bodyAngle;
        deepestAngle = std::min(deepestAngle, angle);
        const float omega = (angle - previousAngle) / kDelta;
        previousAngle = angle;
        const float progress = (profile.restAngle - angle)
            / (profile.restAngle - profile.pulledAngle);
        appendFrame(TriggerPhase::Pulling, progress, angle, omega);
        if (!breakLogged && angle <= package.breakAngle)
        {
            appendEvent(TriggerEventType::Break, omega);
            breakLogged = true;
        }
        if (angle <= profile.pulledAngle)
        {
            pulled = true;
            appendEvent(TriggerEventType::Pulled, omega);
            package.pullDurationSeconds = static_cast<float>(time);
            break;
        }
    }
    if (outDiagnostics != nullptr)
    {
        outDiagnostics->deepestAngle = deepestAngle;
        outDiagnostics->crossedBreak = breakLogged;
        outDiagnostics->reachedPulled = pulled;
        outDiagnostics->pullDurationSeconds = package.pullDurationSeconds;
        outDiagnostics->finalAngle = angle;
    }
    if (!breakLogged)
    {
        return fail("蓝图扳机没有跨过 Break 角：Break=" + std::to_string(package.breakAngle)
            + " rad，最远只转到 " + std::to_string(deepestAngle)
            + " rad（指尖力 " + std::to_string(fingerForceNewtons)
            + " N）。请取消扳机零件“固定”、增大指尖力、减小扣压角或降低回位弹簧刚度/质量");
    }
    if (!pulled)
    {
        return fail("蓝图扳机没有扣到目标角：" + std::to_string(profile.pulledAngle)
            + " rad，最远只转到 " + std::to_string(deepestAngle)
            + " rad（指尖力 " + std::to_string(fingerForceNewtons)
            + " N）。请增大指尖力、减小扣压角或降低回位弹簧刚度/质量");
    }
    simulation.ClearExternalForces();
    bool returned = false;
    for (int step = 0; step < profile.sampleRate * 4; ++step)
    {
        simulation.Advance(kDelta);
        time += kDelta;
        float originX = 0.0f, originY = 0.0f, bodyAngle = 0.0f;
        (void)simulation.GetPartPose(simTrigger, originX, originY, bodyAngle);
        angle = profile.restAngle + bodyAngle;
        const float omega = (angle - previousAngle) / kDelta;
        previousAngle = angle;
        const float progress = (angle - profile.pulledAngle)
            / (profile.restAngle - profile.pulledAngle);
        appendFrame(TriggerPhase::Returning, progress, angle, omega);
        if (angle >= profile.restAngle - 0.006f && std::abs(omega) <= 0.8f)
        {
            returned = true;
            appendEvent(TriggerEventType::Reset, omega);
            break;
        }
    }
    if (outDiagnostics != nullptr)
    {
        outDiagnostics->returnedToRest = returned;
        outDiagnostics->finalAngle = angle;
        outDiagnostics->returnDurationSeconds =
            static_cast<float>(time) - package.pullDurationSeconds;
    }
    if (!returned)
    {
        return fail("蓝图扳机释放后回不到静止角：增加回位弹簧刚度、减小阻尼或检查弹簧座/摩擦碰撞");
    }
    package.returnDurationSeconds =
        static_cast<float>(time) - package.pullDurationSeconds;
    package.durationSeconds = static_cast<float>(time);
    if (outDiagnostics != nullptr)
    {
        outDiagnostics->succeeded = true;
        outDiagnostics->finalAngle = angle;
    }
    if (outDesign != nullptr) *outDesign = profile;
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
