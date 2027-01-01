#include <cmath>
#include <iostream>
#include <string>

#include "modules/TriggerAssembly.hpp"
#include "modules/TriggerModule.hpp"
#include "modules/PaintedPartAssembly.hpp"

namespace
{
using namespace gunforge;

int Expect(const bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << "[FAIL] " << message << '\n';
        return 1;
    }
    std::cout << "[PASS] " << message << '\n';
    return 0;
}
} // namespace

int main()
{
    int failures = 0;
    const TriggerDesign design = MakeBlueprintTriggerDesign();
    std::string error;
    const auto package = BakeBlueprintTriggerBehavior(design, &error);
    failures += Expect(package.has_value(),
        "blueprint trigger plate + drawn axial spring bakes a trigger behavior package");
    if (!package.has_value())
    {
        std::cerr << "  bake error: " << error << '\n';
        return 1;
    }
    failures += Expect(std::abs(package->design.restAngle) < 0.0001f
                           && std::abs(package->design.pulledAngle + 0.34f) < 0.0001f
                           && package->frames.size() > 40
                           && package->fixedDeltaSeconds > 0.002f,
        "baked trigger package contains a dense 480 Hz physically authored frame track");
    const TriggerEvent* breakEvent = package->FindEvent(TriggerEventType::Break);
    const TriggerEvent* pulledEvent = package->FindEvent(TriggerEventType::Pulled);
    const TriggerEvent* resetEvent = package->FindEvent(TriggerEventType::Reset);
    if (breakEvent != nullptr && pulledEvent != nullptr && resetEvent != nullptr)
    {
        std::cout << "  blueprint trigger: break=" << breakEvent->timeSeconds
                  << " s pulled=" << pulledEvent->timeSeconds
                  << " s reset=" << resetEvent->timeSeconds
                  << " s frames=" << package->frames.size() << '\n';
    }
    failures += Expect(breakEvent != nullptr && pulledEvent != nullptr && resetEvent != nullptr
                           && breakEvent->timeSeconds < pulledEvent->timeSeconds
                           && pulledEvent->timeSeconds < resetEvent->timeSeconds
                           && breakEvent->angularVelocity < -0.5f
                           && package->durationSeconds > pulledEvent->timeSeconds,
        "fingertip pull crosses Break/Pulled and the painted return spring resets the trigger");
    failures += Expect(!package->frames.empty()
                           && std::abs(package->frames.front().angle - design.restAngle) < 0.001f
                           && std::abs(package->frames.back().angle - design.restAngle) < 0.02f
                           && package->frames.back().phase == TriggerPhase::Returning,
        "baked frame track starts at rest and settles back at rest after spring return");

    TriggerAssembly assembly(*package);
    failures += Expect(assembly.IsValid() && assembly.Pull(),
        "blueprint trigger package is accepted by the behavior-package runtime");
    double dt = 1.0 / 60.0;
    double total = 0.0;
    bool breakHit = false;
    bool pulledHit = false;
    for (int i = 0; i < 600 && assembly.GetState() != TriggerAssemblyState::Held; ++i)
    {
        assembly.Advance(dt);
        total += dt;
        if (assembly.IsBreakDelivered()) breakHit = true;
    }
    pulledHit = assembly.GetState() == TriggerAssemblyState::Held;
    failures += Expect(breakHit && pulledHit
                           && std::abs(total - static_cast<double>(pulledEvent->timeSeconds)) < 0.04,
        "prototype trigger runtime exposes Break then Held/Pulled at the baked timestamps");
    const double releaseHost = assembly.GetHostTimeSeconds();
    bool released = assembly.Release();
    for (int i = 0; i < 300 && assembly.GetState() != TriggerAssemblyState::Idle; ++i)
    {
        assembly.Advance(dt);
    }
    failures += Expect(released && assembly.GetState() == TriggerAssemblyState::Idle
                           && assembly.GetHostTimeSeconds() > releaseHost
                           && std::abs(assembly.GetPose().angle - design.restAngle) < 0.02f,
        "prototype trigger runtime returns Idle via baked Reset and spring-authored angle track");

    // Direct authoring path: bake the actual blueprint assembly being edited.
    PaintedPartAssembly custom;
    std::string initError;
    (void)custom.Initialize(&initError);
    const int customTrigger = custom.AddPart("我的蓝图扳机");
    (void)custom.AddBlueprintRectangle(customTrigger, -0.85f, 0.62f, -0.45f, 0.70f);
    (void)custom.AddCollisionBox(customTrigger, -0.65f, 0.66f, 0.20f, 0.04f);
    (void)custom.SetPartMass(customTrigger, 0.80f);
    const int customPivot = custom.AddEndpoint(customTrigger, -0.85f, 0.66f);
    const int customPress = custom.AddEndpoint(customTrigger, -0.45f, 0.66f);
    (void)custom.ConnectHinge(customTrigger, customPivot, 0, 0);
    const int customSeat = custom.AddPart("我的固定弹簧座");
    (void)custom.AddBlueprintRectangle(customSeat, -0.50f, 0.84f, -0.40f, 0.90f);
    (void)custom.AddCollisionBox(customSeat, -0.45f, 0.87f, 0.05f, 0.03f);
    (void)custom.SetPartFixed(customSeat, true);
    const int customSeatPoint = custom.AddEndpoint(customSeat, -0.45f, 0.84f);
    (void)custom.ConnectSpring(customTrigger, customPress, customSeat, customSeatPoint,
        0.18f, 88.0f, 7.2f);
    TriggerDesign derived;
    std::string canvasError;
    const auto canvasPackage = BakeBlueprintTriggerBehaviorFromAssembly(custom, customTrigger, 0,
        20.0f * 3.14159265f / 180.0f, 0.35f, 16.0f, &derived, &canvasError);
    failures += Expect(canvasPackage.has_value(),
        "actual blueprint assembly can be baked directly into a trigger behavior package");
    if (!canvasPackage.has_value())
    {
        std::cerr << "  canvas bake error: " << canvasError << '\n';
    }
    else
    {
        TriggerAssembly canvasAssembly(*canvasPackage);
        failures += Expect(std::abs(derived.pivotX + 0.85f) < 0.005f
                               && std::abs(derived.length - 0.40f) < 0.005f
                               && std::abs(derived.restAngle) < 0.005f
                               && std::abs(derived.pulledAngle + 20.0f * 3.14159265f / 180.0f) < 0.005f
                               && canvasPackage->frames.size() > 40
                               && canvasPackage->FindEvent(TriggerEventType::Break) != nullptr
                               && canvasPackage->FindEvent(TriggerEventType::Pulled) != nullptr
                               && canvasPackage->FindEvent(TriggerEventType::Reset) != nullptr
                               && canvasPackage->usesBlueprintShape
                               && canvasPackage->blueprintShapes.size() == 1
                               && canvasPackage->blueprintBoxes.size() == 1
                               && canvasAssembly.IsValid(),
            "derived trigger profile uses drawn pivot, farthest press endpoint, spring and mass");
    }
    return failures == 0 ? 0 : 1;
}
