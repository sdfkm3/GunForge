#include <iostream>
#include <string>

#include "modules/BoltGroupAssembly.hpp"
#include "modules/BoltModule.hpp"
#include "modules/BulletAssembly.hpp"
#include "modules/BulletModule.hpp"
#include "modules/HammerAssembly.hpp"
#include "modules/HammerModule.hpp"
#include "modules/TriggerAssembly.hpp"
#include "modules/TriggerModule.hpp"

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

struct ChainTrace
{
    double triggerBreak = -1.0;
    double hammerStrike = -1.0;
    double primerStruck = -1.0;
    double bulletIgnited = -1.0;
    double bulletMuzzle = -1.0;
    double bulletEnd = -1.0;
    double triggerReset = -1.0;
    bool bulletLaunched = false;
};

// Mirrors the main app's contact-driven orchestration, but without ImGui or
// PhysicsWorld. Every module is a zero-physics command runtime here; the test
// protects the event order that the baked playback integration relies on.
ChainTrace RunIntegratedChain(
    const HammerBehaviorPackage& hammerPackage,
    const BoltGroupBehaviorPackage& boltPackage,
    const TriggerBehaviorPackage& triggerPackage,
    const BulletBehaviorPackage& bulletPackage,
    const double step,
    const bool releaseTriggerAfterShot)
{
    HammerAssembly hammer(hammerPackage, MakeHammerFiringPinProbe(hammerPackage.design));
    BoltGroupAssembly bolt(boltPackage);
    TriggerAssembly trigger(triggerPackage);
    BulletAssembly bullet(bulletPackage);
    ChainTrace trace{};
    if (!hammer.IsValid() || !bolt.IsValid() || !trigger.IsValid() || !bullet.IsValid())
    {
        return trace;
    }

    if (!hammer.Cock())
    {
        return trace;
    }
    for (int i = 0; i < 100000 && hammer.GetState() != HammerAssemblyState::Cocked; ++i)
    {
        hammer.Advance(step);
    }
    if (hammer.GetState() != HammerAssemblyState::Cocked || !trigger.Pull())
    {
        return trace;
    }

    double time = 0.0;
    std::size_t triggerEvents = 0;
    std::size_t hammerEvents = hammer.GetEvents().size();
    std::size_t boltEvents = 0;
    std::size_t bulletEvents = 0;
    bool shotSeen = false;
    for (int i = 0; i < 200000; ++i)
    {
        if (releaseTriggerAfterShot && shotSeen
            && trigger.GetState() == TriggerAssemblyState::Held)
        {
            trigger.Release();
        }

        trigger.Advance(step);
        for (; triggerEvents < trigger.GetEvents().size(); ++triggerEvents)
        {
            const TriggerAssemblyEvent& event = trigger.GetEvents()[triggerEvents];
            if (event.type == TriggerEventType::Break)
            {
                trace.triggerBreak = time + step;
                hammer.Release();
            }
            else if (event.type == TriggerEventType::Reset)
            {
                trace.triggerReset = time + step;
            }
        }

        hammer.Advance(step);
        for (; hammerEvents < hammer.GetEvents().size(); ++hammerEvents)
        {
            const HammerAssemblyEvent& event = hammer.GetEvents()[hammerEvents];
            if (event.type == HammerAssemblyEventType::FiringPinStruck)
            {
                trace.hammerStrike = time + step;
                bolt.StrikeFiringPin();
            }
        }

        bolt.Advance(step);
        for (; boltEvents < bolt.GetEvents().size(); ++boltEvents)
        {
            const BoltGroupAssemblyEvent& event = bolt.GetEvents()[boltEvents];
            if (event.type == BoltGroupAssemblyEventType::PrimerStruck)
            {
                trace.primerStruck = time + step;
                bullet.Reset();
                trace.bulletLaunched = bullet.Launch();
                bulletEvents = 0;
                trace.bulletIgnited = time + step;
                shotSeen = true;
            }
        }

        bullet.Advance(step);
        for (; bulletEvents < bullet.GetEvents().size(); ++bulletEvents)
        {
            const BulletAssemblyEvent& event = bullet.GetEvents()[bulletEvents];
            if (event.type == BulletEventType::MuzzleExit)
            {
                trace.bulletMuzzle = time + step;
            }
            else if (event.type == BulletEventType::DownrangeEnd)
            {
                trace.bulletEnd = time + step;
            }
        }

        time += step;
        const bool terminal = trace.bulletEnd > 0.0
            && hammer.GetState() == HammerAssemblyState::Struck
            && bolt.GetState() == BoltGroupState::Closed
            && bullet.GetState() == BulletAssemblyState::Exited
            && (releaseTriggerAfterShot
                    ? (trace.triggerReset > 0.0
                       && trigger.GetState() == TriggerAssemblyState::Idle)
                    : trigger.GetState() == TriggerAssemblyState::Held);
        if (terminal)
        {
            break;
        }
    }
    return trace;
}

} // namespace

int main()
{
    int failures = 0;
    std::string error;
    const auto hp = BakeHammerBehavior(HammerDesign{}, &error);
    const auto bp = BakeBoltGroupBehavior(BoltGroupDesign{}, &error);
    const auto tp = BakeTriggerBehavior(TriggerDesign{}, &error);
    const auto bup = BakeBulletBehavior(BulletDesign{}, &error);
    failures += Expect(hp && bp && tp && bup, "all four default packages bake for the integrated chain");
    if (!hp || !bp || !tp || !bup)
    {
        return 1;
    }

    const ChainTrace trace = RunIntegratedChain(*hp, *bp, *tp, *bup, 1.0 / 240.0, true);
    failures += Expect(trace.bulletLaunched && trace.triggerBreak > 0.0
                           && trace.hammerStrike > trace.triggerBreak
                           && trace.primerStruck > trace.hammerStrike
                           && trace.bulletIgnited >= trace.primerStruck
                           && trace.bulletMuzzle > trace.bulletIgnited
                           && trace.bulletEnd > trace.bulletMuzzle
                           && trace.triggerReset > trace.triggerBreak,
        "Trigger.Break releases hammer, then pin, primer, bullet and trigger reset in order");
    std::cout << "  chain: break=" << trace.triggerBreak
              << " s, strike=" << trace.hammerStrike
              << " s, primer=" << trace.primerStruck
              << " s, muzzle=" << trace.bulletMuzzle
              << " s, bulletEnd=" << trace.bulletEnd << " s\n";
    failures += Expect(trace.triggerReset > trace.triggerBreak,
        "releasing the trigger after the shot returns it to Reset");

    const ChainTrace heldTrace = RunIntegratedChain(*hp, *bp, *tp, *bup, 1.0 / 240.0, false);
    failures += Expect(heldTrace.bulletEnd > 0.0 && heldTrace.triggerReset < 0.0,
        "holding the trigger after a shot leaves the trigger Held with no Reset event");

    return failures == 0 ? 0 : 1;
}
