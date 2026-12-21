#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>

#include "modules/HammerAssembly.hpp"
#include "modules/HammerModule.hpp"
#include "modules/HammerPlayback.hpp"

using namespace gunforge;

namespace
{

void PrintUsage()
{
    std::cout
        << "Usage: GunForgeHammerBake [--out <path>]\n"
        << "\n"
        << "Bakes the isolated hammer cycle into a JSON behavior package.\n"
        << "Defaults to ./hammer-cycle.json.\n";
}

} // namespace

int main(const int argumentCount, char** arguments)
{
    std::filesystem::path outputPath = "hammer-cycle.json";
    for (int index = 1; index < argumentCount; ++index)
    {
        const std::string argument = arguments[index];
        if (argument == "--help" || argument == "-h")
        {
            PrintUsage();
            return 0;
        }
        if (argument == "--out" && index + 1 < argumentCount)
        {
            outputPath = arguments[++index];
            continue;
        }
        std::cerr << "Unknown or incomplete argument: " << argument << '\n';
        PrintUsage();
        return 2;
    }

    const gunforge::HammerDesign design{};
    std::string error;
    const auto package = gunforge::BakeHammerBehavior(design, &error);
    if (!package)
    {
        std::cerr << "Hammer bake failed: " << error << '\n';
        return 1;
    }

    const auto* released = package->FindEvent(gunforge::HammerEventType::Released);
    const auto* strike = package->FindEvent(gunforge::HammerEventType::RestImpact);
    if (released == nullptr || strike == nullptr)
    {
        std::cerr << "Hammer package is missing a Released or RestImpact event.\n";
        return 1;
    }

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Hammer behavior package\n";
    std::cout << "  design hash : 0x" << std::hex << std::setw(8)
              << std::setfill('0') << package->designHash << std::dec << '\n';
    std::cout << std::setfill(' ');
    std::cout << "  solver      : Jolt hinge + motor, then Z spring/damper torque at "
              << design.sampleRate << " Hz\n";
    std::cout << "  frames      : " << package->frames.size() << " over "
              << package->durationSeconds << " s\n";
    std::cout << "  events:\n";
    for (const gunforge::HammerEvent& event : package->events)
    {
        std::cout << "    " << std::setw(9) << std::left
                  << gunforge::ToString(event.type) << std::right
                  << " t=" << event.timeSeconds << " s, omega="
                  << event.angularVelocity << " rad/s\n";
    }

    const auto proxyStrike = gunforge::PredictHammerStrikeFromProxy(
        *package, gunforge::DefaultHammerFiringPinProbe(), released->timeSeconds);
    if (proxyStrike)
    {
        const float deltaMilliseconds =
            (*proxyStrike - strike->timeSeconds) * 1000.0f;
        std::cout << "  proxy replay : firing-pin overlap at " << *proxyStrike
                  << " s (vs baked rest impact " << strike->timeSeconds
                  << " s, delta " << deltaMilliseconds << " ms)\n";
    }
    else
    {
        std::cout << "  proxy replay : no overlap with the default firing-pin probe\n";
    }

    std::cout << "  assembly runtime (no physics, commandable):\n";
    HammerAssembly assembly(*package, DefaultHammerFiringPinProbe());
    if (assembly.IsValid())
    {
        assembly.Cock();
        assembly.Advance(1.0); // clamp to the baked Cocked event and hold there
        assembly.Release();
        assembly.Advance(10.0); // clamp to the first firing-pin proxy contact
        for (const HammerAssemblyEvent& event : assembly.GetEvents())
        {
            std::cout << "    " << std::setw(17) << std::left
                      << ToString(event.type) << std::right
                      << " host=" << event.hostTimeSeconds
                      << " s, cycle=" << event.cycleTimeSeconds
                      << " s, omega=" << event.angularVelocity << " rad/s\n";
        }
        std::cout << "    final state : " << ToString(assembly.GetState()) << '\n';
        const CollisionBox& head = assembly.GetPose().collisionBoxes[
            static_cast<std::size_t>(HammerProxyIndex::Head)];
        std::cout << "    pin overlap : "
                  << (CollisionBoxesOverlap(head, DefaultHammerFiringPinProbe()) ? "yes" : "no")
                  << '\n';
    }
    else
    {
        std::cout << "    invalid package: " << assembly.GetInvalidReason() << '\n';
    }

    if (!gunforge::SaveHammerBehaviorJson(*package, outputPath, &error))
    {
        std::cerr << "Could not save hammer package: " << error << '\n';
        return 1;
    }
    std::error_code sizeError;
    const std::uintmax_t size = std::filesystem::file_size(outputPath, sizeError);
    std::cout << "Wrote " << outputPath.generic_string();
    if (!sizeError)
    {
        std::cout << " (" << size << " bytes)";
    }
    std::cout << '\n';
    return 0;
}
