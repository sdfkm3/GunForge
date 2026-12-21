#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>

#include "modules/BoltGroupAssembly.hpp"
#include "modules/BoltModule.hpp"

using namespace gunforge;

namespace
{

void PrintUsage()
{
    std::cout
        << "Usage: GunForgeBoltBake [--out <path>]\n"
        << "\n"
        << "Bakes the isolated bolt + firing-pin group into a JSON behavior package.\n"
        << "Defaults to ./bolt-group-cycle.json.\n";
}

} // namespace

int main(const int argumentCount, char** arguments)
{
    std::filesystem::path outputPath = "bolt-group-cycle.json";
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

    const BoltGroupDesign design{};
    std::string error;
    const auto package = BakeBoltGroupBehavior(design, &error);
    if (!package)
    {
        std::cerr << "Bolt-group bake failed: " << error << '\n';
        return 1;
    }

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Bolt-group behavior package\n";
    std::cout << "  design hash : 0x" << std::hex << std::setw(8)
              << std::setfill('0') << package->designHash << std::dec << '\n';
    std::cout << std::setfill(' ');
    std::cout << "  solver      : Jolt slider + pin impulse/spring at "
              << design.sampleRate << " Hz\n";
    std::cout << "  bolt track  : " << package->boltFrames.size() << " frames, "
              << package->boltTrackDurationSeconds << " s\n";
    std::cout << "  pin track   : " << package->pinFrames.size() << " frames, "
              << package->pinTrackDurationSeconds << " s\n";
    std::cout << "  events:\n";
    for (const BoltGroupEvent& event : package->events)
    {
        std::cout << "    " << std::setw(12) << std::left << ToString(event.type)
                  << std::right << " t=" << event.timeSeconds
                  << " s, v=" << event.velocity << '\n';
    }
    std::cout << "  primer impact speed : " << package->primerImpactVelocity << " units/s\n";

    BoltGroupAssembly assembly(*package);
    if (assembly.IsValid())
    {
        assembly.OpenBolt();
        assembly.Advance(5.0);
        assembly.CloseBolt();
        assembly.Advance(5.0);
        assembly.StrikeFiringPin();
        for (int step = 0; step < 500 && assembly.GetState() != BoltGroupState::Closed; ++step)
        {
            assembly.Advance(1.0 / 60.0);
        }
        std::cout << "  physics-free assembly runtime:\n";
        for (const BoltGroupAssemblyEvent& event : assembly.GetEvents())
        {
            std::cout << "    " << std::setw(12) << std::left << ToString(event.type)
                      << std::right << " host=" << event.hostTimeSeconds
                      << " s, track=" << event.trackTimeSeconds
                      << " s, v=" << event.velocity << '\n';
        }
        std::cout << "    final state : " << ToString(assembly.GetState())
                  << ", boltX=" << assembly.GetPose().boltX
                  << ", pinOffset=" << assembly.GetPose().pinOffset << '\n';
    }
    else
    {
        std::cout << "  assembly rejected package: " << assembly.GetInvalidReason() << '\n';
    }

    if (!SaveBoltGroupBehaviorJson(*package, outputPath, &error))
    {
        std::cerr << "Could not save bolt-group package: " << error << '\n';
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
