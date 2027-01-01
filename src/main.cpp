#include <algorithm>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>

#include "app/Application.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
// raylib and the Windows SDK both expose CloseWindow/ShowCursor with
// different signatures. Rename the SDK declarations while windows.h is
// parsed; only MessageBoxA is used here.
#define CloseWindow CloseWindowWin32
#define ShowCursor ShowCursorWin32
#include <windows.h>
#undef ShowCursor
#undef CloseWindow
#endif

namespace
{
void ReportFailure(const char* message)
{
    std::cerr << message << '\n';
#ifdef _WIN32
    // GunForge is built as a GUI-subsystem executable, so there is no console
    // to show a startup failure. Surface it in a small native dialog instead.
    MessageBoxA(nullptr, message, "GunForge", MB_OK | MB_ICONERROR);
#endif
}
}

int main(int argc, char** argv)
{
    try
    {
        gunforge::AppSettings settings{};
        for (int i = 1; i < argc; ++i)
        {
            const std::string argument = argv[i];
            if (argument == "--studio3d")
            {
                settings.startInBlueprint3DStudio = true;
            }
            else if (argument == "--capture" && i + 1 < argc)
            {
                settings.captureScreenshotPath = argv[++i];
                settings.startInBlueprint3DStudio = true;
            }
            else if (argument == "--scenario" && i + 1 < argc)
            {
                settings.captureScenario = argv[++i];
            }
            else if (argument == "--capture-frames" && i + 1 < argc)
            {
                settings.captureAfterFrames = std::max(6, std::atoi(argv[++i]));
            }
            else if (argument == "--width" && i + 1 < argc)
            {
                settings.windowWidth = std::max(1024, std::atoi(argv[++i]));
            }
            else if (argument == "--height" && i + 1 < argc)
            {
                settings.windowHeight = std::max(640, std::atoi(argv[++i]));
            }
        }
        gunforge::Application application{};

        if (!application.Initialize(settings))
        {
            ReportFailure("Failed to initialize GunForge. Check that the assets folder is next to the executable.");
            return 1;
        }

        const int result = application.Run();
        application.Shutdown();
        return result;
    }
    catch (const std::exception& error)
    {
        const std::string message = std::string("Fatal error: ") + error.what();
        ReportFailure(message.c_str());
        return 1;
    }
}
