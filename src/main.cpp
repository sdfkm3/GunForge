#include <exception>
#include <iostream>

#include "app/Application.hpp"

int main()
{
    try
    {
        gunforge::AppSettings settings{};
        gunforge::Application application{};

        if (!application.Initialize(settings))
        {
            std::cerr << "Failed to initialize GunForge.\n";
            return 1;
        }

        const int result = application.Run();
        application.Shutdown();
        return result;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
