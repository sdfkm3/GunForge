#pragma once

#include <string>

namespace gunforge
{

class Workbench
{
public:
    bool Initialize();
    void Draw(const std::string& stateName, unsigned int completedCycles, float timeInState);
    void Shutdown();

private:
    bool initialized_ = false;
};

} // namespace gunforge
