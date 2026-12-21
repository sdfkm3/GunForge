#pragma once

#include <string>

#include "mechanism/MechanismTuning.hpp"

namespace gunforge
{

class Workbench
{
public:
    bool Initialize();
    void Draw(const std::string& stateName,
              unsigned int completedCycles,
              float timeInState,
              MechanismTuning& tuning);
    void Shutdown();

private:
    bool initialized_ = false;
    bool firstDraw_ = true;
};

} // namespace gunforge
