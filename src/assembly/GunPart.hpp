#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "math/Transform.hpp"

namespace gunforge
{

using PartId = std::uint32_t;

enum class PartCategory
{
    Receiver,
    Barrel,
    BoltCarrier,
    BoltHead,
    Trigger,
    Hammer,
    Striker,
    Magazine,
    Extractor,
    Ejector,
    Spring,
    Round,
    Case,
    Custom
};

struct AttachmentSocket
{
    std::string id;
    Transform localTransform{};
    PartCategory accepts = PartCategory::Custom;
};

struct GunPart
{
    PartId id = 0;
    std::string name;
    PartCategory category = PartCategory::Custom;

    Transform localTransform{};
    std::vector<AttachmentSocket> sockets;
};

struct PartConnection
{
    PartId parentPart = 0;
    PartId childPart = 0;
    std::string parentSocket;
    std::string childSocket;
};

} // namespace gunforge
