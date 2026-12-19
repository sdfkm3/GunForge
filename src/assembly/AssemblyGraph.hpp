#pragma once

#include <string>
#include <vector>

#include "assembly/GunPart.hpp"

namespace gunforge
{

class AssemblyGraph
{
public:
    PartId AddPart(const GunPart& part);
    bool Connect(PartId parent, std::string parentSocket, PartId child, std::string childSocket);
    bool Validate(std::string& errorMessage) const;

    [[nodiscard]] const std::vector<GunPart>& GetParts() const;
    [[nodiscard]] const std::vector<PartConnection>& GetConnections() const;

private:
    [[nodiscard]] const GunPart* FindPart(PartId id) const;

    std::vector<GunPart> parts_;
    std::vector<PartConnection> connections_;
    PartId nextPartId_ = 1;
};

} // namespace gunforge
