#include "assembly/AssemblyGraph.hpp"

#include <algorithm>
#include <utility>

namespace gunforge
{

PartId AssemblyGraph::AddPart(const GunPart& part)
{
    GunPart copy = part;
    copy.id = nextPartId_++;
    parts_.push_back(std::move(copy));
    return parts_.back().id;
}

bool AssemblyGraph::Connect(
    const PartId parent,
    std::string parentSocket,
    const PartId child,
    std::string childSocket)
{
    if (parent == child || FindPart(parent) == nullptr || FindPart(child) == nullptr)
    {
        return false;
    }

    connections_.push_back(PartConnection{parent, child, std::move(parentSocket), std::move(childSocket)});
    return true;
}

bool AssemblyGraph::Validate(std::string& errorMessage) const
{
    for (const PartConnection& connection : connections_)
    {
        const GunPart* parent = FindPart(connection.parentPart);
        const GunPart* child = FindPart(connection.childPart);

        if (parent == nullptr || child == nullptr)
        {
            errorMessage = "Connection references a missing part.";
            return false;
        }

        const auto parentSocket = std::find_if(
            parent->sockets.begin(),
            parent->sockets.end(),
            [&](const AttachmentSocket& socket) { return socket.id == connection.parentSocket; });

        if (parentSocket == parent->sockets.end())
        {
            errorMessage = "Parent socket does not exist: " + connection.parentSocket;
            return false;
        }

        const auto childSocket = std::find_if(
            child->sockets.begin(),
            child->sockets.end(),
            [&](const AttachmentSocket& socket) { return socket.id == connection.childSocket; });

        if (childSocket == child->sockets.end())
        {
            errorMessage = "Child socket does not exist: " + connection.childSocket;
            return false;
        }

        if (parentSocket->accepts != PartCategory::Custom && parentSocket->accepts != child->category)
        {
            errorMessage = "Socket category does not accept this part.";
            return false;
        }
    }

    errorMessage.clear();
    return true;
}

const std::vector<GunPart>& AssemblyGraph::GetParts() const
{
    return parts_;
}

const std::vector<PartConnection>& AssemblyGraph::GetConnections() const
{
    return connections_;
}

const GunPart* AssemblyGraph::FindPart(const PartId id) const
{
    const auto it = std::find_if(parts_.begin(), parts_.end(), [id](const GunPart& part) {
        return part.id == id;
    });

    return it == parts_.end() ? nullptr : &*it;
}

} // namespace gunforge
