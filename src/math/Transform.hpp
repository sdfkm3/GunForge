#pragma once

namespace gunforge
{

struct Vec3
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Transform
{
    Vec3 position{};
    Vec3 rotationEuler{};
    Vec3 scale{1.0f, 1.0f, 1.0f};
};

} // namespace gunforge
