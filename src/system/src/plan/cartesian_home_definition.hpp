#pragma once

#include <array>
#include <cstddef>

namespace cartesian_home
{
    inline constexpr std::array<double, 7> kJointDegrees = {
        0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0};

    inline constexpr std::array<double, 7> jointRadians()
    {
        constexpr double kDegreesToRadians =
            3.14159265358979323846 / 180.0;
        std::array<double, 7> result{};
        for (std::size_t i = 0; i < result.size(); ++i)
        {
            result[i] = kJointDegrees[i] * kDegreesToRadians;
        }
        return result;
    }
}
