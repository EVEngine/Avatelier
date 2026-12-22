#pragma once
#include "avatelier/body/anatomy.hpp"
#include <algorithm>
#include <stdexcept>
#include <string>

namespace avatelier::detail
{
// Distances in neutral 1750 mm template space, measured from the ankle.
struct FootFrame
{
    FootControls controls;
    static constexpr double bounds[]{-53, -26, -4, 16, 34, 51};
    static constexpr double lengths[]{42, 40, 33, 26, 21};
    static constexpr double heights[]{14, 11, 10, 9, 8.5};
    static double base(double lateral) { return 162 - std::max(0., lateral + 4) * .37; }
    static int segments(int digit) { return digit ? 3 : 2; }
    static double pivot(int digit, int segment)
    {
        return segment == 0 ? 0. : !digit ? .50 : segment == 1 ? .40 : .70;
    }
    static std::string joint(int digit, int segment, const std::string &suffix)
    {
        return "toe" + std::to_string(digit + 1) + "_" + std::to_string(segment + 1) + suffix;
    }
    explicit FootFrame(FootControls foot) : controls(foot)
    {
        if (!(foot.length >= .85 && foot.length <= 1.15 && foot.width >= .85 && foot.width <= 1.15 &&
              foot.arch >= 0 && foot.arch <= 1.5))
            throw std::invalid_argument("invalid foot proportions");
    }
    double forward(double z) const
    {
        return z + std::max(0., z - 40) * (controls.length - 1);
    }
    double neutral(double z) const
    {
        return z > 40 ? 40 + (z - 40) / controls.length : z;
    }
    double breadth(double z) const
    {
        return 1 + (controls.width - 1) * std::clamp((z - 20) / 100., 0., 1.);
    }
};
} // namespace avatelier::detail
