#pragma once
#include "avatelier/body/anatomy.hpp"
#include <algorithm>
#include <cmath>

namespace avatelier::detail
{
struct HandFrame
{
    PointMm base, tip;
    int side;
    double scale;
    HandControls controls;

    static constexpr const char *names[] = {"little", "ring", "middle", "index", "thumb"};
    static std::string joint(int digit, int segment, const std::string &tag)
    {
        return names[digit] + std::to_string(segment + 1) + tag;
    }
    PointMm place(double t, double x, double z) const
    {
        return {base.x + (tip.x - base.x) * t + x * scale, base.y + (tip.y - base.y) * t + side * x * .23 * scale,
                base.z + (tip.z - base.z) * t + z * scale * controls.width};
    }
    PointMm digit(int k, double t, double x = 0, double z = 0) const
    {
        // Separate the spacing of the metacarpals from finger girth.
        x *= controls.thickness;
        z *= controls.thickness / controls.width;
        const double reach = t * controls.length;
        if (k == 4)
        {
            // Fan the thumb section away from the web and round the
            // distal pad. The nail and the pulp follow the same frame.
            const double pad = std::exp(-std::pow((t - .85) / .12, 2));
            const double span = (.12 + .32 * t + .60 * t * t) * z;
            const double pulp = std::min(0., side * x) * .14 * pad;
            return place(.30 + .40 * reach - (1 - .24 * t) * z * controls.width / 156,
                         x + side * (pulp - 24 * reach), 44 + 42 * reach + span);
        }
        constexpr double lengths[]{.345, .445, .49, .455};
        double b = (k - 1.5) / 2;
        return place(.55 - .05 * std::pow(std::min(0., b), 2) + lengths[k] * reach, x + side * (3 - 4 * b * b - 11 * t * t),
                     b * (42 + 8 * t) + z);
    }
};
} // namespace avatelier::detail
