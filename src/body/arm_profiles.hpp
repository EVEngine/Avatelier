#pragma once
#include "field_math.hpp"
#include <array>
namespace avatelier::detail
{
inline auto arm_profiles(PointMm glenoid, PointMm elbow, PointMm coracoid, PointMm lower, PointMm lateral,
                         PointMm front, double scale)
{
    using namespace field;
    struct Head
    {
        const char *name;
        double from, to, angle, radius, span, depth, peak;
        P origin;
    };
    auto shaft = [&](double t) { return glenoid + (elbow - glenoid) * t; };
    return std::array{Head{"biceps_long", 0, 1, 68, 25, 12, 12, .59, glenoid + front * (15 * scale)},
                      Head{"biceps_short", 0, 1, 113, 25, 12, 11, .56, coracoid},
                      Head{"brachialis", .36, 1, 90, 15, 16, 6, .76, shaft(.36) + front * (13 * scale)},
                      Head{"coracobrachialis", 0, .55, 156, 21, 8, 7, .51, coracoid},
                      Head{"triceps_long", 0, 1, 226, 23, 14, 12, .45, lower},
                      Head{"triceps_lateral", .19, 1, 320, 22, 15, 13, .48, shaft(.19) + lateral * (13 * scale)},
                      Head{"triceps_medial", .27, 1, 274, 17, 11, 8, .68, shaft(.27) - front * (14 * scale)}};
}
} // namespace avatelier::detail
