/** @file
 * @ingroup measurements
 * @brief Procedural measurement shells and landmark rings.
 */
#pragma once
#include "avatelier/body/skeleton.hpp"
#include <array>
#include <cstdint>
#include <vector>
namespace avatelier
{
/// Measurements in millimetres. Shoulder span excludes the upper arms.
struct Dimensions
{
    double height_mm = 1750, shoulder_mm = 420, chest_mm = 960, waist_mm = 800, hip_mm = 980;
};
/// Indexed triangular shells and stable landmark loops for template v1.
struct Mannequin
{
    static constexpr unsigned sides = 32;
    using Loop = std::array<std::uint32_t, sides>;
    std::vector<float> xyz;
    std::vector<std::array<std::uint32_t, 3>> triangles;
    Loop shoulders, chest, waist, hip;
    /// Rows run from hand to shoulder. Indices belong to topology v1 only.
    struct ArmRegion
    {
        static constexpr unsigned wrist = 3, forearm = 4, elbow = 5, upper = 6, shoulder = 8;
        std::array<Loop, 10> rows{};
        std::uint32_t hand_cap{};
    };
    ArmRegion left_arm{}, right_arm{};
    struct LegRegion
    {
        Loop hip, knee, ankle, foot;
    };
    LegRegion left_leg{}, right_leg{};
};
/// Procedural fitting proxy v1. Y up, +Z forward, metres. Six overlapping shells.
Mannequin mannequin(Dimensions dimensions = {}, LegControls legs = {}, double shoulder_slope = 0);
} // namespace avatelier
