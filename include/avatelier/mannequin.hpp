#pragma once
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
};
/// Procedural fitting proxy v1. Y up, +Z forward, metres. Six overlapping shells.
Mannequin mannequin(Dimensions dimensions = {});
} // namespace avatelier
