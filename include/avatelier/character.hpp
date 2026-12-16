#pragma once
#include "avatelier/geometry.hpp"
#include <iosfwd>
namespace avatelier
{
/// Up to four joint indices into Character::skeleton. Unit-sum linear blend weights.
struct SkinWeight
{
    std::array<std::uint16_t, 4> joints{};
    std::array<float, 4> weights{};
};
using Vec3 = std::array<float, 3>;
/// Unified bind surface in metres. The legacy fitting mannequin remains independent.
struct Character
{
    Skeleton skeleton;
    std::vector<Vec3> positions, normals;
    std::vector<std::array<std::uint32_t, 3>> triangles;
    std::vector<SkinWeight> skin;
    std::vector<float> fat_mm;
};
/// Horizontal trunk sections in millimetres, ordered chest, waist, hip.
std::array<double, 3> measure_girths(const Character &character);
/// Evaluate fixed topology, implicit tissue offsets and automatic bind weights.
Character build_character(const BodyRecipe &recipe);
/// Write a glTF 2 binary with the joint hierarchy, inverse binds and skin attributes.
void write_glb(const Character &character, std::ostream &output);
} // namespace avatelier
