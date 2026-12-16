#pragma once
#include "avatelier/anatomy.hpp"
namespace avatelier
{
enum class Tissue
{
    bone,
    muscle,
    tendon
};
/// Closed component, in metres, with zero-based face indices local to this part.
struct AnatomyPart
{
    std::string name;
    Tissue tissue;
    std::vector<float> xyz;
    std::vector<std::array<std::uint32_t, 3>> triangles;
};
/// Optional modelling proxies. Does not replace the fitting surface or skin it.
std::vector<AnatomyPart> anatomy_geometry(const BodyRecipe &recipe);
} // namespace avatelier
