#pragma once
#include "avatelier/body/slide.hpp"
#include <span>
namespace avatelier::detail
{
// Shared pressure, volume flux and inner/outer tangential transport. Positions in m, displacements in mm.
void diffuse_interface(const Character &posed, ShoulderSkin &result, const std::vector<double> &mask,
                       double scale, std::vector<Vec3> *slide, std::vector<Vec3> *outerSlide,
                       std::vector<Vec3> &innerRest);
ShoulderSkin body_layers(const Character &, std::span<const AnatomyPart>, std::span<const AnatomyPart>,
                         std::vector<Vec3> &, std::vector<Vec3> &);
}
