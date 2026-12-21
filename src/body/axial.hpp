#pragma once
#include "avatelier/body/geometry.hpp"
namespace avatelier::detail
{
std::vector<PointMm> trunk_guide(const BodyRecipe &recipe, const Skeleton &rig);
void pelvic_bones(std::vector<AnatomyPart> &, PointMm hip, double scale, double halfWidth, double flare);
void shin_bones(std::vector<AnatomyPart> &, PointMm knee, PointMm ankle, double scale, bool left);
void axial_bones(std::vector<AnatomyPart> &parts, const Skeleton &rig, const BodyShape &shape);
std::vector<AnatomyPart> skin_envelopes(const Skeleton &rig);
} // namespace avatelier::detail
