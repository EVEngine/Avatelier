#pragma once
#include "avatelier/geometry.hpp"
namespace avatelier::detail
{
void axial_bones(std::vector<AnatomyPart> &parts, const Skeleton &rig);
std::vector<AnatomyPart> skin_envelopes(const Skeleton &rig);
} // namespace avatelier::detail
