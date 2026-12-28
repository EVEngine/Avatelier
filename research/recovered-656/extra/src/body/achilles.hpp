#pragma once
#include "avatelier/body/geometry.hpp"
#include <array>

namespace avatelier::detail
{
// Shank and foot guides in bind space, relative to the calcaneal insertion.
std::array<PointMm, 2> achilles_guides(PointMm tip, bool left, double scale);
// Rebuild the closed tendon in mm, preserving the source mesh volume.
void sweep_achilles(AnatomyPart &mesh, std::array<PointMm, 4> path, PointMm lateral, double scale);
}
