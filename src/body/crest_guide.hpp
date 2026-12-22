#pragma once
#include "avatelier/body/geometry.hpp"
namespace avatelier::detail
{
/// Calibrated low-resolution support for the thoracolumbar fascia.
AnatomyPart crest_guide(const Skeleton &rig, Side side, double flare);
}
