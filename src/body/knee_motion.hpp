#pragma once
#include "avatelier/body/skeleton.hpp"
namespace avatelier::detail {
PointMm knee_motion(PointMm p, PointMm knee, double scale, double radians, bool patella);
}
