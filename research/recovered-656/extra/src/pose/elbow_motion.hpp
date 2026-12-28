#pragma once
#include "avatelier/pose/motion.hpp"

namespace avatelier::detail
{
RigidMotion elbow_motion(PointMm marker, double scale, double degrees);
}
