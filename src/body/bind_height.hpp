#pragma once
#include "avatelier/body/mannequin.hpp"
namespace avatelier
{
inline double bind_height(double y, LegControls legs)
{
    // Piecewise linear bind-space warp. Keep soles and shoulder girdle fixed.
    const double ankle = .075, knee = .267, hip = .505, shoulder = .792;
    const double newKnee = ankle + (knee - ankle) * legs.shin_scale;
    const double newHip = newKnee + (hip - knee) * legs.thigh_scale;
    if ((legs.thigh_scale == 1 && legs.shin_scale == 1) || y <= ankle || y >= shoulder)
        return y;
    if (y <= knee)
        return ankle + (y - ankle) * legs.shin_scale;
    if (y <= hip)
        return newKnee + (y - knee) * legs.thigh_scale;
    return newHip + (y - hip) * (shoulder - newHip) / (shoulder - hip);
}
} // namespace avatelier
