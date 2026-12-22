#pragma once
#include "field_math.hpp"

namespace avatelier::field
{
// Opposite-face area coordinates keep a material point inside each
// non-inverted tetrahedron. Freeze the reference radius so compression
// produces pressure rather than shrinking the collision proxy.
struct TetSphere
{
    std::array<double, 4> weight;
    double radius;
    TetSphere(P a, P b, P c, P d)
    {
        auto B = b - a, C = c - a, D = d - a;
        auto n = cross(C, D);
        weight = {len(cross(c - b, d - b)), len(n), len(cross(D, B)), len(cross(B, C))};
        double sum = weight[0] + weight[1] + weight[2] + weight[3];
        radius = sum > 1e-14 ? std::abs(dot(B, n)) / sum : 0;
        if (sum > 1e-14)
            for (auto &w : weight)
                w /= sum;
    }
    P center(P a, P b, P c, P d) const
    {
        return a * weight[0] + b * weight[1] + c * weight[2] + d * weight[3];
    }
};
} // namespace avatelier::field
