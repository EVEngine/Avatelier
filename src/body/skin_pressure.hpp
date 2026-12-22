#pragma once
#include "field_math.hpp"

namespace avatelier::field
{
// Both the character and shoulder solver work in mm at this interface.
inline void spread_support(const std::vector<std::array<std::uint32_t,3>> &triangles,
                           const std::vector<P> &raw, std::vector<P> &axes,
                           std::vector<double> &lift)
{
    const auto n=raw.size();
    // Bound the gradient of the correction along mesh edges.
    for (int pass = 0; pass < 24; ++pass)
    {
        auto spread = lift;
        for (auto f : triangles)
            for (int j = 0; j < 3; ++j)
            {
                auto a = f[j], b = f[(j + 1) % 3];
                double loss = .27 * len(raw[a] - raw[b]);
                spread[a] = std::max(spread[a], lift[b] - loss);
                spread[b] = std::max(spread[b], lift[a] - loss);
            }
        lift.swap(spread);
    }
    // Smooth the support envelope while keeping the contact inequalities.
    for (int k = 0; k < 5; ++k)
    {
        auto sum = lift;
        std::vector<double> w(n, 1);
        for (auto f : triangles)
            for (int j = 0; j < 3; ++j)
            {
                auto a = f[j], b = f[(j + 1) % 3];
                sum[a] += lift[b];
                sum[b] += lift[a];
                ++w[a];
                ++w[b];
            }
        for (size_t i = 0; i < n; ++i)
            lift[i] = std::max(lift[i], sum[i] / w[i]);
    }
    // Allow the surface to slide tangentially under a concentrated normal load.
    for (int pass = 0; pass < 18; ++pass)
    {
        auto next = axes;
        for (auto f : triangles)
            for (int j = 0; j < 3; ++j)
            {
                auto a = f[j], b = f[(j + 1) % 3];
                next[a] = next[a] + axes[b] * std::min(4., std::pow(lift[b] / (lift[a] + .01), 2));
                next[b] = next[b] + axes[a] * std::min(4., std::pow(lift[a] / (lift[b] + .01), 2));
            }
        for (size_t i = 0; i < n; ++i)
            axes[i] = unit(next[i]);
    }
 }
} // namespace avatelier::field
