#pragma once
#include "shoulder_fascia.hpp"
namespace avatelier::field
{
// Quasistatic membrane. Rest lengths come from the unloaded attachments,
// while the two long margins follow the current muscle surfaces.
inline void drape(ShoulderStudy &s, double scale)
{
    ShoulderStudy neutral;
    neutral.solved = s.rest;
    axilla(neutral, scale);
    auto &p = s.fascia_mm;
    auto target = p;
    const auto &bind = neutral.fascia_mm;
    TissueField muscles(s.solved);
    auto free = [](int i) { return i % 17 && i % 17 != 16; };
    for (int i = 0; i < 425; i++)
    {
        double t = (i / 17) / 24., u = (i % 17) / 16.;
        double rim = std::pow(2 * u - 1, 2);
        s.membrane_mm.push_back(scale * (.5 + .85 * rim + .46 * std::sin(3.141592653589793 * t) + .22 * t));
    }
    auto spring = [&](int a, int b, double k) {
        auto v = p[b] - p[a];
        double l = len(v), d = len(bind[b] - bind[a]);
        if (l < 1e-8)
            return;
        double diff = l - std::clamp(l, .8 * d, 1.15 * d);
        auto step = v * (k * std::clamp(diff, -3 * scale, 3 * scale) / l);
        if (free(a))
            p[a] = p[a] + step;
        if (free(b))
            p[b] = p[b] - step;
    };
    for (int pass = 0; pass < 32; pass++)
    {
        for (int i = 0; i < 425; i++)
        {
            if (i % 17 < 16)
                spring(i, i + 1, .26);
            if (i < 408)
                spring(i, i + 17, .26);
            if (i < 408 && i % 17 < 16)
            {
                spring(i, i + 18, .1);
                spring(i + 1, i + 17, .1);
            }
        }
        for (int i = 1; i < 424; i++)
            if (free(i))
            {
                auto mid = (p[i - 1] + p[i + 1]) * .5;
                if (i >= 17 && i < 408)
                    mid = mid * .5 + (p[i - 17] + p[i + 17]) * .25;
                p[i] = p[i] + (mid - p[i]) * .18 + (target[i] - p[i]) * .055;
                double gap = s.membrane_mm[i] * .5;
                auto h = muscles.sample(p[i], gap);
                if (h.component >= 0)
                    p[i] = p[i] + h.normal * std::min(scale, .5 * (gap - h.distance_mm));
            }
    }
    for (int i = 0; i < 425; i++)
        s.membrane_shift_mm = std::max(s.membrane_shift_mm, len(p[i] - target[i]));
}
inline double adipose(const Dimensions &d, P p, double region)
{
    double s = d.height_mm / 1750.;
    double fullness = std::clamp((d.waist_mm / d.height_mm - .4) / .22, 0., 1.);
    double medial = std::abs(p.x) / d.shoulder_mm;
    double chest = std::exp(-std::pow((medial - .24) / .22, 2) - std::pow((p.y / d.height_mm - .74) / .08, 2)) *
                   std::clamp(p.z / (65 * s), 0., 1.);
    return s * (3.6 + (3.4 + 11.5 * fullness) * region + (2.6 + 5.2 * fullness) * chest);
}
} // namespace avatelier::field
