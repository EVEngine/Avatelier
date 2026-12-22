#pragma once
#include "avatelier/body/geometry.hpp"
#include <algorithm>
#include <cmath>

namespace avatelier::detail
{
// Oriented elliptical envelopes projected onto the skin. Widths and amplitudes
// are art controls in template mm, independent of the animation joint count.
class Relief
{
    struct Patch
    {
        PointMm center, axis, normal;
        double length, width, depth, height;
    };
    std::vector<Patch> patches;
    double scale;

  public:
    Relief(const Skeleton &rig, const BodyRecipe &recipe) : scale(recipe.dimensions.height_mm / 1750.)
    {
        auto at = [&](std::string key) { return rig.at(key).world_mm; };
        auto chest = at("chest"), waist = at("lumbar");
        for (int sign : {1, -1})
        {
            std::string tag = sign > 0 ? ".L" : ".R";
            auto side = [&](std::string key) { return at(key + tag); };
            auto g = shoulder_frame(rig, sign > 0 ? Side::left : Side::right);
            auto off = [&](PointMm p, double x, double y, double z) {
                return PointMm{p.x + scale * sign * x, p.y + scale * y, p.z + scale * z};
            };
            auto factor = [&](std::string key) {
                auto it = recipe.muscles.find(key + tag);
                return it == recipe.muscles.end() ? 1. : it->second;
            };
            auto patch = [&](PointMm a, PointMm b, double width, double depth, double height, int face = 1) {
                double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
                double len = std::hypot(dx, dy, dz);
                if (len < 1e-6)
                    return;
                PointMm normal = face == 0 ? PointMm{double(sign), 0, 0} : PointMm{0, 0, double(face)};
                patches.push_back({{(a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2},
                                   {dx / len, dy / len, dz / len},
                                   normal,
                                   len / 2,
                                   width * scale,
                                   depth * scale,
                                   height * scale});
            };
            // Clavicular line, pectoral fan and deltoid cap.
            patch(off(g.sternum, 0, -3, 12), off(g.acromion, -18, -10, 94), 32, 100, 6);
            patch(off(chest, -35, 27, 122), off(g.glenoid, -21, -90, 122), 92, 120, 11 * factor("pectoralis"));
            patch(off(chest, 15, -33, 112), off(chest, 134, -21, 112), 46, 95, -2.5);
            auto arm = side("shoulder"), elbow = side("elbow");
            patch(off(arm, 40, 20, 0), off(rig.attachment("elbow" + tag, .39), 50, 0, 0), 64, 87,
                  10 * factor("deltoid"), 0);
            // Scapular plate and diagonal latissimus sweep.
            patch(off(g.medial, -8, 12, -8), off(g.inferior, 0, -34, -15), 70, 105, 11, -1);
            patch(off(g.medial, -21, 0, -6), off(g.acromion, 2, 0, -60), 38, 85, 6, -1);
            patch(off(waist, 77, -60, -71), off(g.glenoid, -41, -79, -71), 69, 110, 10 * factor("latissimus"), -1);
            patch(off(waist, 0, -55, -109), off(g.medial, -57, 0, -15), 45, 96, 4 * factor("trapezius"), -1);
            // Olecranon, patella, distal vasti, tibial crest and ankle prominences.
            patch(off(elbow, 0, 41, -38), off(elbow, 0, -35, -38), 30, 55, 9, -1);
            auto knee = side("knee"), ankle = side("ankle"),
                 cap = knee_path(rig, sign > 0 ? Side::left : Side::right)[5];
            patch(off(cap, 0, 61, 15), off(cap, 0, -54, 15), 42, 63, 10);
            patch(off(knee, -28, 170, 48), off(knee, -29, 20, 48), 39, 63, 8 * factor("vastus_medialis"));
            patch(off(knee, 40, 236, 27), off(knee, 34, 46, 27), 48, 75, 8 * factor("vastus_lateralis"));
            patch(off(knee, -5, -24, 43), off(ankle, -5, 4, 40), 29, 60, 5);
            patch(off(ankle, 32, 39, 0), off(ankle, 32, -46, 0), 28, 46, 8, 0);
        }
    }
    double offset(PointMm p, PointMm n, double fat) const
    {
        double sum = 0;
        for (auto &r : patches)
        {
            auto dot = [](PointMm a, PointMm b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
            double facing = dot(n, r.normal);
            if (facing <= 0)
                continue;
            PointMm q{p.x - r.center.x, p.y - r.center.y, p.z - r.center.z};
            double along = dot(q, r.axis);
            if (std::abs(along) >= r.length)
                continue;
            PointMm perp{q.x - along * r.axis.x, q.y - along * r.axis.y, q.z - along * r.axis.z};
            double depth = dot(perp, r.normal);
            double k = 1 - along * along / (r.length * r.length) -
                       (dot(perp, perp) - depth * depth) / (r.width * r.width) - depth * depth / (r.depth * r.depth);
            if (k > 0)
                sum += r.height * k * k * facing;
        }
        return 18 * scale * std::tanh(sum / (18 * scale)) * std::exp(-fat / (18 * scale));
    }
};
} // namespace avatelier::detail
