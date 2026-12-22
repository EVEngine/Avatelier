#pragma once
#include "field_math.hpp"
#include <numbers>
namespace avatelier::field
{
// Shape the reference before welding and tetrahedralization. Corrections
// vanish at both attachments and coincide on shared sheet boundaries.
inline void sculpt_fan(AnatomyPart &m, double scale)
{
    int n = int(m.xyz.size() / 3), w = int(m.sheetColumns);
    constexpr double pi = std::numbers::pi;
    if (w)
    {
        bool pec = m.group.starts_with("pectoralis");
        if (!pec && !m.group.starts_with("latissimus"))
            return;
        for (int i = 0; i < n / 2; i++)
        {
            double t = double(i / w) / (n / 2 / w - 1), u = double(i % w) / (w - 1);
            if (t <= 0 || t >= 1)
                continue;
            double arch = std::sin(pi * t), ridge = std::pow(std::sin(pi * u), 2);
            double roll = std::exp(-std::pow((t - .76) / .185, 2)) * arch;
            auto p = read(m, i), q = read(m, i + n / 2);
            double side = p.x < 0 ? -1 : 1;
            double gain = std::clamp(len(p - q) / (10 * scale), .35, 1.35);
            double height = pec ? (7.5 + 8.5 * ridge) * arch * arch * (1.2 - .45 * t) : 1.8 * arch * arch * ridge;
            // Gradually roll the anterior and posterior axillary margins inward.
            P wrap{side * 5.5 * roll, -6 * roll, (pec ? -1. : 1.) * 9 * roll};
            write(m, i, p + wrap * scale + P{0, 0, (pec ? 1. : -1.) * height * scale * gain});
            write(m, i + n / 2, q + wrap * scale);
        }
    }
    else if (m.group.starts_with("deltoid"))
    {
        int head = m.name.starts_with("deltoid_anterior") ? 1 : m.name.starts_with("deltoid_posterior") ? -1 : 0;
        for (int i = 1; i + 23 < n - 1; i += 24)
        {
            P center{};
            for (int j = 0; j < 24; j++)
                center = center + read(m, i + j) * (1. / 24);
            double t = double(1 + (i - 1) / 24) / (1 + (n - 2) / 24);
            double f = std::pow(std::sin(pi * t), 2);
            for (int j = 0; j < 24; j++)
            {
                auto p = read(m, i + j), v = p - center;
                double side = center.x < 0 ? -1 : 1;
                double crest = std::max(0., dot(unit(v), unit(P{side, 0, double(head)})));
                P delta{side * (head ? 1.5 : 6), head ? -1. : 2., -head * 3.2};
                write(m, i + j, p + (delta * scale + v * (.22 * crest + .035) + P{0, head ? 0. : 1.5, v.z * .28}) * f);
            }
        }
    }
}
struct Fascicles
{
    struct Strand
    {
        std::vector<int> ids;
        double rest, shortening;
    };
    std::vector<Strand> paths;
    std::vector<std::array<int, 3>> patches;
    std::vector<double> weights;
    std::vector<std::pair<int, int>> diameter;
    static double length(const std::vector<P> &p, const std::vector<int> &ids)
    {
        double l = 0;
        for (size_t i = 1; i < ids.size(); i++)
            l += len(p[ids[i]] - p[ids[i - 1]]);
        return l;
    }
    void build(const AnatomyPart &m, const std::vector<int> &ids, const std::vector<P> &p, const std::vector<P> &target)
    {
        if (weights.empty())
            weights.resize(p.size());
        int n = int(ids.size()), w = int(m.sheetColumns), cols = w ? w : 24, rows = w ? n / (2 * w) : (n - 2) / 24;
        for (auto f : m.triangles)
        {
            bool start = true, end = true;
            for (int i : f)
            {
                start &= w ? (i >= n / 2 && i < n / 2 + 2 * w) : i <= 24;
                end &= w ? i >= n - 2 * w : i >= n - 25;
            }
            if (!start && !end)
                continue;
            auto a = ids[f[0]], b = ids[f[1]], c = ids[f[2]];
            patches.push_back({a, b, c});
            double share = len(cross(p[b] - p[a], p[c] - p[a])) / 6;
            for (int i : {a, b, c})
                weights[i] += share;
        }
        for (int j = 0; j < cols; j++)
        {
            auto &s = paths.emplace_back();
            for (int r = 0; r < rows; r++)
            {
                int a = w ? r * w + j : 1 + r * 24 + j;
                s.ids.push_back(ids[a]);
                diameter.emplace_back(ids[a], ids[w ? a + n / 2 : 1 + r * 24 + (j + 12) % 24]);
            }
            s.rest = length(p, s.ids);
            s.shortening = std::clamp(1 - length(target, s.ids) / std::max(s.rest, 1e-6), -.18, .24);
        }
    }
    void project(std::vector<P> &x, const std::vector<P> &rest, const std::vector<P> &target,
                 const std::vector<bool> &fixed)
    {
        for (size_t i = 0; i < weights.size(); i++)
            if (weights[i] > 0 && !fixed[i])
                x[i] = x[i] + (target[i] - x[i]) * (.18 * weights[i] / (weights[i] + 12));
        size_t k = 0;
        for (auto &s : paths)
        {
            double shortening =
                .55 * s.shortening + .45 * std::clamp(1 - length(x, s.ids) / std::max(s.rest, 1e-6), -.18, .24);
            for (size_t r = 0; r < s.ids.size(); r++, k++)
            {
                auto [a, b] = diameter[k];
                double t = double(r) / (s.ids.size() - 1), belly = std::sin(std::numbers::pi * t);
                if (r)
                {
                    int prev = s.ids[r - 1];
                    auto v = x[a] - x[prev];
                    double goal = len(rest[a] - rest[prev]) * (1 - shortening * belly);
                    auto step = unit(v) * (.095 * (len(v) - goal));
                    if (!fixed[a])
                        x[a] = x[a] - step;
                    if (!fixed[prev])
                        x[prev] = x[prev] + step;
                }
                auto d = x[a] - x[b];
                double width = len(rest[a] - rest[b]) / std::sqrt(1 - shortening * belly * belly);
                auto step = unit(d) * (.085 * std::clamp(width - len(d), -4., 4.));
                if (!fixed[a])
                    x[a] = x[a] + step;
                if (!fixed[b])
                    x[b] = x[b] - step;
            }
        }
    }
    void record(ShoulderStudy &out, const std::vector<P> &x)
    {
        int base = int(out.solid_nodes_mm.size());
        for (auto f : patches)
        {
            for (int &i : f)
                i += base;
            out.footprints.push_back(f);
        }
        for (auto &s : paths)
        {
            auto &path = out.fibers.emplace_back();
            for (int i : s.ids)
                path.push_back(i + base);
            out.fiber_strain.push_back(length(x, s.ids) / s.rest - 1);
        }
    }
};
} // namespace avatelier::field
