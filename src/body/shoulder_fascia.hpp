#pragma once
#include "field_math.hpp"
#include <stdexcept>
namespace avatelier::field
{
using Loads = std::vector<std::vector<P>>;
inline size_t part_index(const ShoulderStudy &s, const std::string &prefix)
{
    for (size_t i = 0; i < s.solved.size(); i++)
        if (s.solved[i].name.starts_with(prefix))
            return i;
    throw std::invalid_argument("missing axillary landmark " + prefix);
}
// A lagged contact pass on the common predictor. Both sides receive
// opposite impulses before the independent bone and volume projections.
inline Loads contact_loads(ShoulderStudy &s, double scale, bool forces, bool sliding = false, bool layered = false)
{
    Loads load;
    for (auto &m : s.solved)
        load.emplace_back(m.xyz.size() / 3);
    s.interface_hits = 0;
    s.overlap_mm = 0;
    for (size_t k = 0; k < s.solved.size(); k++)
    {
        auto &m = s.solved[k];
        TissueField field(std::span<const AnatomyPart>(&m, 1));
        for (size_t l = 0; l < s.solved.size(); l++)
        {
            auto &n = s.solved[l];
            if (n.group == m.group)
                continue;
            for (size_t i = 0; i < load[l].size(); i++)
            {
                P p = read(n, i);
                auto h = field.sample(p, 1.2 * scale);
                if (h.component < 0)
                    continue;
                if (h.distance_mm < -.1)
                {
                    s.interface_hits++;
                    s.overlap_mm -= h.distance_mm;
                }
                if (!forces)
                    continue;
                auto q = p - h.normal * h.distance_mm;
                double best = 1e30;
                size_t near = 0;
                for (size_t j = 0; j < load[k].size(); j++)
                {
                    auto d = read(m, j) - q;
                    double d2 = dot(d, d);
                    if (d2 < best)
                    {
                        near = j;
                        best = d2;
                    }
                }
                auto step = h.normal * (.38 * std::min(5. * scale, 1.2 * scale - h.distance_mm));
                if (sliding)
                {
                    // Relative tangential displacement with Coulomb-limited drag.
                    auto relative = (p - read(s.rest[l], i)) - (read(m, near) - read(s.rest[k], near));
                    auto tangent = relative - h.normal * dot(relative, h.normal);
                    double pressure = std::min(9. * scale, 1.2 * scale - h.distance_mm);
                    step = h.normal * (.78 * pressure) - unit(tangent) * std::min(.075 * pressure, .08 * len(tangent));
                }
                // At the posterior fold counteract a reversed layer order.
                // Use only a posterior bias, retaining tangential mobility.
                if (layered && h.distance_mm < -.1)
                {
                    auto order = [](const AnatomyPart &part) {
                        if (part.name.starts_with("latissimus")) return 2;
                        if (part.name.starts_with("teres_major")) return 1;
                        if (part.name.starts_with("serratus")) return 0;
                        return -1;
                    };
                    int a = order(n), b = order(m);
                    if (a >= 0 && b >= 0 && a != b && p.z < 0)
                        step.z += (a > b ? -1. : 1.) * std::min(4.*scale, -.75*h.distance_mm);
                }
                load[l][i] = load[l][i] + step;
                load[k][near] = load[k][near] - step;
            }
        }
    }
    // Compliant fascia ties carry tension only, allowing tangential sliding.
    if (forces)
    {
        for (auto pair :
             {std::pair{"pectoralis_costal", "serratus_anterior_rib3"}, std::pair{"latissimus_thoracic", "teres_major"},
              std::pair{"pectoralis_clavicular", "deltoid_anterior"}})
        {
            auto a = part_index(s, pair.first), b = part_index(s, pair.second);
            auto &m = s.rest[a];
            if (m.deltopectoral && m.name.starts_with("pectoralis_clavicular"))
            {
                // A sliding rail replaces the nearest-point fascia ties.
                // Pair each outer clavicular row to a monotone interval on
                // the anterior deltoid. Only limit the cross-groove gap.
                size_t rows = m.xyz.size()/(6*m.sheetColumns);
                size_t rings = (load[b].size()-2)/24;
                for (size_t r = 1; r+1 < rows; ++r)
                {
                    size_t i = r*m.sheetColumns;
                    size_t ring = (r*(rings-1)*2)/(3*(rows-1));
                    auto p = read(s.solved[a], i);
                    auto tangent = unit(read(s.solved[a],i+m.sheetColumns)-read(s.solved[a],i-m.sheetColumns));
                    double best = 1e30;
                    size_t hit = 0;
                    for (size_t j = 1+24*ring; j < 1+24*(ring+1); ++j)
                    {
                        double d = len(read(s.solved[b],j)-p);
                        if (d < best) { best = d; hit = j; }
                    }
                    auto delta = read(s.solved[b],hit)-p;
                    delta = delta-tangent*dot(delta,tangent);
                    auto impulse = unit(delta)*std::clamp(.32*(len(delta)-5*scale),-1.5*scale,1.5*scale);
                    load[a][i] = load[a][i]+impulse;
                    load[b][hit] = load[b][hit]-impulse;
                }
                continue;
            }
            for (size_t i = m.xyz.size() / 6; i < m.xyz.size() / 3; i += m.sheetColumns)
            {
                double shortest = 55 * scale;
                int anchor = -1;
                for (int j = 0; j < int(load[b].size()); j++)
                {
                    double d = len(read(m, i) - read(s.rest[b], j));
                    if (d < shortest)
                    {
                        shortest = d;
                        anchor = j;
                    }
                }
                if (anchor < 0)
                    continue;
                auto v = read(s.solved[b], anchor) - read(s.solved[a], i);
                auto impulse = unit(v) * std::clamp(.12 * (len(v) - shortest - 3 * scale), 0., 2 * scale);
                load[a][i] = load[a][i] + impulse;
                load[b][anchor] = load[b][anchor] - impulse;
            }
        }
    }
    return load;
}
// Three connected strips share their two interior rails. The anterior lip
// follows the inferior pectoral edge, the posterior lip follows latissimus.
inline void axilla(ShoulderStudy &s, double scale)
{
    auto &front = s.solved[part_index(s, "pectoralis_costal")];
    auto &back = s.solved[part_index(s, "latissimus_thoracic")];
    auto &teres = s.solved[part_index(s, "teres_major")];
    auto &wall = s.solved[part_index(s, "serratus_anterior_rib3")];
    auto sample = [](const AnatomyPart &m, double t, int j) {
        int w = m.sheetColumns, n = int(m.xyz.size() / 6) / w;
        double r = t * (n - 1);
        int i = std::min(n - 2, int(r));
        return read(m, i * w + j) * (1 - (r - i)) + read(m, (i + 1) * w + j) * (r - i);
    };
    P rib = read(wall, wall.xyz.size() / 6);
    for (int r = 0; r <= 24; r++)
    {
        double t = r / 24.;
        auto a = sample(front, .29 + .71 * t, front.sheetColumns - 1);
        auto b = sample(back, .29 + .71 * t, 2);
        auto major = read(teres, 1 + 24 * std::min(9, int(t * 10)));
        auto axis = unit(b - a);
        auto inward = rib - (a + b) * .5;
        inward = unit(inward - axis * dot(axis, inward));
        for (int j = 0; j <= 16; j++)
        {
            double u = j / 16., arch = 4 * u * (1 - u);
            auto q = a * (1 - u) + b * u + inward * (arch * std::min(36. * scale, len(a - b) * .31));
            if (!s.arm_heads.empty())
            {
                // Span between the two fold lips and recess the axillary floor.
                auto &medial=s.arm_heads[3];
                P sling=read(medial,16*int(t*12));
                q=q+inward*(scale*9*arch*arch*std::sin(t*3.14159265));
                q=q+(sling-q)*(.14*t*t*arch);
            }
            q = q + (major - q) * (.18 * arch * u * t);
            q.y -= scale * std::sin(3.141592653589793 * t) * 6 *
                   (std::exp(-140 * (u - .12) * (u - .12)) + std::exp(-140 * (u - .88) * (u - .88)));
            int id = int(s.fascia_mm.size());
            s.fascia_mm.push_back(q);
            if (r && j)
            {
                auto &faces = j <= 4 ? s.anterior_fold : j > 12 ? s.posterior_fold : s.fascia_faces;
                faces.push_back({id - 18, id - 17, id});
                faces.push_back({id - 18, id, id - 1});
            }
        }
    }
}
} // namespace avatelier::field
