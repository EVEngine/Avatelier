#include "skin_pressure.hpp"
#include "body_layers.hpp"
#include "arm_fit.hpp"
#include "crest_guide.hpp"
#include "arm_profiles.hpp"
#include "avatelier/body/shoulder.hpp"
#include "fascicles.hpp"
#include "field_math.hpp"
#include "muscle_belly.hpp"
#include "shoulder_envelope.hpp"
#include "reference_tables.hpp"
#include "shoulder_fascia.hpp"
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
namespace avatelier
{
using namespace field;
namespace
{
P rotate(P p, P axis, double a)
{
    return p * std::cos(a) + cross(axis, p) * std::sin(a) + axis * (dot(axis, p) * (1 - std::cos(a)));
}
double smooth(double x)
{
    x = std::clamp(x, 0., 1.);
    return x * x * (3 - 2 * x);
}
// Resolve overlaps of several bones as a union. Opposing nearest normals
// can trap a point in a seam, so also test short escape rays there.
P clearance_step(const TissueField &bones, P p, double gap, double scale)
{
    auto hit = bones.sample(p, gap);
    if (hit.component < 0)
        return {};
    P q = p;
    for (int i = 0; i < 5; i++)
    {
        q = q + hit.normal * (gap - hit.distance_mm + .0001);
        hit = bones.sample(q, gap);
        if (hit.component < 0)
            return q - p;
    }
    double best = 16 * scale;
    P step = q - p;
    for (int x = -1; x <= 1; x++)
        for (int y = -1; y <= 1; y++)
            for (int z = -1; z <= 1; z++)
            {
                if (!x && !y && !z)
                    continue;
                auto ray = unit(P{double(x), double(y), double(z)});
                double d = 0;
                for (int i = 0; i < 10 && d < best; i++)
                {
                    auto sample = bones.sample(p + ray * d, gap);
                    if (sample.component < 0)
                    {
                        best = d;
                        step = ray * d;
                        break;
                    }
                    d += std::max(.15 * scale, gap - sample.distance_mm + .0001);
                }
            }
    return step;
}
struct Constraint
{
    std::vector<int> ids;
    double volume;
};
struct Edge
{
    int a, b;
    double length;
    double fiber = 0, blend = 0;
};
struct Cell
{
    std::array<int, 4> id;
    double rest;
};
double determinant(const std::vector<P> &x, const std::array<int, 4> &ids)
{
    auto [a, b, c, d] = ids;
    return dot(x[a] - x[d], cross(x[b] - x[d], x[c] - x[d]));
}
// Local overlapping tetrahedra. Choose the best conditioned opposite
// vertex in bind space once, so a rotation cannot change the reference.
void add_cells(const AnatomyPart &m, const std::vector<int> &ids, const std::vector<P> &rest, std::vector<Cell> &cells)
{
    size_t n = ids.size();
    if (!m.sheetColumns && (n - 2) % 24)
        throw std::invalid_argument("expected 24-point muscle rings");
    for (auto f : m.triangles)
    {
        Cell best{};
        for (size_t i : f)
        {
            if (!m.sheetColumns && (i == 0 || i == n - 1))
                continue;
            size_t j = m.sheetColumns ? (i + n / 2) % n : 1 + (i - 1) / 24 * 24 + ((i - 1) + 12) % 24;
            std::array<int, 4> v{ids[f[0]], ids[f[1]], ids[f[2]], ids[j]};
            if (v[3] == v[0] || v[3] == v[1] || v[3] == v[2])
                continue;
            double r = determinant(rest, v);
            if (std::abs(r) > std::abs(best.rest))
                best = {v, r};
        }
        if (std::abs(best.rest) > 1e-8)
            cells.push_back(best);
    }
}
#include "shoulder_bind.inl"
#include "shoulder_insertion.inl"
#include "shoulder_motion.inl"
#include "deltoid_surface.inl"
#include "shoulder_cap_solid.inl"
#include "upper_arm.inl"
#include "compartment.inl"
#include "active_arm.inl"
#include "template_arm.inl"
#include "regional_fat.inl"
#include "arm_volume.inl"
#include "axillary_link.inl"
#include "material_skin.inl"
#include "membrane.inl"
#include "sliding_skin.inl"
#include "fat_volume.inl"
// The three bands of a fan share particles at both sides of every seam.
void solve_group(ShoulderStudy &out, size_t first, size_t end, const TissueField &bones, const TissueField &deep,
                 double scale, double &slide, int &samples, bool local, bool solid, bool rebuild, bool fibers,
                 const Loads *loads, bool coupled = false, bool layered = false, bool sliding_bed = false,
                 const ShoulderStudy *replay = nullptr, bool continuous = false, const ShoulderStudy *previous = nullptr)
{
    std::map<std::array<float, 3>, int> lookup;
    std::vector<P> x, rest;
    std::vector<bool> fixed;
    std::set<std::pair<int, int>> links;
    std::vector<Edge> edges;
    std::vector<Cell> cells;
    std::vector<Constraint> bands;
    for (size_t k = first; k < end; k++)
    {
        auto &m = out.rest[k];
        auto &band = bands.emplace_back();
        band.volume = muscle_volume_mm3(m);
        size_t n = m.xyz.size() / 3;
        for (size_t i = 0; i < n; i++)
        {
            auto [it, fresh] =
                lookup.emplace(std::array<float, 3>{m.xyz[i * 3], m.xyz[i * 3 + 1], m.xyz[i * 3 + 2]}, int(x.size()));
            if (fresh)
            {
                x.push_back(read(out.driven[k], i));
                rest.push_back(read(m, i));
                fixed.push_back(false);
            }
            int id = it->second;
            band.ids.push_back(id);
            bool pin = m.sheetColumns ? (i >= n / 2 && (i < n / 2 + m.sheetColumns || i >= n - m.sheetColumns) &&
                                         (i % m.sheetColumns == 0 || (i + 1) % m.sheetColumns == 0))
                                      : (i == 0 || i + 1 == n);
            // Couple the tendon insertion across its width, leaving the
            // superficial face free to shear over the pinned deep footprint.
            if (m.deltopectoral && m.sheetColumns && i >= n-m.sheetColumns && i%m.sheetColumns == m.sheetColumns/2)
                pin = true;
            if (pin)
                fixed[id] = true;
        }
        add_cells(m, band.ids, rest, cells);
        for (auto f : m.triangles)
            for (int j = 0; j < 3; ++j)
            {
                int a = band.ids[f[j]], b = band.ids[f[(j + 1) % 3]];
                if (a > b)
                    std::swap(a, b);
                if (links.emplace(a, b).second)
                    edges.push_back({a, b, len(rest[a] - rest[b])});
            }
    }
    const size_t surface = x.size(), probes = cells.size();
    std::vector<std::pair<int, int>> axes;
    std::map<std::pair<int, int>, std::pair<double, double>> material;
    auto tet = [&](int a, int b, int c, int d) {
        Cell t{{a, b, c, d}, 0};
        t.rest = determinant(rest, t.id);
        if (std::abs(t.rest) < 1e-10)
            throw std::invalid_argument("degenerate muscle tetrahedron");

        cells.push_back(t);
    };
    // Sweep a triangular cross section. The same order on shared edges
    // gives neighbouring prisms a common diagonal.
    auto prism = [&](int a, int b, int c, int A, int B, int C) {
        tet(a, b, c, C);
        tet(b, a, B, C);
        tet(a, A, B, C);
    };
    for (size_t k = first; k < end; k++)
    {
        auto &ids = bands[k - first].ids;
        int n = int(ids.size()), w = int(out.rest[k].sheetColumns);
        size_t begin = cells.size();
        int rows = w ? n / (2 * w) : (n - 2) / 24 + 2;
        if (w)
        {
            for (int a = 0; a < n / 2 - w; a++)
                if (a % w != w - 1)
                {
                    int b = a + 1, c = b + w, d = a + w, h = n / 2;
                    prism(ids[a], ids[b], ids[c], ids[a + h], ids[b + h], ids[c + h]);
                    prism(ids[a], ids[d], ids[c], ids[a + h], ids[d + h], ids[c + h]);
                    for (size_t i = cells.size() - 3; i < cells.size(); i++)
                        std::swap(cells[i].id[0], cells[i].id[1]);
                }
        }
        else
        {
            int prev = -1;
            for (int r = 1; r < rows - 1; r++)
            {
                int start = 1 + (r - 1) * 24, center = int(x.size());
                axes.emplace_back(center, ids[start]);
                P bind{}, posed{};
                for (int j = 0; j < 24; j++)
                {
                    bind = bind + rest[ids[start + j]];
                    posed = posed + x[ids[start + j]];
                }
                rest.push_back(bind * (1. / 24));
                x.push_back(posed * (1. / 24));
                fixed.push_back(false);
                for (int j = 0; j < 24; j++)
                {
                    int a = start + j, b = start + (j + 1) % 24;
                    if (r == 1)
                        tet(ids.front(), center, ids[a], ids[b]);
                    else
                        prism(prev, ids[a - 24], ids[b - 24], center, ids[a], ids[b]);
                    if (r == rows - 2)
                        tet(center, ids.back(), ids[a], ids[b]);
                }
                prev = center;
            }
        }
        // Orient the entire connected band consistently. A folded template
        // cell must not be silently reclassified as a valid reference cell.
        double total = 0;
        for (size_t i = begin; i < cells.size(); i++)
            total += determinant(rest, cells[i].id);
        for (size_t i = begin; i < cells.size(); i++)
        {
            auto &t = cells[i];
            if (total < 0)
                std::swap(t.id[0], t.id[1]);
            t.rest = std::max(std::abs(t.rest), .035 * std::abs(total) / (cells.size() - begin));
        }
        // Longitudinal fibres follow corresponding samples of consecutive sections.
        // Blend tensile stiffness over three terminal intervals into the belly.
        auto row = [&](int i) { return w ? (i % (n / 2)) / w : i == 0 ? 0 : i == n - 1 ? rows - 1 : 1 + (i - 1) / 24; };
        for (auto f : out.rest[k].triangles)
            for (int j = 0; j < 3; j++)
            {
                int a = int(f[j]), b = int(f[(j + 1) % 3]);
                int u = row(a), v = row(b);
                double blend = smooth(1. - std::min({u, v, rows - 1 - u, rows - 1 - v}) / 3.);
                bool axial = u != v && (std::abs(a - b) == (w ? w : 24) ||
                                        (!w && (a == 0 || b == 0 || a == n - 1 || b == n - 1)));
                material[std::minmax(ids[a], ids[b])] = {axial ? 1. : 0., blend};
            }
    }
    for (auto &e : edges)
    {
        auto [fiber, blend] = material.at({e.a, e.b});
        e.fiber = fiber;
        e.blend = blend;
    }
    TransferMesh transfer;
    if (rebuild)
    {
        auto old = rest;
        rebuild_bind(rest, fixed, cells, probes, out);
        for (size_t i = 0; i < rest.size(); i++)
            x[i] = x[i] + (rest[i] - old[i]);
        for (auto &e : edges)
            e.length = len(rest[e.a] - rest[e.b]);
        for (size_t k = first; k < end; k++)
        {
            auto &b = bands[k - first];
            auto &m = out.rest[k];
            for (size_t j = 0; j < b.ids.size(); j++)
            {
                write(m, j, rest[b.ids[j]]);
                write(out.driven[k], j, x[b.ids[j]]);
            }
            b.volume = muscle_volume_mm3(m);
            transfer.build(out, b.ids, int(m.sheetColumns), rest, x);
        }
        for (size_t i = 0; i < probes; i++)
        {
            auto &c = cells[i];
            double d = determinant(rest, c.id);
            if (std::abs(d) > 1e-9)
                c.rest = d;
        }
    }
    out.bind_mm.insert(out.bind_mm.end(), rest.begin(), rest.end());
    for (size_t i = probes; i < cells.size(); i++)
    {
        out.bind_inverted += determinant(rest, cells[i].id) <= 0;
        out.bind_min_quality = std::min(out.bind_min_quality, quality(rest, cells[i]));
    }
    std::vector<Cell> solids(cells.begin() + probes, cells.end());
    if (!solid)
        cells.resize(probes);
    // Seat each unique tendon/sheet attachment once, then lock it for all
    // subsequent strain and volume iterations. Preserve the raw drive separately.
    for (size_t i = 0; i < surface; i++)
        if (fixed[i])
        {
            auto correction = clearance_step(bones, x[i], .12 * scale, scale);
            out.max_anchor_shift_mm = std::max(out.max_anchor_shift_mm, len(correction));
            x[i] = x[i] + correction;
        }
    for (size_t k = first; k < end; k++)
    {
        auto &ids = bands[k - first].ids;
        for (size_t j = 0; j < ids.size(); j++)
            if (fixed[ids[j]])
                write(out.driven[k], j, x[ids[j]]);
    }
    std::vector<Belly> bellies;
    if (solid)
        for (size_t k = first; k < end; k++)
            bellies.emplace_back(bands[k - first].ids, out.rest[k].sheetColumns, rest);
    Fascicles bundles;
    if (fibers)
        for (size_t k = first; k < end; k++)
            bundles.build(out.rest[k], bands[k - first].ids, rest, x);
    auto target = x;
    bool trap = out.rest[first].group.starts_with("trapezius");
    if (loads)
    {
        std::vector<P> force(x.size());
        for (size_t k = first; k < end; k++)
        {
            auto &ids = bands[k - first].ids;
            for (size_t j = 0; j < ids.size(); j++)
                force[ids[j]] = force[ids[j]] + (*loads)[k][j];
        }
        for (size_t i = 0; i < surface; i++)
            if (!fixed[i])
                target[i] = target[i] + force[i] * std::min(1., (sliding_bed ? 19. : coupled ? 10. : 3.) * scale / std::max(len(force[i]), 1e-9));
    }
    // Cache contact planes for the next edge relaxation. Redirect compressive
    // strain along the surface instead of repeatedly pushing into the bone.
    std::vector<P> contact(x.size());
    std::vector<P> grad(x.size());
    std::vector<bool> touching(x.size());
    bool repair = false;
    auto local_step = [&](double stiffness) {
        if (!local)
            return;
        for (auto e : edges)
        {
            auto d = x[e.b] - x[e.a];
            double l = len(d);
            int freeCount = !fixed[e.a] + !fixed[e.b];
            if (!freeCount || l < 1e-10)
                continue;
            // Tension-only spring with a compliant toe near the insertion.
            double change = std::max(0., (stiffness > 0 ? .73 : repair ? .60 : .64) * e.length - l);
            if (solid)
            {
                if (stiffness > 0)
                    change += (.06 + .23 * e.fiber + .18 * e.blend * e.fiber) * (e.length - l);
                if (fixed[e.a] != fixed[e.b])
                    change -= .92 * std::max(0., l - (stiffness > 0 ? 1.035 : repair ? 1.42 : 1.23) * e.length);
                else if (!repair && e.fiber && e.blend > 0)
                    change -= .4 * e.blend * std::max(0., l - 1.32 * e.length);
            }
            else if (fixed[e.a] != fixed[e.b])
                change -= .52 * std::max(0., l - (stiffness > 0 ? 1.025 : 1.55) * e.length);
            auto step = d * (change / (freeCount * l));
            if (!fixed[e.a])
                x[e.a] = x[e.a] - step;
            if (!fixed[e.b])
                x[e.b] = x[e.b] + step;
        }
        for (auto &cell : cells)
        {
            auto [a, b, c, d] = cell.id;
            auto A = x[a] - x[d], B = x[b] - x[d], C = x[c] - x[d];
            std::array<P, 4> g{cross(B, C), cross(C, A), cross(A, B), {}};
            g[3] = (g[0] + g[1] + g[2]) * (-1);
            double ratio = dot(A, g[0]) / cell.rest;
            if (stiffness == 0 && ratio >= .22 && (!solid || repair))
                continue;
            if (repair && &cell < cells.data() + probes && ratio > 0)
                continue;
            double norm = 0;
            for (int j = 0; j < 4; j++)
                if (!fixed[cell.id[j]])
                    norm += dot(g[j], g[j]);
            if (norm < 1e-12)
                continue;
            // Retain a weak restoring pressure after edge relaxation to avoid
            // leaving a permanently collapsed or overexpanded cell.
            double pressure = solid && !repair && stiffness == 0 ? .045 : stiffness;
            double change = std::max(pressure * (1 - ratio), .9 * ((stiffness > 0 ? .45
                                                                    : repair      ? .018
                                                                                  : .22) -
                                                                   ratio));
            double lambda =
                std::clamp(change * cell.rest / norm, -2 * scale / std::sqrt(norm), 2 * scale / std::sqrt(norm));
            for (int j = 0; j < 4; j++)
            {
                int i = cell.id[j];
                if (!fixed[i])
                    x[i] = x[i] + g[j] * lambda;
            }
        }
    };
    auto conserve = [&] {
        for (size_t k = first; k < end; k++)
        {
            auto &band = bands[k - first];
            auto &ids = band.ids;
            for (int i : ids)
                grad[i] = {};
            P o = x[ids.front()];
            double volume = 0;
            for (auto f : out.rest[k].triangles)
            {
                int a = ids[f[0]], b = ids[f[1]], c = ids[f[2]];
                P A = x[a] - o, B = x[b] - o, C = x[c] - o;
                auto bc = cross(B, C);
                volume += dot(A, bc);
                grad[a] = grad[a] + bc;
                grad[b] = grad[b] + cross(C, A);
                grad[c] = grad[c] + cross(A, B);
            }
            double norm = 0;
            for (int i : ids)
                if (!fixed[i] && !touching[i])
                    norm += dot(grad[i], grad[i]);
            double lambda = (6 * band.volume - volume) / std::max(norm, 1e-12);
            // A nearly fully seated band can have only one tiny mobile face.
            // Bound the volume Newton step by a physical displacement radius.
            if (rebuild)
            {
                double limit = 1.5 * scale;
                double largest = 0;
                for (int i : ids)
                    if (!fixed[i] && !touching[i])
                        largest = std::max(largest, len(grad[i]));
                double radius = limit / std::max(largest, 1e-12);
                lambda = std::clamp(lambda, -radius, radius);
            }
            for (int i : ids)
                if (!fixed[i] && !touching[i])
                    x[i] = x[i] + grad[i] * lambda;
        }
    };
    auto project = [&](const TissueField &field, double gap, double stiffness, bool faces) {
        for (size_t i = 0; i < surface; ++i)
            if (!fixed[i])
            {
                auto s = field.sample(x[i], gap);
                if (&field == &bones)
                    contact[i] = s.normal;
                if (s.component >= 0)
                    x[i] = x[i] + s.normal * ((gap - s.distance_mm) * stiffness);
            }
        if (!faces)
            return;
        for (size_t k = first; k < end; k++)
        {
            auto &ids = bands[k - first].ids;
            for (auto f : out.rest[k].triangles)
            {
                int a = ids[f[0]], b = ids[f[1]], c = ids[f[2]];
                auto s = field.sample((x[a] + x[b] + x[c]) * (1. / 3), gap);
                if (s.component < 0)
                    continue;
                for (int i : {a, b, c})
                    if (!fixed[i])
                        x[i] = x[i] + s.normal * ((gap - s.distance_mm) * .65);
            }
        }
    };
    // Vary the number of shape relaxation passes if a pinched cell
    // resists projection. Rest topology and attachment targets stay fixed.
    auto relax_group = [&](int passes) {
        for (int pass = 0; pass < passes; ++pass)
        {
            if (pass < 18)
            {
                for (size_t i = 0; i < surface; ++i)
                    if (!fixed[i])
                        x[i] = x[i] + (target[i] - x[i]) * .055;
                for (auto e : edges)
                {
                    P d = x[e.b] - x[e.a];
                    double l = len(d);
                    auto delta = d * ((l < e.length * .6 ? .42 : .23) * (l - e.length) / std::max(1e-9, l));
                    auto relax = [&](int i, P step) {
                        if (fixed[i])
                            return;
                        auto normal = contact[i];
                        auto tangent = step - normal * dot(step, normal);
                        x[i] = x[i] + tangent + normal * std::max(0., dot(step, normal));
                    };
                    relax(e.a, delta);
                    relax(e.b, delta * (-1));
                }
                if (pass % 2 == 0 && pass < 14)
                    project(deep, .25 * scale, .5, false);
            }
            if (pass >= 18)
            {
                for (auto e : edges)
                {
                    P d = x[e.b] - x[e.a];
                    double l = len(d);
                    if (l < e.length * .48 && l > 1e-9)
                    {
                        P push = d * (.48 * (e.length * .48 - l) / l);
                        if (!fixed[e.a])
                            x[e.a] = x[e.a] - push;
                        if (!fixed[e.b])
                            x[e.b] = x[e.b] + push;
                    }
                }
            }
            for (auto &belly : bellies)
                belly.relax(x, fixed, .045);
            if (rebuild)
                transfer.solve(x, fixed);
            if (fibers)
                bundles.project(x, rest, target, fixed);
            local_step(.33);
            conserve();
            project(bones, .38 * scale, 1., pass % 3 == 2 || pass >= 19);
        }
        // Redistribute contact corrections over the free barycentric weights.
        // Stop the local shape springs first, then settle the contact constraints.
        for (int pass = 0; pass < (solid ? 58 : local ? 68 : 46); pass++)
        {
            if (pass < 28)
                for (auto e : edges)
                {
                    P d = x[e.b] - x[e.a];
                    double l = len(d);
                    if (l < .47 * e.length && l > 1e-8)
                    {
                        auto step = d * (.48 * (.47 * e.length - l) / l);
                        if (!fixed[e.a])
                            x[e.a] = x[e.a] - step;
                        if (!fixed[e.b])
                            x[e.b] = x[e.b] + step;
                    }
                }
            // Maintain separation from previously solved deeper muscles
            // during relaxation. Ramp down before exact bone correction.
            if (sliding_bed && out.rest[first].group.starts_with("latissimus") && pass < 48 && pass % 3 == 0)
                project(deep, .45 * scale, .8 * std::min(1., (48-pass)/15.), false);
            repair = solid && pass >= 32;

            if (local && pass < (solid ? 54 : 60))
            {
                local_step(pass < 12 ? .24 : pass < 20 ? .06 : 0.);
                if (pass >= 18)
                    for (int repeat = 0; repeat < (repair ? 8 : 6); repeat++)
                        local_step(0.);
            }

            conserve();
            int hits = 0;
            auto clear = [&](int a, int b, int c, int count) {
                int free = !fixed[a];
                P p = x[a];
                if (count >= 2)
                {
                    p = p + x[b];
                    free += !fixed[b];
                }
                if (count == 3)
                {
                    p = p + x[c];
                    free += !fixed[c];
                }
                if (!free)
                    return;
                auto d = clearance_step(bones, p * (1. / count), .045 * scale, scale);
                if (len(d) < 1e-6)
                    return;
                touching[a] = true;
                if (count >= 2)
                    touching[b] = true;
                if (count == 3)
                    touching[c] = true;
                hits++;
                d = d * (double(count) / free);
                if (!fixed[a])
                    x[a] = x[a] + d;
                if (count >= 2 && !fixed[b])
                    x[b] = x[b] + d;
                if (count == 3 && !fixed[c])
                    x[c] = x[c] + d;
            };
            for (auto e : edges)
                clear(e.a, e.b, 0, 2);
            for (size_t k = first; k < end; k++)
            {
                auto &ids = bands[k - first].ids;
                for (auto f : out.rest[k].triangles)
                    clear(ids[f[0]], ids[f[1]], ids[f[2]], 3);
            }
            for (size_t i = 0; i < surface; i++)
                clear(int(i), 0, 0, 1);
            if (!hits && pass >= (local ? 28 : 5) &&
                (!local || std::none_of(cells.begin(), cells.end(), [&](const Cell &cell) {
                    return determinant(x, cell.id) / cell.rest < (repair ? .01 : .05);
                })))
                break;
        }

        if (solid)
        {
            // Freeze the shape springs. Couple the final determinant constraints
            // to nearby contacts, including edge and face quadrature points.
            std::vector<std::array<int, 3>> faces;
            for (size_t k = first; k < end; k++)
            {
                auto &ids = bands[k - first].ids;
                for (auto f : out.rest[k].triangles)
                    faces.push_back({ids[f[0]], ids[f[1]], ids[f[2]]});
            }
            settle(cells, probes, x, fixed, scale, edges, faces, surface, bones, conserve, touching, rebuild, coupled, layered);
            if (rebuild || std::any_of(cells.begin() + probes, cells.end(), [&](const Cell &c) {
                    return determinant(x, c.id) / c.rest <= 0;
                }))
            {
                // Exact contact projection can pinch an interior node between
                // opposing faces. Couple the residuals if sequential passes cycle.
                auto untangle = [&](bool includeProbes) {
                    const size_t start = includeProbes ? 0 : probes;
                    if (std::none_of(cells.begin() + start, cells.end(),
                                     [&](const Cell &c) { return determinant(x, c.id) / c.rest < .00001; }))
                        return;
                    // Keep nearby bone planes in the same minimization. Otherwise
                    // clearing the bone can immediately undo the volume correction.
                    struct ContactPlane
                    {
                        std::array<int, 3> ids;
                        int n;
                        P normal;
                        double offset;
                    };
                    std::vector<ContactPlane> planes;
                    auto plane = [&](std::array<int, 3> ids, int n) {
                        P center{};
                        for (int k = 0; k < n; k++)
                            center = center + x[ids[k]];
                        center = center * (1. / n);
                        auto sample = bones.sample(center, .2 * scale);
                        if (sample.component >= 0)
                            planes.push_back({ids, n, sample.normal,
                                              dot(center, sample.normal) + .002 * scale - sample.distance_mm});
                    };
                    for (int i = 0; i < int(surface); ++i)
                        plane({i, 0, 0}, 1);
                    for (auto e : edges)
                        plane({e.a, e.b, 0}, 2);
                    for (auto f : faces)
                        plane(f, 3);
                    auto energy = [&](const Nodes &v, Nodes &g) {
                        std::fill(g.begin(), g.end(), P{});
                        double loss = 0;
                        for (size_t j = start; j < cells.size(); ++j)
                        {
                            const auto &cell = cells[j];
                            auto [a, b, c, d] = cell.id;
                            auto A = v[a] - v[d], B = v[b] - v[d], C = v[c] - v[d];
                            auto u = cross(B, C);
                            double error = dot(A, u) / cell.rest - .0005;
                            if (error >= 0)
                                continue;
                            double factor = error / cell.rest;
                            auto h = cross(C, A), w = cross(A, B);
                            loss += error * error;
                            g[a] = g[a] + u * factor;
                            g[b] = g[b] + h * factor;
                            g[c] = g[c] + w * factor;
                            g[d] = g[d] - (u + h + w) * factor;
                        }
                        for (auto &p : planes)
                        {
                            double gap = p.offset;
                            for (int k = 0; k < p.n; k++)
                                gap -= dot(v[p.ids[k]], p.normal) / p.n;
                            if (gap <= 0)
                                continue;
                            loss += gap * gap;
                            for (int k = 0; k < p.n; k++)
                                g[p.ids[k]] = g[p.ids[k]] - p.normal * (gap / p.n);
                        }
                        for (size_t i = 0; i < v.size(); ++i)
                            if (fixed[i])
                                g[i] = {};
                        return .5 * loss;
                    };
                    minimize(x, energy);
                    conserve();
                };
                for (int sweep = 0; sweep < 62; sweep++)
                {
                    bool changed = false;

                    if (sweep < 56)
                    {
                        // Keep a strain floor while restoring signed volume.
                        if (sweep < 24)
                        {
                            double floor = loads && trap ? .735 : .60;
                            for (auto e : edges)
                            {
                                auto v = x[e.b] - x[e.a];
                                double l = len(v);
                                int count = !fixed[e.a] + !fixed[e.b];
                                if (!count || l >= floor * e.length || l < 1e-10)
                                    continue;
                                auto step = v * ((floor * e.length - l) * .65 / (count * l));
                                if (!fixed[e.a])
                                    x[e.a] = x[e.a] - step;
                                if (!fixed[e.b])
                                    x[e.b] = x[e.b] + step;
                                changed = true;
                            }
                        }
                        for (int pass = 0; pass < (sweep < 24 ? 6 : 32); pass++)
                        {
                            bool moved = false;
                            for (size_t j = 0; j < cells.size(); ++j)
                            {
                                auto &cell = cells[j];
                                auto [a, b, c, d] = cell.id;
                                auto A = x[a] - x[d], B = x[b] - x[d], C = x[c] - x[d];
                                auto u = cross(B, C);
                                double ratio = dot(A, u) / cell.rest;
                                // Taper the target near a contact seam. A large fixed
                                // correction can bounce between two opposing planes.
                                double margin = sweep < 24 ? .003 : sweep < 42 ? .0004 : .00008;
                                if (ratio >= margin * .2 || (j < probes && sweep >= 46))
                                    continue;
                                std::array<P, 4> g{u, cross(C, A), cross(A, B), {}};
                                g[3] = (g[0] + g[1] + g[2]) * (-1);
                                double norm = 0;
                                for (int k = 0; k < 4; k++)
                                    if (!fixed[cell.id[k]])
                                        norm += dot(g[k], g[k]);
                                if (norm < 1e-12)
                                    continue;
                                double limit = .25 * scale / std::sqrt(norm);
                                double step = std::clamp((margin - ratio) * cell.rest / norm, -limit, limit);
                                for (int k = 0; k < 4; k++)
                                    if (!fixed[cell.id[k]])
                                        x[cell.id[k]] = x[cell.id[k]] + g[k] * step;
                                moved = changed = true;
                            }
                            if (!moved)
                                break;
                        }
                        if (changed)
                            conserve();
                    }

                    if (sweep >= 24 && sweep < 56)
                        untangle(sweep < 46);
                    auto correct = [&](std::array<int, 3> ids, int n) {
                        P p{};
                        int free = 0;
                        for (int j = 0; j < n; j++)
                        {
                            p = p + x[ids[j]];
                            free += !fixed[ids[j]];
                        }
                        if (!free)
                            return;
                        p = p * (1. / n);
                        if (bones.sample(p, .01).distance_mm >= 0)
                            return;
                        auto delta =
                            clearance_step(bones, p, (sweep < 24 ? .02 : .0005) * scale, scale) * (double(n) / free);
                        for (int j = 0; j < n; j++)
                            if (!fixed[ids[j]])
                            {
                                touching[ids[j]] = true;
                                x[ids[j]] = x[ids[j]] + delta;
                            }
                        changed = true;
                    };
                    for (int i = 0; i < int(surface); i++)
                        correct({i, 0, 0}, 1);
                    for (auto e : edges)
                        correct({e.a, e.b, 0}, 2);
                    for (auto f : faces)
                        correct(f, 3);
                    if (!changed)
                        break;
                    conserve();
                }
            }
        }
    };
    auto initialTransfer = transfer.nodes;
    if (replay)
    {
        const auto offset = out.solid_nodes_mm.size();
        if (offset+x.size() > replay->solid_nodes_mm.size())
            throw std::logic_error("shoulder replay topology mismatch");
        std::copy_n(replay->solid_nodes_mm.begin()+offset,x.size(),x.begin());
    }
    else
        relax_group(24);
    if (!replay && (rebuild || local))
    {
        auto score = [&]() {
            std::pair<int, int> bad{};
            for (size_t j = 0; j < cells.size(); ++j)
                if (determinant(x, cells[j].id) / cells[j].rest <= 0)
                    ++(j < probes ? bad.second : bad.first);
            return bad;
        };
        auto best = score();
        // A compressed fold can settle into different contact sets on
        // consecutive iterations. Try nearby counts if solids still invert.
        for (int passes : {20, 28, 32, 23, 25, 36, 40})
        {
            if (best == std::pair<int, int>{})
                break;
            auto prior = x;
            auto previousTransfer = transfer.nodes;
            x = target;
            transfer.nodes = initialTransfer;
            std::fill(touching.begin(), touching.end(), false);
            std::fill(contact.begin(), contact.end(), P{});
            repair = false;
            relax_group(passes);
            auto candidate = score();
            if (candidate < best)
                best = candidate;
            else
            {
                x = std::move(prior);
                transfer.nodes = std::move(previousTransfer);
            }
        }
    }
    // Relieve short trapezius edges after the fascia contact pass.
    // Reject steps which consume bone clearance or invert a cell.
    if (loads && trap && !continuous && !replay)
    {
        auto trial=x;
        for (auto e:edges)
        {
            auto v=x[e.b]-x[e.a];
            double l=len(v);
            int n=!fixed[e.a]+!fixed[e.b];
            if (!n || l<1e-9 || l>=.85*e.length) continue;
            auto step=v*(std::min(.18*scale,.4*(.85*e.length-l))/(l*n));
            if (!fixed[e.a]) trial[e.a]=trial[e.a]-step;
            if (!fixed[e.b]) trial[e.b]=trial[e.b]+step;
        }
        for (size_t i=0;i<surface;++i)
            if (len(trial[i]-x[i])>1e-9)
            {
                auto hit=bones.sample(trial[i],scale);
                if (hit.component>=0 && hit.distance_mm<0)
                    trial[i]=x[i];
            }
        for (int retry=0;retry<6;++retry)
        {
            bool safe=true;
            for (auto &cell:cells)
                if (determinant(trial,cell.id)/cell.rest<=0){safe=false;break;}
            if (safe){x.swap(trial);break;}
            for (size_t i=0;i<x.size();++i) trial[i]=(trial[i]+x[i])*.5;
        }
    }
    if (continuous)
        settle_motion(out, first, previous, x, rest, fixed, edges, cells, probes, bands, bones, scale);
    else if (replay && (!trap || replay->tendon_strain > .36) && !out.rest[first].group.starts_with("serratus"))
        relax_insertion(out, x, rest, fixed, edges, cells, bundles, bones, scale, replay->tendon_strain > .36, !trap);
    // Re-fit signed surface probes after motion continuation, with
    // the actual solid elements and fixed insertions as hard guards.
    if(out.membrane && continuous)
    {
        auto valid=[&](const auto &v){
            for(auto &t:v)if(determinant(x,t.id)/t.rest<=0)return false;
            return true;
        };
        if(!valid(cells))
        {
            auto original=x;
            auto lift=[&](const Cell &cell){
                auto [a,b,c,d]=cell.id;
                auto A=x[a]-x[d],B=x[b]-x[d],C=x[c]-x[d];
                std::array<P,4> grad{cross(B,C),cross(C,A),cross(A,B),{}};
                double deficit=.0005-dot(A,grad[0])/cell.rest;
                if(deficit<=0)return;
                grad[3]=(grad[0]+grad[1]+grad[2])*(-1.);
                double norm=0;
                for(int j=0;j<4;++j)if(!fixed[cell.id[j]])norm+=dot(grad[j],grad[j]);
                if(norm<1e-12)return;
                double lambda=deficit*cell.rest/norm;
                for(int j=0;j<4;++j)
                {
                    int i=cell.id[j];
                    if(fixed[i])continue;
                    auto q=x[i]+grad[j]*lambda;
                    if(i<int(surface))
                    {
                        auto hit=bones.sample(q,scale);
                        if(hit.component>=0 && hit.distance_mm<0)
                        {
                            double floor=std::min(0.,bones.sample(original[i],scale).distance_mm);
                            if(hit.distance_mm<floor)q=q+hit.normal*(floor-hit.distance_mm);
                        }
                    }
                    x[i]=q;
                }
            };
            for(int k=0;k<128;++k)
            {
                for(auto &t:cells)lift(t);
                for(auto &t:solids)lift(t);
                if(valid(cells) && valid(solids))break;
            }
            if(!valid(solids) || !valid(cells))
            {
                // If simultaneous projection stalls in a narrow contact,
                // try a single free corner. With the other three held
                // fixed, signed volume is affine in that corner.
                x=original;
                for(const auto &t:cells)
                {
                    double r=determinant(original,t.id)/t.rest;
                    if(r>0)continue;
                    auto [a,b,c,d]=t.id;
                    auto A=x[a]-x[d],B=x[b]-x[d],C=x[c]-x[d];
                    std::array<P,4> g{cross(B,C),cross(C,A),cross(A,B),{}};
                    g[3]=(g[0]+g[1]+g[2])*(-1.);
                    double best=scale*scale;
                    auto accepted=x;
                    for(int j=0;j<4;++j)
                    {
                        int i=t.id[j];
                        if(fixed[i])continue;
                        auto hit=bones.sample(original[i],scale);
                        for(double bias:{0.,.5,1.,1.5,2.})
                        {
                            auto v=g[j]*(1/t.rest);
                            auto dir=unit(v)+hit.normal*bias;
                            if(dot(v,dir)<=1.e-9)continue;
                            auto delta=dir*((.0001-r)/dot(v,dir));
                            if(dot(delta,delta)>=best)continue;
                            auto q=original[i]+delta;
                            if(i<int(surface) && bones.sample(q,scale).distance_mm<std::min(0.,hit.distance_mm)-1.e-6)continue;
                            x[i]=q;
                            if(valid(cells) && valid(solids)){best=dot(delta,delta);accepted=x;}
                            x[i]=original[i];
                        }
                    }
                    x=accepted;
                    break;
                }
            }
        }
    }
    for (size_t i = 0; i < surface; i++)
        if (!fixed[i])
        {
            auto s = bones.sample(target[i], 5 * scale);
            if (s.component >= 0)
            {
                auto d = x[i] - target[i];
                slide += len(d - s.normal * dot(d, s.normal));
                ++samples;
            }
        }
    if (!solid)
        for (auto [center, start] : axes)
        {
            P sum{};
            for (int j = 0; j < 24; j++)
                sum = sum + x[start + j];
            x[center] = sum * (1. / 24);
        }
    if (rebuild)
    {
        // Refit the separate elastic surface without disturbing bone clearance.
        auto load = x;
        for (int pass = 0; pass < 6; pass++)
        {
            load = x;
            transfer.solve(load, fixed);
        }
        for (size_t j = 0; j < transfer.host.size(); j++)
        {
            int h = transfer.host[j];
            out.transfer_mm.push_back(fixed[h] ? x[h] : transfer.nodes[j]);
        }
    }
    if (fibers)
        bundles.record(out, x);
    int base = int(out.solid_nodes_mm.size());
    out.solid_nodes_mm.insert(out.solid_nodes_mm.end(), x.begin(), x.end());
    for (auto &t : solids)
    {
        auto ids = t.id;
        double r = determinant(x, ids) / t.rest;
        out.tetrahedra++;
        out.tet_error += std::abs(1 - r);
        if (r <= 0)
        {
            ++out.inverted_tets;
            auto [a, b, c, d] = ids;
            out.tet_flips_mm.push_back((x[a] + x[b] + x[c] + x[d]) * .25);
        }
        // VTK uses det(b-a,c-a,d-a), opposite to determinant().
        std::swap(ids[0], ids[1]);
        for (auto &i : ids)
            i += base;
        out.elements.push_back(ids);
    }
    cells.resize(probes);
    for (auto &cell : cells)
    {
        double r = determinant(x, cell.id) / cell.rest;
        out.probes++;
        out.local_error += std::abs(1 - r);
        out.min_ratio = std::min(out.min_ratio, r);
        if (r <= 0)
        {
            ++out.inversions;
            auto [a, b, c, d] = cell.id;
            out.inverted_centers_mm.push_back((x[a] + x[b] + x[c]) * (1. / 3));
        }
    }
    for (auto e : edges)
        if (e.length > 1e-6)
        {
            double r = len(x[e.a] - x[e.b]) / e.length;
            if (fixed[e.a] != fixed[e.b])
                out.tendon_strain = std::max(out.tendon_strain, r - 1);
            if (trap)
                out.trap_compression = std::max(out.trap_compression, 1 - r);
            if (1 - r > out.peak_compression)
            {
                out.worst_group = out.rest[first].group;
                out.peak_compression = 1 - r;
            }
        }

    for (size_t k = first; k < end; k++)
    {
        auto &m = out.solved[k];
        auto &band = bands[k - first];
        for (size_t j = 0; j < band.ids.size(); ++j)
            write(m, j, x[band.ids[j]]);
        double error = std::abs(muscle_volume_mm3(m) / band.volume - 1);
        if (!std::isfinite(error))
            throw std::runtime_error("invalid muscle volume");
        out.max_volume_error = std::max(out.max_volume_error, error);
    }
}
} // namespace
static ShoulderStudy solve_impl(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side,
                                ShoulderMotion motion, double degrees, bool local, bool solid, bool rebuild,
                                bool fibers, const Loads *loads, bool coupled = false, bool layered = false, bool sliding_bed = false,
                 const ShoulderStudy *replay = nullptr, bool continuous = false, const ShoulderStudy *previous = nullptr, bool rhythm = false, bool compartments=false, bool membrane=false)
{
    if (!std::isfinite(degrees) || degrees < 0 || degrees > (motion == ShoulderMotion::twist ? 60 : 100))
        throw std::invalid_argument("shoulder angle");
    if (parts.empty())
        throw std::invalid_argument("missing anatomy");
    if (fibers && !(local && solid && rebuild))
        throw std::invalid_argument("fibers require rebuilt solids");
    ShoulderStudy out;
    out.membrane=membrane;
    double sign = side == Side::left ? 1. : -1.;
    std::string tag = sign > 0 ? ".L" : ".R";
    auto pose = shoulder_pose(rig, side, motion == ShoulderMotion::lift ? degrees : 0);
    auto A = pose.rest;
    double a = degrees * std::numbers::pi / 180;
    double yaw = motion == ShoulderMotion::reach ? -sign * .18 * a : 0;
    out.scapular_clearance = fit_scapula(pose, side, parts, rig.at("crown").world_mm.y / 1750., yaw);
    auto scap = [&](P p) { return A.sternum + rotate(pose.scapula(p) - A.sternum, {0, 1, 0}, yaw); };
    auto clav = [&](P p) { return A.sternum + rotate(pose.clavicle(p) - A.sternum, {0, 1, 0}, yaw); };
    P axis = unit(rig.at("elbow" + tag).world_mm - A.glenoid);
    auto arm = [&](P p, double t = 1.) {
        P q = p - A.glenoid;
        if (motion == ShoulderMotion::lift)
            return pose.arm(p, t);
        if (motion == ShoulderMotion::reach)
            q = rotate(q, {1, 0, 0}, -a * t);
        if (motion == ShoulderMotion::twist)
            q = rotate(q, axis, -sign * a * t);
        return A.glenoid + (scap(A.glenoid) - A.glenoid) * t + q;
    };
    for (auto &m : parts)
    {
        if (m.tissue != Tissue::bone || m.name.ends_with(sign > 0 ? ".R" : ".L"))
            continue;
        bool blade = m.name.starts_with("scapul") || m.name.starts_with("coracoid") || m.name.starts_with("glenoid") ||
                     m.name.starts_with("acromion");
        bool shaft = m.name.starts_with("humer"), collar = m.name.starts_with("clavicle");
        if (!(blade || shaft || collar || m.name.starts_with("rib") || m.name.starts_with("cartilage") ||
              m.name.starts_with("spinous") || m.name.starts_with("T") || m.name == "sternum" ||
              m.name == "manubrium" || m.name == "skull" || m.name == "xiphoid" || m.name == "hip_bone" + tag))
            continue;
        // Only the fascial bed on the superior rim enters this shoulder study.
        auto &b = m.name == "hip_bone" + tag
                      ? out.bones.emplace_back(detail::crest_guide(rig, side, 0))
                      : out.bones.emplace_back(m);
        if (blade || shaft || collar)
            for (size_t i = 0; i < m.xyz.size() / 3; i++)
            {
                auto p = read(m, i);
                if (continuous && m.name.starts_with("acromion"))
                {
                    // Taper the distal blade and flatten its superior surface.
                    auto u = p-A.acromion;
                    double k = rig.at("crown").world_mm.y/1750.;
                    double f = smooth((sign*u.x/k+14)/29.);
                    p = p+P{sign*3.8*k*f, -.27*u.y*f+1.3*k*f, 2.4*k*f};
                }
                write(b, i, blade ? scap(p) : shaft ? arm(p) : clav(p));
            }
    }
    if (rhythm)
    {
        P gh=arm(A.glenoid);
        P elbow=arm(rig.at("elbow"+tag).world_mm);
        build_arm(out,gh,elbow,scap(A.coracoid),scap(A.glenoid+P{0,-18,0}*(rig.at("crown").world_mm.y/1750.)),
                  sign,motion==ShoulderMotion::twist?a:0.,rig.at("crown").world_mm.y/1750.,
                  len(rig.at("elbow"+tag).world_mm-A.glenoid)/320.);
    }
    if (out.bones.empty())
        throw std::invalid_argument("missing bones");
    TissueField bones(out.bones);
    double slide = 0;
    int count = 0;
    for (std::string group : {"serratus_anterior", "teres_major", "latissimus", "trapezius", "pectoralis", "deltoid"})
    {
        size_t first = out.rest.size();
        for (auto &m : parts)
            if (m.group == group + tag)
            {
                if (!(muscle_volume_mm3(m) > 1e-9))
                    throw std::invalid_argument("invalid rest volume");
                out.rest.push_back(m);
                auto &b = out.driven.emplace_back(m);
                if (m.xyz.size() % 3 || m.xyz.size() < 9 || m.triangles.empty() ||
                    (!m.sheetColumns && (group == "pectoralis" || group == "latissimus" || group == "trapezius")) ||
                    (m.sheetColumns && (m.xyz.size() % (6ull * m.sheetColumns) || m.sheetColumns < 2 ||
                                        m.xyz.size() <= 6ull * m.sheetColumns)))
                    throw std::invalid_argument("invalid muscle topology");
                if (fibers)
                    sculpt_fan(out.rest.back(), rig.at("crown").world_mm.y / 1750.);
                size_t n = m.xyz.size() / 3;
                for (size_t i = 0; i < n; i++)
                {
                    auto p = read(out.rest.back(), i);
                    double t =
                        m.sheetColumns ? double((i % (n / 2)) / m.sheetColumns) / (n / (2 * m.sheetColumns) - 1) : 0.;
                    if (!m.sheetColumns)
                        t = i == 0 ? 0 : i == n - 1 ? 1 : double(1 + (i - 1) / 24) / ((n - 2) / 24 + 1);
                    double w = smooth(t);
                    P start = p, finish = arm(p);
                    if (group == "teres_major" || group == "deltoid")
                        start = m.name.starts_with("deltoid_anterior") ? clav(p) : scap(p);
                    if (group == "serratus_anterior" || group == "trapezius")
                        finish = scap(p);
                    if (group == "pectoralis")
                    {
                        double u = m.name.starts_with("pectoralis_clavicular")
                                       ? 1 - double(i % m.sheetColumns) / (m.sheetColumns - 1)
                                       : 0;
                        start = p + (clav(p) - p) * u;
                    }
                    // Thoracic fibers glide around the rib cage. Delay their
                    // rotation while retaining both attachments exactly.
                    if (coupled && group == "latissimus" && motion == ShoulderMotion::lift)
                        w -= .84 * w * (1 - w) * std::min(1., degrees/90.);
                    if (m.deltopectoral && motion == ShoulderMotion::lift && group == "deltoid")
                    {
                        // Rotate the cap around the humeral head before the
                        // distal shaft sweeps across the pectoral tendon.
                        double cap = 1 - std::pow(1-t, 4.);
                        w += (cap-w)*smooth(degrees/90.);
                    }
                    P posed = start + (finish - start) * w;
                    if (group == "deltoid" || group == "teres_major" || group == "latissimus" || group == "pectoralis")
                        posed = arm(p, w) + (start - p) * (1 - w);
                    write(b, i, posed);
                }
                out.raw.push_back(b);
                out.solved.push_back(b);
            }
        if (first == out.rest.size())
            throw std::invalid_argument("missing shoulder group " + group);
        TissueField deep(std::span<const AnatomyPart>(out.solved).first(first));
        if (group=="deltoid")
        {
            out.cap_node_start=int(out.solid_nodes_mm.size());
            out.cap_tet_start=int(out.elements.size());
            out.pre_cap_error=out.tet_error;
            out.pre_cap_flips=out.inverted_tets;
        }
        solve_group(out, first, out.rest.size(), bones, deep, rig.at("crown").world_mm.y / 1750., slide, count, local,
                    solid && local, rebuild && solid && local, fibers, loads, coupled, layered, sliding_bed, replay, continuous, previous);
    }
    out.tet_error /= std::max(1, out.tetrahedra);
    out.local_error /= std::max(1, out.probes);
    out.mean_slide_mm = slide / std::max(1, count);
    if (rhythm)
    {
        // Closed SC-AC-GH chain. The existing elevation driver supplies
        // the gross motion. Keep its GH centre while rolling the clavicle
        // about SC-GH and the blade about the resulting AC-GH axis.
        P gh=arm(A.glenoid), sc=A.sternum;
        double phase=smooth(degrees/(motion==ShoulderMotion::twist?60.:100.));
        double roll=sign*phase*(motion==ShoulderMotion::reach?.15:motion==ShoulderMotion::lift?.035:-.028);
        double spin=phase*(motion==ShoulderMotion::reach?-.21:motion==ShoulderMotion::lift?-.06:.04);
        auto carry=[&](P q){return gh+rotate(q-gh,unit(gh-sc),roll);};
        P ac=carry(scap(A.acromion));
        auto bladePoint=[&](P q){return gh+rotate(carry(q)-gh,unit(ac-gh),sign*spin);};
        for (auto &m:out.bones)
        {
            bool collar=m.name.starts_with("clavicle");
            if (!(collar || m.name.starts_with("scapul") || m.name.starts_with("coracoid") ||
                m.name.starts_with("glenoid") || m.name.starts_with("acromion"))) continue;
            for(size_t k=0;k<m.xyz.size()/3;++k)
                write(m,k,collar?carry(read(m,k)):bladePoint(read(m,k)));
        }
        for(int h:{1,3,4})
            for(size_t i=0;i<out.arm_heads[h].xyz.size()/3;++i)
            {
                P q=read(out.arm_heads[h],i);
                write(out.arm_heads[h],i,q+(bladePoint(q)-q)*(1.-smooth(double(i/16)/7)));
            }
        if(compartments)add_cuff(out,parts,tag,[&](P p){return bladePoint(scap(p));},arm,rig.at("crown").world_mm.y/1750.);
    }
    return out;
}
ShoulderStudy solve_shoulder(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side, ShoulderMotion motion,
                             double degrees, bool local, bool solid, bool rebuild, bool fibers)
{
    return solve_impl(rig, parts, side, motion, degrees, local, solid, rebuild, fibers, nullptr);
}
ShoulderStudy solve_fascia(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side, ShoulderMotion motion,
                           double degrees, ShoulderStudy *predictor)
{
    auto seed = solve_shoulder(rig, parts, side, motion, degrees, true, true, true, true);
    auto scale = rig.at("crown").world_mm.y / 1750.;
    auto loads = contact_loads(seed, scale, true);
    auto result = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, &loads);
    // Backtrack a contact step if a small insertion absorbs too much load.
    // Keep the full opposing pair at the same scale on both muscles.
    auto penalty = [](const ShoulderStudy &s) {
        return s.inverted_tets + std::max(0., s.peak_compression - .405) + std::max(0., s.tendon_strain - .425);
    };
    for (int step = 0; step < 3 && penalty(result) > 0; step++)
    {
        for (auto &part : loads)
            for (auto &v : part)
                v = v * .5;
        auto trial = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, &loads);
        if (penalty(trial) < penalty(result))
            result = std::move(trial);
    }
    contact_loads(result, scale, false);
    axilla(result, scale);
    if (predictor)
        *predictor = std::move(seed);
    return result;
}
ShoulderStudy contact_proposal(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side,
                              ShoulderMotion motion, double degrees)
{
    auto seed = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, nullptr, true, true, true);
    auto loads = contact_loads(seed, rig.at("crown").world_mm.y / 1750., true, true, true);
    for (auto &band : loads)
        for (auto &p : band)
            p = p * 3.5;
    auto proposal = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, &loads, true, true, true);
    contact_loads(proposal, rig.at("crown").world_mm.y / 1750., false);
    return proposal;
}
ShoulderStudy solve_layers(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side, ShoulderMotion motion,
                           double degrees, const Dimensions &dims, ShoulderStudy *predictor, bool regional_wrap, bool coupled, bool layered)
{
    double scale = rig.at("crown").world_mm.y / 1750.;
    auto previous = solve_fascia(rig, parts, side, motion, degrees);
    auto loads = contact_loads(previous, scale, true, true);
    auto trial = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, &loads);
    contact_loads(trial, scale, false);
    bool accept = trial.overlap_mm < previous.overlap_mm && trial.inverted_tets <= previous.inverted_tets &&
                  trial.peak_compression <= std::max(.405, previous.peak_compression) &&
                  trial.tendon_strain <= std::max(.43, previous.tendon_strain);
    if (accept)
        axilla(trial, scale);
    else
        trial = previous;
    if (coupled)
    {
        // Keep all impulses relative to the same bind target. Accept only
        // simultaneous contact and tendon improvements without new inversions.
        for (int pass = 0; pass < 2; ++pass)
        {
            auto correction = contact_loads(trial, scale, true, true, layered);
            for (size_t k = 0; k < loads.size(); ++k)
                for (size_t j = 0; j < loads[k].size(); ++j)
                    loads[k][j] = loads[k][j] + correction[k][j] * 1.25;
            auto next = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, &loads, true, layered);
            contact_loads(next, scale, false);
            if (next.overlap_mm < trial.overlap_mm && next.tendon_strain <= trial.tendon_strain &&
                next.inverted_tets <= trial.inverted_tets && next.inversions <= trial.inversions &&
                next.peak_compression <= std::max(.40, trial.peak_compression))
            {
                axilla(next, scale);
                trial = std::move(next);
            }
        }
    }
    if (layered && coupled && trial.tendon_strain > .36)
    {
        // A stiff attachment may leave both corrected candidates infeasible.
        // Retry on the same geometry with a compliant attachment transition.
        auto retry = solve_layers(rig, parts, side, motion, degrees, dims, nullptr, regional_wrap, true, false);
        auto consider = [&](ShoulderStudy &candidate) {
            if (candidate.tendon_strain < trial.tendon_strain && candidate.overlap_mm <= trial.overlap_mm &&
                candidate.inverted_tets <= trial.inverted_tets && candidate.inversions <= trial.inversions &&
                candidate.peak_compression <= std::max(.40, trial.peak_compression))
                trial = std::move(candidate);
        };
        consider(retry);
        if (trial.tendon_strain > .36)
        {
            for (double gain : {.45, .8})
            {
                auto light = loads;
                for (auto &band : light)
                    for (auto &p : band)
                        p = p * gain;
                auto alt = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, &light, true, false);
                contact_loads(alt, scale, false);
                axilla(alt, scale);
                consider(alt);
            }
        }
    }
    if (layered && coupled)
    {
        auto alt = contact_proposal(rig, parts, side, motion, degrees);
        if (alt.overlap_mm < trial.overlap_mm && alt.tendon_strain <= std::max(.30, trial.tendon_strain) &&
            alt.peak_compression <= std::max(.35, trial.peak_compression) &&
            alt.inverted_tets <= trial.inverted_tets && alt.inversions <= trial.inversions &&
            alt.tet_error <= trial.tet_error + .012)
        {
            axilla(alt, scale);
            trial = std::move(alt);
        }
    }
    // The broader tendon footprint can concentrate load at intermediate
    // angles. Re-evaluate graded tension with lower contact gains; never
    // replace a solution by one with additional penetration or inversions.
    if (coupled && layered && trial.tendon_strain > .36 &&
        std::any_of(parts.begin(), parts.end(), [](const auto &m) { return m.deltopectoral; }))
    {
        for (double gain : {.6, .95, 1.35})
        {
            auto adjusted = loads;
            for (auto &band : adjusted)
                for (auto &p : band)
                    p = p * gain;
            auto alt = solve_impl(rig, parts, side, motion, degrees, true, true, true, true, &adjusted, true, true, true);
            contact_loads(alt, scale, false);
            if (alt.tendon_strain < trial.tendon_strain && alt.overlap_mm <= trial.overlap_mm &&
                alt.inverted_tets <= trial.inverted_tets && alt.inversions <= trial.inversions &&
                alt.peak_compression <= std::max(.40, trial.peak_compression) && alt.tet_error <= trial.tet_error+.012)
            {
                axilla(alt, scale);
                trial = std::move(alt);
                if (trial.tendon_strain <= .36)
                    break;
            }
        }
    }
    if (predictor)
        *predictor = std::move(previous);
    // Replay only the selected state so compliance cannot change which
    // contact basin wins. Rebuild transfer surfaces and measure the new mesh.
    if (layered && coupled && trial.solved.front().elasticInsertion)
    {
        auto adjusted = solve_impl(rig, parts, side, motion, degrees, true, true, true, true,
                                   nullptr, true, true, false, &trial);
        contact_loads(adjusted, scale, false);
        axilla(adjusted, scale);
        if (adjusted.inverted_tets <= trial.inverted_tets && adjusted.inversions <= trial.inversions &&
            adjusted.tendon_strain <= trial.tendon_strain + 1e-7 &&
            adjusted.peak_compression <= std::max(.40,trial.peak_compression)+1e-7)
            trial = std::move(adjusted);
    }
    if (!trial.skin_surface.xyz.empty())
        return trial;
    drape(trial, scale);
    trial.adipose_surface = extract_layer(trial, 4., &dims, false, regional_wrap);
    trial.skin_surface = extract_layer(trial, 4., &dims, true, regional_wrap);
    trial.adipose_surface.name = "fat";
    trial.skin_surface.name = "skin";
    trial.adipose_surface.tissue=Tissue::fat;
    trial.skin_surface.tissue=Tissue::skin;
    return trial;
}
ShoulderStudy advance_shoulder(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side,
                               ShoulderMotion motion, double degrees, const Dimensions &dims,
                               const ShoulderStudy &seed, const ShoulderStudy *previous, bool shared_cap, bool unified, bool rhythm, bool volumetric, bool compartments, bool active_arm, bool templated, bool linked, bool fixed_skin, bool membrane, bool sliding, bool dynamic_skin, int recovery)
{
    if(recovery<0 || recovery>4 || (recovery && !dynamic_skin) || (previous && previous->recovery!=recovery))
        throw std::invalid_argument("incompatible skin recovery state");
    if((dynamic_skin && !sliding) || (previous && previous->dynamic_skin!=dynamic_skin))
        throw std::invalid_argument("incompatible skin dynamics history");
    if((sliding && !membrane) || (previous && previous->sliding!=sliding))
        throw std::invalid_argument("incompatible sliding history");
    if ((membrane && !fixed_skin) || (previous && previous->membrane!=membrane))
        throw std::invalid_argument("incompatible material history");
    if ((fixed_skin && !linked) || (previous && previous->fixed_skin!=fixed_skin) || (linked && !templated) || (previous && previous->linked!=linked) || (templated && !active_arm) || (previous && previous->templated!=templated) || (active_arm && !compartments) || (previous && previous->active_arm!=active_arm) || (compartments && !volumetric) || (previous && previous->compartments!=compartments) || (volumetric && !rhythm) || (previous && previous->volumetric!=volumetric))
        throw std::invalid_argument("incompatible volumetric history");
    if (rhythm && !unified) throw std::invalid_argument("arm rhythm needs unified solid");
    if (seed.solid_nodes_mm.empty() || (previous && (unified ? previous->predictor_nodes : previous->solid_nodes_mm).size()!=seed.solid_nodes_mm.size()))
        throw std::invalid_argument("missing or incompatible shoulder seed");
    auto s = solve_impl(rig,parts,side,motion,degrees,true,true,true,true,nullptr,true,true,false,
                        &seed,true,previous,rhythm,compartments,membrane);
    if (s.solid_nodes_mm.size()!=seed.solid_nodes_mm.size() ||
        (!seed.elements.empty() && seed.elements!=s.elements) || (previous && !unified && previous->elements!=s.elements))
        throw std::invalid_argument("incompatible shoulder topology");
    double scale = rig.at("crown").world_mm.y/1750.;
    s.volumetric=volumetric; s.compartments=compartments;
    if (shared_cap || unified)
        rebuild_deltoid(s,previous,scale,side,motion,degrees,unified);
    if (unified)
    {
        solve_cap_solid(s,previous,dims,scale,side);
        if (previous && previous->elements!=s.elements)
            throw std::invalid_argument("changed cap topology");
    }
    if (volumetric)
    {
        if(compartments)contour_sections(s);
        s.active_arm=active_arm;
        s.templated=templated;
        s.linked=linked;s.sliding=sliding;s.dynamic_skin=dynamic_skin;s.recovery=recovery;s.fixed_skin=fixed_skin;s.membrane=membrane;
        s.opening=motion==ShoulderMotion::lift?smooth(degrees/90.):0.;
        if(templated)
        {
            fit_atlas(s);
            if(linked)close_lateral_gap(s,scale);
            // Settle the passive template before defining tendon lengths
            // and reference volumes, using the same procedure in both directions.
            separate_arm(s.arm_heads,scale,9,true,true);
        }
        if(active_arm)active_sections(s,previous,motion,degrees);
        arm_volume(s,previous,scale);
        if(active_arm)slide_arm(s,previous,scale);
        if(templated)relax_sheet(s,previous,scale);
        fat_volume(s,previous,scale);
        if(compartments)
        {
            make_septa(s,scale);
            regional_fat(s,previous,dims,scale,side==Side::left?1.:-1.);
        }
    }
    else if (rhythm) separate_arm(s.arm_heads,scale);
    contact_loads(s,scale,false);
    axilla(s,scale);
    drape(s,scale);
    if(linked)connect_folds(s,scale,s.opening);
    s.adipose_surface = extract_layer(s,4.,&dims,false,true,true);
    if(!sliding || !previous)s.skin_surface = extract_layer(s,4.,&dims,true,true,true);
    if(linked && (!sliding || !previous))
    {
        // A diagonal contact can create a handle or pinch in the dual mesh.
        // Retry only ambiguous shells on nearby sampling lattices.
        auto spherical=[](const AnatomyPart &m){
            return 2*(m.xyz.size()/3)==m.triangles.size()+4;
        };
        for(double pitch:{3.96,4.04,3.88,4.12,3.75,4.25,3.5})
        {
            if(spherical(s.skin_surface))break;
            auto trial=extract_layer(s,pitch,&dims,true,true,true);
            if(spherical(trial))s.skin_surface=std::move(trial);
        }
    }
    if (volumetric)
        for(auto &bone:s.bones)
            if(bone.name.starts_with("humerus."))
            {
                auto origin=read(bone,0);
                auto axis=unit(read(bone,bone.xyz.size()/3-1)-origin);
                for(auto layer:{&s.adipose_surface,&s.skin_surface})
                    for(size_t i=0;i<layer->xyz.size()/3;++i)
                    {
                        if(sliding && layer==&s.skin_surface)break;
                        auto p=arm_fit(read(*layer,i),origin,axis,scale,side==Side::left?1.:-1.,motion,degrees);
                        if(active_arm && motion==ShoulderMotion::lift)
                        {
                            // Relax the underside of the proximal fold along the elevated shaft.
                            P v=(p-origin)*(1./scale);
                            double u=dot(v,axis),under=u*axis.y-v.y;
                            double falloff=std::exp(-std::pow((u-43)/81,2)-std::pow((under-71)/58,2)
                                                     -std::pow(v.z/88,2));
                            p.y+=scale*10*smooth(degrees/90.)*falloff*smooth(under/45.);
                            if(templated)
                            {
                                double fold=std::exp(-std::pow((u-12)/87,2)-std::pow((under-88)/72,2)
                                                     -std::pow(v.z/102,2));
                                p.y+=scale*17*fold*smooth(under/68.)*smooth(degrees/90.);
                                if(linked)
                                {
                                    double rim=std::exp(-std::pow((u+15)/85,2)-std::pow((under-98)/85,2)
                                                        -std::pow(v.z/112,2));
                                    p.y+=scale*(15+(fixed_skin?12*smooth((dims.shoulder_mm/scale-420)/45):0))*rim*smooth(under/75.)*s.opening;
                                }
                            }
                        }
                        write(*layer,i,p);
                    }
                break;
            }
    if(sliding)slide_shell(s,previous,scale);
    else if(membrane)
    {
        transport_skin(s,previous,scale,motion,degrees);
        membrane_relax(s,scale,4);
    }
    else if(fixed_skin)material_skin(s,previous,scale);
    if(linked)tissue_exchange(s,scale);
    if(membrane)skin_contact(s,previous,scale);
    if(recovery==4 && !previous)
    {
        s.neutral_bed=s.fat_grid;
        for(size_t i=0;i<s.skin_surface.xyz.size()/3;++i)
            s.material_rest.push_back(read(s.skin_surface,i));
    }
    if(sliding && previous)measure_slip(s,*previous,scale);
    s.adipose_surface.name = "fat";
    s.skin_surface.name = "skin";
    s.adipose_surface.tissue = Tissue::fat;
    s.skin_surface.tissue = Tissue::skin;
    return s;
}
PointMm bind_thorax(Skeleton &rig, std::span<AnatomyPart> parts)
{
    auto sc=rig.at("clavicle.L").world_mm,gh=rig.at("shoulder.L").world_mm;
    double k=rig.at("crown").world_mm.y/1750.;
    PointMm d{0,std::clamp((30.48*k-sc.y+gh.y)*.32,-14*k,14*k),
                std::clamp((4.57*k-sc.z+gh.z)*.04,-3*k,3*k)};
    auto warp=[&](PointMm p){
        double t=std::clamp((std::abs(p.x)-sc.x)/(gh.x-sc.x),0.,1.);
        double y=(p.y-sc.y)/(90*k),z=(p.z-sc.z)/(82*k);
        double w=(1-t*t*(3-2*t))*std::exp(-y*y-z*z);
        p.y+=d.y*w;p.z+=d.z*w;
        return p;
    };
    for(auto &joint:rig.joints)
    {
        joint.world_mm=warp(joint.world_mm);
        PointMm a=joint.parent<0?PointMm{}:rig.joints.at(joint.parent).world_mm;
        auto b=joint.world_mm;
        joint.local_mm={b.x-a.x,b.y-a.y,b.z-a.z};
    }
    for(auto &m:parts)for(size_t i=0;i<m.xyz.size();i+=3)
    {
        auto p=warp({1000.*m.xyz[i],1000.*m.xyz[i+1],1000.*m.xyz[i+2]});
        m.xyz[i+1]=float(p.y*.001);m.xyz[i+2]=float(p.z*.001);
    }
    return d;
}

PointMm register_thorax(ShoulderStudy &s,const Skeleton &rig,Side side)
{
    const std::string suffix=side==Side::left?".L":".R";
    auto gh=rig.at("shoulder"+suffix).world_mm,sc=rig.at("clavicle"+suffix).world_mm;
    double k=rig.at("crown").world_mm.y/1750.;
    // MakeHuman medial clavicle relative to GH. Preserve measured breadth.
    P d{0,std::clamp((30.48*k-sc.y+gh.y)*.32,-14*k,14*k),
          std::clamp((4.57*k-sc.z+gh.z)*.04,-3*k,3*k)};
    auto warp=[&](P p){
        double medial=1-smooth((std::abs(p.x)-std::abs(sc.x))/std::abs(gh.x-sc.x));
        double dy=(p.y-sc.y)/(90*k),dz=(p.z-sc.z)/(82*k);
        return p+d*(medial*std::exp(-dy*dy-dz*dz));
    };
    auto apply=[&](AnatomyPart &m){
        for(size_t i=0;i<m.xyz.size()/3;++i)write(m,i,warp(read(m,i)));
    };
    for(auto group:{&s.bones,&s.solved,&s.driven,&s.raw,&s.arm_heads})
        for(auto &m:*group)apply(m);
    for(auto m:{&s.skin_surface,&s.adipose_surface,&s.arm_sheet,&s.pectoral_sheet,&s.septa,&s.deltoid_surface})apply(*m);
    for(auto group:{&s.fascia_mm,&s.arm_nodes_mm,&s.solid_nodes_mm,&s.fat_grid,&s.cap_fascia,&s.cap_anchors})
        for(auto &p:*group)p=warp(p);
    return d;
}
} // namespace avatelier
