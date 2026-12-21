#include "skin_pressure.hpp"
#include "avatelier/body/body_muscles.hpp"
#include "body_layers.hpp"
#include "muscle_belly.hpp"
#include "tet_sphere.hpp"
#include <numbers>
#include <execution>
#include <exception>
#include <stdexcept>
namespace avatelier
{
namespace
{
using namespace field;
using Tet = std::array<size_t, 4>;
using Nodes = std::vector<P>;
double det(const Nodes &p, Tet t)
{
    auto [a, b, c, d] = t;
    return dot(p[b] - p[a], cross(p[c] - p[a], p[d] - p[a]));
}
struct Cell
{
    Tet ids;
    double volume6;
};
using Fields = std::array<TissueField, 2>;
struct Probe
{
    Tet ids;
    TetSphere sphere;
    std::array<double, 2> clearance;
    P center(const Nodes &p) const
    {
        auto [a, b, c, d] = ids;
        return sphere.center(p[a], p[b], p[c], p[d]);
    }
};
struct BodyBelly
{
    size_t index, tip;
    Nodes rest, x, predicted;
    std::vector<Cell> cells;
    std::array<std::vector<double>, 2> clearance;
    std::vector<Probe> probes;
    void prepare(const Fields &fields)
    {
        predicted = x;
        for (int k = 0; k < 2; ++k)
        {
            clearance[k].resize(tip);
            for (size_t i = 1; i < tip; ++i)
                clearance[k][i] = std::min(0., fields[k].sample(rest[i], 1).distance_mm);
        }
        for (auto &cell : cells)
        {
            auto [a, b, c, d] = cell.ids;
            Probe probe{cell.ids, {rest[a], rest[b], rest[c], rest[d]}, {}};
            for (int k = 0; k < 2; ++k)
            {
                double r = probe.sphere.radius;
                probe.clearance[k] = std::min(r, fields[k].sample(probe.center(rest), r + .01).distance_mm);
            }
            probes.push_back(probe);
        }
    }
    bool active = false, passive = false;
    BodyBelly(size_t id, const AnatomyPart &mesh, const MuscleDrive *drive) : index(id), tip(mesh.xyz.size() / 3 - 1)
    {
        if (mesh.xyz.size() % 3 || mesh.xyz.size() < 78 || (tip - 1) % 24)
            throw std::invalid_argument("expected 24-point loft: " + mesh.name);
        for (size_t i = 0; i <= tip; i++)
            rest.push_back(read(mesh, i));
        auto tet = [&](Tet t) {
            double v = det(rest, t);
            if (!(v > 1e-12))
                throw std::invalid_argument("inverted bind cell: " + mesh.name);
            cells.push_back({t, v});
        };
        // Split each sector prism consistently along the surface diagonal.
        for (size_t i = 1; i < tip; i += 24)
        {
            size_t centre = rest.size();
            P sum{};
            for (size_t j = 0; j < 24; j++)
                sum = sum + rest[i + j];
            rest.push_back(sum * (1. / 24));
            for (size_t j = 0; j < 24; j++)
            {
                size_t a = i + j, b = i + (j + 1) % 24;
                if (i == 1)
                    tet({0, centre, a, b});
                else
                {
                    tet({centre - 1, a - 24, b - 24, b});
                    tet({a - 24, centre - 1, a, b});
                    tet({centre - 1, centre, a, b});
                }
                if (i + 24 == tip)
                    tet({centre, tip, a, b});
            }
        }
        x = rest;
        if (!drive)
            return;
        auto [amount, origin, end] = *drive;
        if (!(amount >= 0 && amount <= 1 && std::isfinite(len(origin) + len(end))))
            throw std::invalid_argument("invalid muscle drive");
        active = amount > 0 || len(origin) > 0 || len(end) > 0;
        if (!active)
            return;
        // Shorten the central fascicles while taking up slack at the ends.
        // Cross-sectional area initially follows inverse axial stretch.
        auto axis = rest[tip] - rest[0];
        double length = len(axis);
        auto direction = unit(axis);
        if (len(end - origin) > .35 * length)
            throw std::invalid_argument("excessive attachment travel");
        x[0] = rest[0] + origin;
        x[tip] = rest[tip] + end;
        for (size_t i = 1, c = tip + 1; i < tip; i += 24, ++c)
        {
            double t = dot(rest[c] - rest[0], direction) / length;
            double angle = 2 * std::numbers::pi * t;
            double stretch = 1 + .31 * amount * std::cos(angle) + dot(end - origin, direction) / length;
            x[c] = rest[c] + origin + (end - origin) * t +
                   axis * (.31 * amount * std::sin(angle) / (2 * std::numbers::pi));
            for (size_t j = i; j < i + 24; j++)
                x[j] = x[c] + (rest[j] - rest[c]) * (1 / std::sqrt(stretch));
        }
    }
    void volume_pass(bool reverse)
    {
        for (size_t j = 0; j < cells.size(); ++j)
        {
            auto &cell = cells[reverse ? cells.size() - 1 - j : j];
            auto [a, b, c, d] = cell.ids;
            auto B = x[b] - x[a], C = x[c] - x[a], D = x[d] - x[a];
            auto u = cross(C, D), v = cross(D, B), w = cross(B, C);
            std::array<P, 4> grad{(u + v + w) * (-1), u, v, w};
            double norm = 0;
            for (int k = 0; k < 4; ++k)
            {
                auto id = cell.ids[k];
                if (!id || id == tip)
                    grad[k] = {};
                norm += dot(grad[k], grad[k]);
            }
            if (norm < 1e-16)
                continue;
            double step = .72 * (cell.volume6 - dot(B, u)) / norm;
            for (int k = 0; k < 4; ++k)
                x[cell.ids[k]] = x[cell.ids[k]] + grad[k] * step;
        }
    }
    // Refine volume and contact together, so the pressure correction
    // cannot simply push a surface sample back through its neighbour.
    void refine(const Fields &fields, BodyMuscles &result, const std::vector<AnatomyPart> &snapshot,
                const std::vector<size_t> &sources,
                const std::vector<AnatomyPart> &before, bool sliding, double stiffness)
    {
        struct Plane
        {
            const Probe *probe;
            P normal;
            double offset, stiffness;
        };
        std::vector<Plane> pressure;
        auto start = x;
        std::array<std::vector<FieldSample>, 2> planes;
        for (int k = 0; k < 2; ++k)
        {
            planes[k].resize(tip);
            for (size_t i = 1; i < tip; i++)
                planes[k][i] = fields[k].sample(start[i], 2);
            for (auto &probe : probes)
            {
                auto q = probe.center(start);
                auto hit = fields[k].sample(q, probe.sphere.radius + .5);
                if (hit.component < 0)
                    continue;
                double gap = probe.clearance[k] - hit.distance_mm;
                if (gap > 0)
                    ++(k ? result.muscle_sphere_contacts : result.bone_sphere_contacts);
                pressure.push_back({&probe, hit.normal, dot(q, hit.normal) + gap, k ? .18 : .45});
            }
        }
        // Freeze a material patch on the opposing belly for this sweep.
        // Its rest-to-current tangential displacement drives bounded shear,
        // while the existing normal constraint remains unilateral.
        struct Interface
        {
            size_t id;
            P normal, drag;
            double load;
        };
        std::vector<Interface> contacts;
        if (sliding)
            for (size_t i = 1; i < tip; ++i)
            {
                auto h = planes[1][i];
                if (h.component < 0)
                    continue;
                double depth = clearance[1][i] - h.distance_mm;
                if (depth <= -.8)
                    continue;
                auto id = sources.at(h.component);
                const auto &mesh = snapshot[id];
                P q = start[i] - h.normal * h.distance_mm;
                P drag{};
                double sum = 0;
                for (size_t v = 0; v < mesh.xyz.size() / 3; ++v)
                {
                    auto a = read(mesh, v);
                    auto d = q - a;
                    double w = 1. / (9. + dot(d, d));
                    drag = drag + (a - read(before[id], v)) * (w * w);
                    sum += w * w;
                }
                drag = drag * (1. / sum);
                double load = std::clamp((.8 + depth) / .8, 0., 2.);
                contacts.push_back({i, h.normal, drag, load});
            }
        auto energy = [&](const Nodes &p, Nodes &grad) {
            std::fill(grad.begin(), grad.end(), P{});
            double loss = 0;
            for (auto &cell : cells)
            {
                auto [a, b, c, d] = cell.ids;
                auto B = p[b] - p[a], C = p[c] - p[a], D = p[d] - p[a];
                auto u = cross(C, D), v = cross(D, B), w = cross(B, C);
                double error = dot(B, u) / cell.volume6 - 1;
                // A steeper penalty below 25% resists cell collapse.
                double barrier = std::min(0., error + .75);
                double f = (2 * error + 40 * barrier) / cell.volume6;
                loss += 2 * error * error + 40 * barrier * barrier;
                grad[a] = grad[a] - (u + v + w) * f;
                grad[b] = grad[b] + u * f;
                grad[c] = grad[c] + v * f;
                grad[d] = grad[d] + w * f;
            }
            // Penalize ripples in the contact displacement, not curvature
            // already present in the contracted anatomical cross-section.
            for (size_t ring = 1; ring < tip; ring += 24)
                for (size_t j = 0; j < 24; ++j)
                {
                    size_t i = ring + j, a = ring + (j + 23) % 24, b = ring + (j + 1) % 24;
                    auto bend = (p[a] - predicted[a]) + (p[b] - predicted[b]) - (p[i] - predicted[i]) * 2;
                    constexpr double k = .003;
                    loss += k * dot(bend, bend);
                    grad[a] = grad[a] + bend * k;
                    grad[b] = grad[b] + bend * k;
                    grad[i] = grad[i] - bend * (2 * k);
                }
            for (auto &plane : pressure)
            {
                auto &probe = *plane.probe;
                double gap = plane.offset - dot(probe.center(p), plane.normal);
                if (gap <= 0)
                    continue;
                loss += plane.stiffness * gap * gap;
                for (int j = 0; j < 4; j++)
                {
                    auto id = probe.ids[j];
                    grad[id] = grad[id] - plane.normal * (plane.stiffness * gap * probe.sphere.weight[j]);
                }
            }
            for (int k = 0; k < 2; ++k)
                for (size_t i = 1; i < tip; i++)
                {
                    const auto &hit = planes[k][i];
                    if (hit.component < 0)
                        continue;
                    double gap = std::max(0., clearance[k][i] - hit.distance_mm - dot(p[i] - start[i], hit.normal));
                    loss += stiffness * gap * gap;
                    grad[i] = grad[i] - hit.normal * (stiffness * gap);
                }
            for (auto &contact : contacts)
            {
                auto [i, n, drag, load] = contact;
                auto d = p[i] - rest[i] - drag;
                auto tangent = d - n * dot(d, n);
                // A smooth friction cap lets large excursions slide instead of
                // welding opposing muscles together.
                constexpr double slip = .6;
                double length = std::sqrt(slip * slip + dot(tangent, tangent));
                double friction = .004 * load;
                loss += 2 * friction * (length - slip);
                grad[i] = grad[i] + tangent * (friction / length);
            }
            if (passive)
                for (size_t i = 1; i < p.size(); ++i)
                {
                    auto d = p[i] - rest[i];
                    loss += .018 * dot(d, d);
                    grad[i] = grad[i] + d * .018;
                }
            grad[0] = grad[tip] = {};
            return .5 * loss;
        };
        minimize(x, energy);
        result.fascia_contacts += contacts.size();
        for (auto [i, n, drag, load] : contacts)
        {
            auto d = x[i] - rest[i] - drag;
            result.peak_fascia_slip_mm = std::max(result.peak_fascia_slip_mm, len(d - n * dot(n, d)));
        }
    }
    void write_surface(AnatomyPart &mesh) const
    {
        for (size_t i = 0; i <= tip; ++i)
            write(mesh, i, x[i]);
    }
};
void calibrate(const Character &posed, Character &fitted, const TissueField &rest, std::vector<double> &offsets)
{
    auto point = [](Vec3 p) { return P{1000. * p[0], 1000. * p[1], 1000. * p[2]}; };
    auto &lift = offsets;
    Nodes axes;
    for (auto n : posed.normals)
        axes.push_back(unit(point(n)));
    // Smooth only the projection directions across tessellation seams.
    for (int pass = 0; pass < 6; ++pass)
    {
        auto next = axes;
        for (auto f : posed.triangles)
            for (int k = 0; k < 3; ++k)
            {
                auto i = f[k], j = f[(k + 1) % 3];
                next[i] = next[i] + axes[j];
                next[j] = next[j] + axes[i];
            }
        for (size_t i = 0; i < axes.size(); ++i)
            axes[i] = unit(next[i]);
    }
    for (int round = 0; round < 3; ++round)
    {
        bool changed = false;
        for (auto f : posed.triangles)
        {
            auto [i, j, k] = f;
            auto a = point(fitted.positions[i]), b = point(fitted.positions[j]), c = point(fitted.positions[k]);
            if (!rest.crosses(a, b, c))
                continue;
            auto axis = unit(axes[i] + axes[j] + axes[k]);
            double d = 18 * rest.sweep(a, b, c, axis * 18);
            if (d <= 0)
                continue;
            for (auto id : f)
            {
                double v = dot(point(fitted.positions[id]) - point(posed.positions[id]), axes[id]);
                lift[id] = std::max(lift[id], std::min(16., v + d + .65));
            }
            changed = true;
        }
        if (!changed)
            break;
        for (int pass = 0; pass < 12; ++pass)
        {
            auto next = lift;
            for (auto f : posed.triangles)
                for (int k = 0; k < 3; ++k)
                {
                    auto i = f[k], j = f[(k + 1) % 3];
                    double falloff = .2 * len(point(posed.positions[i]) - point(posed.positions[j]));
                    next[i] = std::max(next[i], lift[j] - falloff);
                    next[j] = std::max(next[j], lift[i] - falloff);
                }
            lift.swap(next);
        }
        for (size_t i = 0; i < lift.size(); ++i)
            if (lift[i] > 0)
            {
                auto q = point(posed.positions[i]) + axes[i] * lift[i];
                fitted.positions[i] = {float(.001 * q.x), float(.001 * q.y), float(.001 * q.z)};
            }
    }
    // Reject a connected correction as a unit instead of clipping
    // isolated vertices and leaving a discontinuity around a deep cut.
    std::vector<size_t> parent(lift.size());
    for (size_t i = 0; i < parent.size(); ++i)
        parent[i] = i;
    auto root = [&](size_t i) {
        while (i != parent[i])
        {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    };
    for (auto f : posed.triangles)
        for (int k = 0; k < 3; ++k)
        {
            auto i = f[k], j = f[(k + 1) % 3];
            if (lift[i] > 0 && lift[j] > 0)
                parent[root(i)] = root(j);
        }
    std::vector<bool> reject(lift.size());
    std::map<std::pair<unsigned, unsigned>, std::pair<P, P>> edges;
    for (auto f : posed.triangles)
    {
        auto [i, j, k] = f;
        auto a = point(fitted.positions[i]), b = point(fitted.positions[j]), c = point(fitted.positions[k]);
        auto x = point(posed.positions[i]), y = point(posed.positions[j]), z = point(posed.positions[k]);
        auto n = cross(y - x, z - x), m = cross(b - a, c - a);
        if (lift[i] + lift[j] + lift[k] > 0 &&
            (dot(n, m) < .25 * dot(n, n) || (rest.crosses(a, b, c) && !rest.crosses(x, y, z))))
            for (auto id : f)
                reject[root(id)] = true;
        for (int l = 0; l < 3; ++l)
        {
            auto u = f[l], v = f[(l + 1) % 3];
            auto [it, added] = edges.emplace(std::minmax(u, v), std::pair{n, m});
            if (!added && dot(it->second.first, n) >= 0 && dot(it->second.second, m) < 0)
                for (auto id : f)
                    reject[root(id)] = true;
        }
    }
    for (size_t i = 0; i < lift.size(); ++i)
        if (reject[root(i)])
        {
            lift[i] = 0;
            fitted.positions[i] = posed.positions[i];
        }
}
#include "tissue_transport.inl"
bool shoulder(const AnatomyPart &m)
{
    if (m.sheetColumns)
        return true;
    for (auto group : {"deltoid.", "teres_major.", "serratus_anterior."})
        if (m.group.starts_with(group))
            return true;
    return false;
}
} // namespace
BodyMuscles solve_body_muscles(const Character &posed, std::span<const AnatomyPart> anatomy,
                               const std::map<std::string, MuscleDrive> &drives, bool passive_neighbors, TissueHistory *history)
{
    BodyMuscles result;
    std::vector<BodyBelly> bellies;
    auto &bones = result.bones;
    size_t found = 0;
    for (auto &m : anatomy)
    {
        if (m.tissue == Tissue::tendon)
            result.tendons.push_back(m);
        if (m.tissue == Tissue::bone)
            bones.push_back(m);
        if (m.tissue != Tissue::muscle)
            continue;
        size_t index = result.muscles.size();
        result.muscles.push_back(m);
        if (shoulder(m))
            continue;
        auto it = drives.find(m.name);
        found += it != drives.end();
        auto &b = bellies.emplace_back(index, m, it == drives.end() ? nullptr : &it->second);
        result.tetrahedra += b.cells.size();
    }
    if (found != drives.size() || bellies.empty())
        throw std::invalid_argument("unknown or specialized muscle drive");
    result.solids = bellies.size();
    auto before = result.muscles;
    // Broad phase in metres. Keep the two-millimetre band needed for
    // the contact planes, including elongated bones passing through a box.
    struct Bounds
    {
        Vec3 lo{}, hi{};
        explicit Bounds(const AnatomyPart &m)
        {
            if (m.xyz.empty() || m.xyz.size() % 3)
                throw std::invalid_argument("invalid anatomy mesh");
            for (size_t i = 0; i < m.xyz.size(); i++)
            {
                float v = m.xyz[i];
                if (!std::isfinite(v))
                    throw std::invalid_argument("nonfinite anatomy");
                auto k = i % 3;
                lo[k] = i < 3 ? v : std::min(lo[k], v);
                hi[k] = i < 3 ? v : std::max(hi[k], v);
            }
        }
        bool near(const Bounds &b) const
        {
            for (int k = 0; k < 3; k++)
                if (lo[k] > b.hi[k] + .0021 || hi[k] < b.lo[k] - .0021)
                    return false;
            return true;
        }
    };
    std::vector<Bounds> fixed, boxes;
    for (auto &m : bones)
        fixed.emplace_back(m);
    for (auto &m : before)
        boxes.emplace_back(m);
    const auto restBoxes = boxes;
    auto neighbors = [&](const std::vector<AnatomyPart> &meshes, size_t id, std::vector<size_t> *sources = nullptr) {
        const auto &bounds = &meshes == &before ? restBoxes : boxes;
        std::vector<AnatomyPart> rigid, soft;
        for (size_t i = 0; i < bones.size(); i++)
            if (bounds[id].near(fixed[i]))
                rigid.push_back(bones[i]);
        for (size_t i = 0; i < meshes.size(); i++)
            if (i != id && bounds[id].near(bounds[i]))
            {
                soft.push_back(meshes[i]);
                if (sources)
                    sources->push_back(i);
            }
        return Fields{TissueField(rigid), TissueField(soft)};
    };
    auto refresh = [&]() {
        for (auto &b : bellies)
            if (b.active)
            {
                auto &m = result.muscles[b.index];
                b.write_surface(m);
                boxes[b.index] = Bounds(m);
            }
    };
    // Preserve the fitted rest clearance, including pre-existing overlaps.
    // Refresh fields between sweeps so two driven bellies see the same snapshot.
    for (auto &b : bellies)
        if (b.active)
        {
            auto field = neighbors(before, b.index);
            b.prepare(field);
            result.interior_spheres += b.probes.size();
        }
    auto wake = [&](bool secondary) {
        if (!passive_neighbors || !result.interior_spheres)
            return;
        // Discover direct neighbours against the predicted contraction.
        // Compare the same pair at rest to avoid waking intersecting bind meshes.
        for (auto &driver : bellies)
        {
            if (!driver.active || driver.passive != secondary)
                continue;
            auto moved = before[driver.index];
            driver.write_surface(moved);
            Bounds extent(moved);
            TissueField initial(std::span(&before[driver.index], 1)), predicted(std::span(&moved, 1));
            for (auto &other : bellies)
            {
                if (other.active || other.passive || !extent.near(boxes[other.index]))
                    continue;
                for (size_t i = 1; i < other.tip; ++i)
                {
                    auto q = other.rest[i];
                    double penetration = -predicted.sample(q, .1).distance_mm;
                    if (penetration > .05 && penetration > .05 - initial.sample(q, .1).distance_mm)
                    {
                        other.passive = true;
                        break;
                    }
                }
            }
        }
        for (auto &other : bellies)
            if (other.passive)
            {
                if (other.active)
                    continue;
                if (secondary)
                    ++result.secondary_solids;
                other.active = true;
                other.prepare(neighbors(before, other.index));
                ++result.passive_solids;
                result.passive_spheres += other.probes.size();
            }
    };
    wake(false);
    refresh();
    // Each sweep reads the last published surfaces. Only refresh() writes
    // them. Keep diagnostics and exceptions private until all jobs finish.
    struct Job
    {
        BodyBelly *body;
        BodyMuscles stats;
        std::exception_ptr failure;
    };
    std::vector<Job> jobs;
    for (auto &b : bellies)
        jobs.push_back({&b, {}, {}});
    for (int sweep = 0; sweep < 13; sweep++)
    {
        if (sweep == 4)
            wake(true);
        std::for_each(std::execution::par, jobs.begin(), jobs.end(), [&](Job &job) {
            auto &b = *job.body;
            if (!b.active)
                return;
            try
            {
                std::vector<size_t> sources;
                auto field = neighbors(result.muscles, b.index, &sources);
                for (int k = 0; k < 2; ++k)
                    for (size_t i = 1; i < b.tip; ++i)
                    {
                        auto hit = field[k].sample(b.x[i], 1);
                        double deficit = b.clearance[k][i] - hit.distance_mm;
                        if (deficit > 0)
                        {
                            b.x[i] = b.x[i] + hit.normal * (deficit * .8);
                            ++job.stats.contact_samples;
                        }
                    }
                if (sweep < 2)
                    for (int pass = 0; pass < 10; pass++)
                        b.volume_pass(pass % 2);
                else
                    b.refine(field, job.stats, result.muscles, sources, before, passive_neighbors,
                             passive_neighbors && sweep >= 10 ? 14. : 3.);
            }
            catch (...)
            {
                job.failure = std::current_exception();
            }
        });
        for (auto &job : jobs)
            if (job.failure)
                std::rethrow_exception(job.failure);
        refresh();
    }
    for (const auto &job : jobs)
    {
        const auto &s = job.stats;
        result.contact_samples += s.contact_samples;
        result.bone_sphere_contacts += s.bone_sphere_contacts;
        result.muscle_sphere_contacts += s.muscle_sphere_contacts;
        result.fascia_contacts += s.fascia_contacts;
        result.peak_fascia_slip_mm = std::max(result.peak_fascia_slip_mm, s.peak_fascia_slip_mm);
    }
    if (posed.positions.size() != posed.normals.size() || posed.positions.size() != posed.fat_mm.size())
        throw std::invalid_argument("missing skin data");
    for (auto f : posed.triangles)
        for (auto i : f)
            if (i >= posed.positions.size())
                throw std::invalid_argument("skin index");
    Character fitted = posed;
    result.fit_mm.resize(posed.positions.size());
    if (passive_neighbors && result.interior_spheres)
    {
        std::vector<AnatomyPart> active;
        for (auto &b : bellies)
            if (b.active)
                active.push_back(before[b.index]);
        TissueField rest(active);
        auto point = [](Vec3 p) { return P{1000. * p[0], 1000. * p[1], 1000. * p[2]}; };
        calibrate(posed, fitted, rest, result.fit_mm);
        auto &lift = result.fit_mm;
        // Predictor/corrector: compressed pads push the adjacent moving surface back.
        auto pad = detail::body_layers(fitted, before, result.muscles, result.fascia_slide_mm, result.skin_slide_mm);
        std::vector<size_t> compressed;
        for (size_t i = 0; i < lift.size(); ++i)
            if (posed.fat_mm[i] - pad.skin.fat_mm[i] > .0001)
                compressed.push_back(i);
        for (auto &b : bellies)
            if (b.active)
            {
                auto saved = b.x;
                double peak = 0;
                for (size_t j = 1; j < b.tip; ++j)
                {
                    P force{};
                    double weight = 1;
                    for (auto i : compressed)
                    {
                        double loss = posed.fat_mm[i] - pad.skin.fat_mm[i];

                        auto n = point(posed.normals[i]) * .001;
                        auto offset = point(pad.fat_inner[i]) - b.x[j];
                        double w = std::max(0., 1 - dot(offset, offset) / 144.);
                        if (!w || dot(b.x[j] - b.rest[j], n) <= 0)
                            continue;
                        force = force - n * (w * w * std::min(.08, .3 * loss));
                        weight += w * w;
                    }
                    b.x[j] = b.x[j] + force * (1 / weight);
                    peak = std::max(peak, len(force) / weight);
                }
                if (peak > 0)
                {
                    for (int k = 0; k < 6; ++k)
                        b.volume_pass(k % 2);
                    if (std::any_of(b.cells.begin(), b.cells.end(),
                                    [&](auto &c) { return det(b.x, c.ids) < .25 * c.volume6; }))
                        b.x = std::move(saved);
                    else
                        result.peak_reaction_mm = std::max(result.peak_reaction_mm, peak);
                }
            }
        refresh();
    }
    // Refitting local volume can reintroduce a small surface overlap.
    // Settle only those nodes, with a bounded correction and a volume
    // projection on the same snapshot before publishing each round.
    if (passive_neighbors && result.interior_spheres)
        for (int pass = 0; pass < 4; ++pass)
        {
            bool changed = false;
            for (auto &b : bellies)
                if (b.active)
                {
                    auto fields = neighbors(result.muscles, b.index);
                    auto original = b.x;
                    bool moved = false;
                    for (size_t i = 1; i < b.tip; ++i)
                        for (int k = 0; k < 2; ++k)
                        {
                            auto h = fields[k].sample(b.x[i], .1);
                            double depth = b.clearance[k][i] - h.distance_mm;
                            if (depth <= .035)
                                continue;
                            b.x[i] = b.x[i] + h.normal * std::min(.15, .75 * depth);
                            moved = true;
                        }
                    if (!moved)
                        continue;
                    b.volume_pass(pass % 2);
                    if (std::any_of(b.cells.begin(), b.cells.end(),
                                    [&](const auto &c) { return det(b.x, c.ids) < .25 * c.volume6; }))
                        b.x = std::move(original);
                    else
                        changed = true;
                }
            if (!changed)
                break;
            refresh();
        }
    size_t evaluated = 0;
    for (auto &b : bellies)
        if (b.active)
        {
            auto &m = result.muscles[b.index];
            if (b.passive)
                for (size_t i = 1; i < b.tip; ++i)
                    result.passive_displacement_mm = std::max(result.passive_displacement_mm, len(b.x[i] - b.rest[i]));
            auto field = neighbors(result.muscles, b.index);
            for (int k = 0; k < 2; ++k)
            {
                auto &peak = k ? result.peak_muscle_sphere_mm : result.peak_bone_sphere_mm;
                for (auto &q : b.probes)
                    peak = std::max(peak,
                                    q.clearance[k] - field[k].sample(q.center(b.x), q.sphere.radius + .01).distance_mm);
                for (size_t i = 1; i < b.tip; i++)
                    result.peak_contact_mm =
                        std::max(result.peak_contact_mm, b.clearance[k][i] - field[k].sample(b.x[i], 1).distance_mm);
            }
            for (auto &cell : b.cells)
            {
                double ratio = det(b.x, cell.ids) / cell.volume6;
                if (!(ratio > 0))
                    ++result.inversions;
                result.mean_local_error += std::abs(1 - ratio);
                ++evaluated;
            }
            result.max_volume_error = std::max(result.max_volume_error,
                                               std::abs(muscle_volume_mm3(m) / muscle_volume_mm3(before[b.index]) - 1));
        }
    if (result.inversions)
        throw std::runtime_error("inverted muscle under load");
    if (evaluated)
        result.mean_local_error /= evaluated;
    result.layers = detail::body_layers(fitted, before, result.muscles, result.fascia_slide_mm, result.skin_slide_mm);
    if(history)transport(posed,before,result,*history);
    return result;
}
} // namespace avatelier
