#include "cloth_system.hpp"
#include "avatelier/garment/garment.hpp"
#include "contact.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
namespace avatelier
{
Fabric fabric_preset(std::string_view name)
{
    // Illustrative equivalent spring parameters at the sample's 20 mm resolution.
    if (name == "cotton")
        return {"cotton", 165, 1650, 280, 38, 2.1, .42, .85};
    if (name == "denim")
        return {"denim", 390, 5000, 1200, 520, 3.8, .56, .78};
    if (name == "silk")
        return {"silk", 65, 950, 65, 2, 1.25, .18, .94};
    if (name == "stretch")
        return {"stretch", 215, 22, 9, 3, 3.1, .5, .73};
    throw std::invalid_argument("unknown fabric");
}
void validate_fabric(const Fabric &f)
{
    auto check = [](double x, double lo, double hi) {
        if (!(x >= lo && x <= hi))
            throw std::invalid_argument("invalid fabric");
    };
    check(f.gsm, 30, 1000);
    check(f.stretch, 10, 50000);
    check(f.shear, 1, 50000);
    check(f.bend, 0, 50000);
    check(f.damping, 0, 30);
    check(f.friction, 0, 1);
    check(f.drag, 0, 2);
}
namespace
{
using P = Garment::Point;
P sub(P a, P b)
{
    for (int i = 0; i < 3; i++)
        a[i] -= b[i];
    return a;
}
P add(P a, P b, double w)
{
    for (int i = 0; i < 3; i++)
        a[i] += w * b[i];
    return a;
}
double dot(P a, P b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
P cross(P a, P b)
{
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double len(P a)
{
    return std::sqrt(dot(a, a));
}
// Signed angle between the two opposite vertices projected normal to the edge.
// Coordinates are mm, so angular gradients have units 1/mm.
double hinge(const std::vector<P> &x, const Garment::Fold &fold, std::array<P, 4> &grad)
{
    auto [a, b, c, d] = fold.ids;
    P e = sub(x[b], x[a]), u = sub(x[c], x[a]), v = sub(x[d], x[a]);
    double L = len(e);
    if (L < 1e-8)
        return fold.angle;
    for (auto &k : e)
        k /= L;
    P l = cross(e, u), r = cross(e, v);
    if (std::min(dot(l, l), dot(r, r)) < 1e-10)
        return fold.angle;
    grad[2] = add({}, l, -1 / dot(l, l));
    grad[3] = add({}, r, 1 / dot(r, r));
    grad[1] = add(add({}, grad[2], -dot(e, u) / L), grad[3], -dot(e, v) / L);
    grad[0] = add(add(add({}, grad[1], -1), grad[2], -1), grad[3], -1);
    return std::atan2(dot(l, v), dot(l, r));
}
// Freeze contact coordinates for one substep to resist crossing the separating plane.
struct ClothContact
{
    std::array<int, 4> ids;
    std::array<double, 4> weights;
    P normal;
    double effective;
    bool project(std::vector<P> &x, const std::vector<double> &inv, double thickness) const
    {
        double gap = 0;
        for (int k = 0; k < 4; ++k)
            gap += weights[k] * dot(normal, x[ids[k]]);
        if (gap >= thickness)
            return false;
        for (int k = 0; k < 4; ++k)
        {
            int i = ids[k];
            x[i] = add(x[i], normal, (thickness - gap) * weights[k] * inv[i] / effective);
        }
        return true;
    }
};
using Triangle = std::array<int, 3>;
void detect_contacts(const Garment &g, const std::vector<double> &inv, double thickness,
                     std::vector<ClothContact> &contacts)
{
    const auto &x = g.positions_mm;
    contacts.clear();
    const double margin = 2 * thickness;
    auto emit = [&](std::array<int, 4> ids, std::array<double, 4> w, P delta) {
        double d2 = dot(delta, delta);
        if (d2 >= margin * margin || d2 < 1e-16)
            return;
        double eff = 0;
        for (int i = 0; i < 4; ++i)
            eff += inv[ids[i]] * w[i] * w[i];
        if (eff > 1e-12)
            contacts.push_back({ids, w, add({}, delta, 1 / std::sqrt(d2)), eff});
    };
    auto face = [&](Triangle a, Triangle b) {
        auto [i, j, k] = b;
        P u = sub(x[j], x[i]), v = sub(x[k], x[i]);
        double uu = dot(u, u), vv = dot(v, v), uv = dot(u, v), det = uu * vv - uv * uv;
        if (det < 1e-12)
            return;
        for (int p : a)
        {
            P w = sub(x[p], x[i]);
            double s = (dot(w, u) * vv - dot(w, v) * uv) / det, t = (dot(w, v) * uu - dot(w, u) * uv) / det;
            if (s >= 0 && t >= 0 && s + t <= 1)
                emit({p, i, j, k}, {1, s + t - 1, -s, -t}, add(add(w, u, -s), v, -t));
        }
    };
    auto edges = [&](int i, int j, int k, int l) {
        P u = sub(x[j], x[i]), v = sub(x[l], x[k]), w = sub(x[i], x[k]);
        double a = dot(u, u), b = dot(u, v), c = dot(v, v), d = dot(u, w), e = dot(v, w), det = a * c - b * b;
        if (std::min(a, c) < 1e-12)
            return;
        double s = det > 1e-12 ? std::clamp((b * e - c * d) / det, 0., 1.) : 0;
        double t = std::clamp((b * s + e) / c, 0., 1.);
        s = std::clamp((b * t - d) / a, 0., 1.);
        emit({i, j, k, l}, {1 - s, s, t - 1, -t}, add(add(w, u, s), v, -t));
    };
    struct Box
    {
        P lo, hi;
        Triangle ids;
    };
    std::vector<Box> boxes;
    boxes.reserve(g.faces.size());
    for (auto &f : g.faces)
    {
        auto [a, b, c] = f.vertices;
        Box box{x[a], x[a], f.vertices};
        for (int k = 0; k < 3; ++k)
        {
            box.lo[k] = std::min({x[a][k], x[b][k], x[c][k]});
            box.hi[k] = std::max({x[a][k], x[b][k], x[c][k]});
        }
        boxes.push_back(box);
    }
    std::sort(boxes.begin(), boxes.end(), [](const Box &a, const Box &b) { return a.lo[1] < b.lo[1]; });
    for (size_t i = 0; i < boxes.size(); ++i)
    {
        auto &a = boxes[i];
        for (size_t j = i + 1; j < boxes.size(); ++j)
        {
            auto &b = boxes[j];
            if (b.lo[1] > a.hi[1] + margin)
                break;
            if (a.lo[0] > b.hi[0] + margin || b.lo[0] > a.hi[0] + margin || a.lo[2] > b.hi[2] + margin ||
                b.lo[2] > a.hi[2] + margin)
                continue;
            bool adjacent = false;
            for (int p : a.ids)
                for (int q : b.ids)
                    adjacent |= p == q;
            if (adjacent)
                continue;
            face(a.ids, b.ids);
            face(b.ids, a.ids);
            for (int p = 0; p < 3; ++p)
                for (int q = 0; q < 3; ++q)
                    edges(a.ids[p], a.ids[(p + 1) % 3], b.ids[q], b.ids[(q + 1) % 3]);
        }
    }
}
// Build one hinge per interior edge after sewing. Authored folds take precedence.
std::vector<Garment::Fold> bending_edges(const Garment &g)
{
    std::vector<Garment::Fold> result = g.folds;
    std::map<std::pair<int, int>, int> opposite;
    for (auto &f : g.folds)
        opposite[std::minmax(f.ids[0], f.ids[1])] = -1;
    for (auto &face : g.faces)
        for (int j = 0; j < 3; ++j)
        {
            auto &t = face.vertices;
            int a = t[j], b = t[(j + 1) % 3], c = t[(j + 2) % 3];
            auto [it, fresh] = opposite.emplace(std::minmax(a, b), c);
            if (!fresh && it->second >= 0)
                result.push_back({{a, b, it->second, c}, std::numbers::pi});
        }
    return result;
}

// Joint transforms are absolute rotations with offsets propagated down the bind hierarchy.
struct Pose
{
    double pitch = 0, yaw = 0;
    P offset{};
    P rotate(P p) const
    {
        double c = std::cos(pitch), s = std::sin(pitch), u = std::cos(yaw), v = std::sin(yaw);
        double z = p[1] * s + p[2] * c;
        return {p[0] * u + z * v, p[1] * c - p[2] * s, z * u - p[0] * v};
    }
    P apply(P p) const
    {
        return add(rotate(p), offset, 1);
    }
};
Pose animate(const Character &bind, Character &body, Action action, double t, int bandHeight)
{
    constexpr double pi = std::numbers::pi;
    auto smooth = [](double u) {
        u = std::clamp(u, 0., 1.);
        return u * u * (3 - 2 * u);
    };
    double phase = 2 * pi * (t - .35) / 1.24;
    double envelope = smooth((t - .3) / .4) * smooth((3.7 - t) / .4);
    double walk = action == Action::Walk ? envelope : 0;
    double squat = action == Action::Squat ? smooth((t - .45) / 1.3) * smooth((3.6 - t) / 1.3) : 0;
    double sit = action == Action::Sit ? smooth((t - .4) / 1.55) * smooth((3.95 - t) / 1.45) : 0;
    double raise = action == Action::Raise ? smooth((t - .45) / 1.12) * smooth((3.65 - t) / 1.15) : 0;
    double yaw = action == Action::FastSpin ? 2 * pi * smooth((t - .65) / 1.05)
                 : action == Action::Turn   ? -.5 * pi * smooth((t - .55) / 1.75)
                 : action == Action::Spin   ? 2 * pi * smooth((t - .5) / 2.85)
                                            : 0;
    const auto &joints = bind.skeleton.joints;
    std::vector<Pose> poses(joints.size());
    double ground = -1e9, shift = 0;
    for (size_t j = 0; j < joints.size(); j++)
    {
        auto &joint = joints[j];
        auto name = std::string_view(joint.name);
        double side = name.ends_with(".L") ? 1 : -1;
        double swing = side * std::sin(phase);
        double lift = (action == Action::Turn || action == Action::Spin)
                          ? std::pow(std::max(0., side * std::sin(yaw * 4)), 2)
                          : 0;
        Pose parent = joint.parent < 0 ? Pose{0, yaw} : poses[joint.parent];
        auto &r = poses[j];
        r = parent;
        if (name.starts_with("hip."))
            r.pitch = -1.43 * sit - (side > 0 ? 1.13 * raise : 0) - .98 * squat - .34 * walk * swing - .26 * lift;
        if (name.starts_with("knee."))
            r.pitch = .1 * sit + (side > 0 ? .55 * raise : 0) + .48 * squat + .31 * lift +
                      walk * (-.30 * swing + .55 * std::max(0., side * std::cos(phase)));
        if (name.starts_with("ankle."))
            r.pitch = 0;
        if (name == "lumbar")
            r.pitch = .18 * sit + .31 * squat;
        if (name == "neck")
            r.pitch = 0;
        if (name.starts_with("shoulder."))
            r.pitch = -.9 * sit + .25 * side * raise - 1.34 * squat + .31 * walk * swing;
        auto p = joint.world_mm;
        P pivot{p.x, p.y, p.z};
        r.offset = sub(parent.apply(pivot), r.rotate(pivot));
        if (name.starts_with("ankle."))
        {
            ground = std::max(ground, -r.offset[1]);
            if (action == Action::Squat || action == Action::Sit)
                shift = -r.offset[2];
        }
    }
    P root{0, ground, shift};
    for (size_t i = 0; i < bind.positions.size(); ++i)
    {
        auto b = bind.positions[i], n = bind.normals[i];
        P pos = root, normal{};
        auto &skin = bind.skin[i];
        for (int k = 0; k < 4; ++k)
            if (skin.weights[k] > 0)
            {
                auto &r = poses[skin.joints[k]];
                pos = add(pos, r.apply({1000. * b[0], 1000. * b[1], 1000. * b[2]}), skin.weights[k]);
                normal = add(normal, r.rotate({n[0], n[1], n[2]}), skin.weights[k]);
            }
        for (int k = 0; k < 3; k++)
        {
            body.positions[i][k] = float(pos[k] * .001);
            body.normals[i][k] = float(normal[k]);
        }
    }
    // Blend the pelvic and lumbar orientations while following the upper rim centre.
    const auto &lumbar = bind.skeleton.at("lumbar");
    auto waist = poses[size_t(&lumbar - joints.data())];
    P center{0, lumbar.world_mm.y + bandHeight, 0};
    P target = waist.apply(center);
    waist.pitch *= .35;
    waist.offset = sub(target, waist.rotate(center));
    waist.offset = add(waist.offset, root, 1);
    return waist;
}

} // namespace
detail::ClothSystem detail::prepare_cloth(const Garment &g, double dt, bool continuous)
{
    const auto &x = g.positions_mm;
    const auto &f = g.fabric;
    ClothSystem m;
    auto &[inv, alpha, hinges, rim, hem, mass_g] = m;
    inv.resize(x.size());
    for (auto &face : g.faces)
    {
        auto [a, b, c] = face.corners;
        // Flat mm² to kg. Each face contributes equally to its three particles.
        double mass = .5e-9 * f.gsm * len(cross(sub(g.flat_mm[b], g.flat_mm[a]), sub(g.flat_mm[c], g.flat_mm[a])));
        m.mass_g += 1000 * mass;
        for (int i : face.vertices)
            inv[i] += mass / 3;
    }
    double low = std::min_element(x.begin(), x.end(), [](P a, P b) { return a[1] < b[1]; })->at(1);
    for (size_t i = 0; i < x.size(); ++i)
    {
        if (!(inv[i] > 0))
            throw std::invalid_argument("zero particle mass");
        if (g.pinned[i] && g.band_anchor)
            rim.push_back(int(i));
        inv[i] = g.pinned[i] && !g.band_anchor ? 0 : 1 / inv[i];
        if (x[i][1] < low + 12)
            hem.push_back(int(i));
    }
    for (auto &s : g.springs)
    {
        double k = s.kind == Garment::Kind::Stretch ? f.stretch
                   : s.kind == Garment::Kind::Shear ? f.shear
                   : continuous                     ? 0
                                                    : f.bend;
        size_t edge = alpha.size();
        if (s.kind == Garment::Kind::Stretch && !g.warp_edges.empty())
            k *= g.band_edges[edge] ? g.band_ratio : g.warp_edges[edge] ? g.warp : g.weft;
        alpha.push_back(k > 0 ? 1 / (k * dt * dt) : -1);
    }
    hinges = continuous ? bending_edges(g) : g.folds;
    return m;
}

void detail::pose_cloth(const Character &bind, Character &body, const Garment &initial, Action action, double time,
                        std::vector<Garment::Point> &targets)
{
    auto root = animate(bind, body, action, time, initial.waistband_mm);
    for (size_t i = 0; i < targets.size(); ++i)
        if (initial.pinned[i])
            targets[i] = root.apply(initial.positions_mm[i]);
}

double fold_angle(const Garment &g, const Garment::Fold &fold)
{
    std::array<P, 4> grad{};
    return hinge(g.positions_mm, fold, grad);
}
Motion simulate(Garment &g, const BodyRecipe &recipe, int frames, double gust, const FrameSink &sink,
                SimulationOptions options)
{
    auto f = g.fabric;
    validate_fabric(f);
    auto &x = g.positions_mm;
    if (options.iterations < 1 || options.iterations > 128 ||
        !(options.separation_mm >= 0 && options.separation_mm <= 10) || frames < 1 || frames > 1440 ||
        !(std::abs(gust) <= 10) || x.empty() || g.springs.empty())
        throw std::invalid_argument("invalid simulation");
    std::optional<Character> body;
    std::optional<detail::BodySurface> surface;
    if (g.clearance_mm >= 0)
    {
        body = build_character(recipe);
        surface.emplace(*body);
    }
    std::optional<Character> bind;
    const auto initial = x;
    if (options.action != Action::Still)
    {
        if (!body || g.folds.empty())
            throw PatternError(0, "motion requires a fitted pleated skirt");
        bind = *body;
    }
    std::vector<P> motion(x.size());
    const int substeps = (g.woven || g.band_anchor > 0) ? 20 : 10;
    double dt = 1. / (24 * substeps);
    const double scale = recipe.dimensions.height_mm / 1750.;
    // Analytic padded bench extending across the hips. Planes join at a rounded lip.
    auto bench = [&](P &point) {
        double y = point[1] - 355 * scale, z = point[2] + 270 * scale;
        double radius = 43 * scale;
        if (y >= radius || z >= radius)
            return;
        if (y <= 0 || z <= 0)
        {
            if (y > z)
                point[1] += radius - y;
            else
                point[2] += radius - z;
        }
        else
        {
            double l = std::hypot(y, z);
            if (l < radius)
            {
                point[1] += y * (radius / l - 1);
                point[2] += z * (radius / l - 1);
            }
        }
    };
    auto system = detail::prepare_cloth(g, dt, options.continuous_bending);
    auto &[inv, alpha, hinges, rim, hem, mass] = system;
    std::vector<double> lambda(g.springs.size());
    std::vector<P> v(x.size()), prev = x, force(x.size()), normal(x.size());
    std::vector<double> gap(x.size());
    Motion m;
    m.mass_g = mass;
    std::vector<P> targets = initial, anchors(x.size());
    std::vector<double> load(x.size()), crease(g.folds.size(), g.crease_nmm);
    std::vector<double> multipliers(hinges.size());
    std::vector<ClothContact> contacts;
    auto record = [&]() {
        if (options.measure_contacts && surface)
        {
            m.inside_vertices = 0;
            m.min_body_distance_mm = std::numeric_limits<double>::infinity();
            for (auto point : x)
            {
                double distance = surface->project(point, 0, false);
                m.min_body_distance_mm = std::min(m.min_body_distance_mm, distance);
                m.inside_vertices += distance < 0;
            }
        }
        m.hem_y_mm = m.hem_z_mm = m.peak_strain = 0;
        for (auto i : hem)
        {
            m.hem_y_mm += x[i][1] / hem.size();
            m.hem_z_mm += x[i][2] / hem.size();
        }
        for (auto &s : g.springs)
            if (s.kind != Garment::Kind::Bend)
                m.peak_strain = std::max(m.peak_strain, std::abs(len(sub(x[s.a], x[s.b])) / s.length - 1));
        if (bind && sink)
        {
            m.body_mm.clear();
            for (auto p : body->positions)
                m.body_mm.push_back({1000. * p[0], 1000. * p[1], 1000. * p[2]});
        }
        if (sink)
            sink(m, g);
    };
    record();
    for (int tick = 1; tick <= frames * substeps; ++tick)
    {
        m.seconds = tick * dt;
        double pulse = std::sin(std::numbers::pi * std::clamp((m.seconds - 1.) / 1.5, 0., 1.));
        m.wind = gust * pulse * pulse;
        std::fill(force.begin(), force.end(), P{});
        for (auto &face : g.faces)
        {
            auto [a, b, c] = face.vertices;
            auto n = cross(sub(x[b], x[a]), sub(x[c], x[a]));
            double area2 = len(n);
            if (area2 < 1e-9)
                continue;
            P air = {0, 0, m.wind};
            for (int i : face.vertices)
                air = add(air, v[i], -1. / 3000);
            double speed = dot(n, air) / area2;
            // Projected pressure, two-sided. n carries twice the area in mm².
            double q = 1.225 * f.drag * speed * std::abs(speed) * 1e-6 / 12;
            for (int i : face.vertices)
                force[i] = add(force[i], n, q);
        }
        prev = x;
        if (bind)
        {
            Pose root = animate(*bind, *body, options.action, m.seconds, g.waistband_mm);
            m.yaw_rad = root.yaw;
            surface->refit();
            for (size_t i = 0; i < x.size(); ++i)
                if (g.pinned[i])
                {
                    targets[i] = root.apply(initial[i]);
                    if (!g.band_anchor)
                        x[i] = targets[i];
                }
        }
        if (options.separation_mm > 0)
            detect_contacts(g, inv, options.separation_mm, contacts);
        if (surface)
            for (size_t i = 0; i < x.size(); ++i)
                if (inv[i])
                    gap[i] = surface->project(x[i], 0, false, &normal[i], &motion[i]) - g.clearance_mm;
        for (size_t i = 0; i < x.size(); ++i)
            if (inv[i])
            {
                v[i] = add(v[i], force[i], dt * 1000 * inv[i]);
                v[i][1] -= 9810 * dt;
                x[i] = add(x[i], v[i], dt);
            }
        if (options.neural_step)
        {
            // One learned predictor per inertial step. History starts at zero.
            // Use the same frozen contact planes as the subsequent XPBD sweeps.
            const auto predicted = x;
            std::vector<P> grad(x.size());
            auto objective = [&](bool differentiate) {
                double energy = 0;
                for (size_t j = 0; j < alpha.size(); ++j)
                {
                    if (alpha[j] <= 0)
                        continue;
                    const auto &s = g.springs[j];
                    auto d = sub(x[s.a], x[s.b]);
                    double l = len(d), error = l - s.length;
                    energy += error * error / alpha[j];
                    if (differentiate && l > 1e-10)
                    {
                        double w = error / (l * alpha[j]);
                        grad[s.a] = add(grad[s.a], d, w);
                        grad[s.b] = add(grad[s.b], d, -w);
                    }
                }
                for (auto &c : contacts)
                {
                    double error = -options.separation_mm;
                    for (int k = 0; k < 4; k++)
                        error += c.weights[k] * dot(c.normal, x[c.ids[k]]);
                    if (error >= 0)
                        continue;
                    energy += error * error / c.effective;
                    if (differentiate)
                        for (int k = 0; k < 4; k++)
                            grad[c.ids[k]] = add(grad[c.ids[k]], c.normal, error * c.weights[k] / c.effective);
                }
                for (size_t i = 0; i < x.size(); i++)
                    if (inv[i])
                    {
                        auto shift = sub(x[i], predicted[i]);
                        energy += dot(shift, shift) / inv[i];
                        if (!surface)
                            continue;
                        double error = std::min(0., gap[i] + dot(sub(x[i], prev[i]), normal[i]));
                        energy += error * error / inv[i];
                        if (differentiate)
                            grad[i] = add(grad[i], normal[i], error / inv[i]);
                    }
                return energy;
            };
            double before = objective(true), sum = 0;
            size_t freeCount = 0;
            for (size_t i = 0; i < x.size(); i++)
                if (inv[i])
                {
                    sum += dot(grad[i], grad[i]);
                    ++freeCount;
                }
            if (sum > 0)
            {
                double rms = std::sqrt(sum / (3 * freeCount));
                std::vector<float> features(x.size() * 9);
                for (size_t i = 0; i < x.size(); i++)
                    if (inv[i])
                        for (int k = 0; k < 3; k++)
                            features[9 * i + k] = float(10 * std::tanh(grad[i][k] / (10 * rms)));
                auto update = options.neural_step(features);
                if (update.size() != x.size() * 3 ||
                    !std::all_of(update.begin(), update.end(), [](float v) { return std::isfinite(v); }))
                    throw std::invalid_argument("invalid neural update");
                for (double step = 1; step >= 1. / 16; step *= .5)
                {
                    for (size_t i = 0; i < x.size(); i++)
                        if (inv[i])
                            for (int k = 0; k < 3; k++)
                                x[i][k] = predicted[i][k] + step * std::clamp(1000. * update[i * 3 + k], -.25, .25);
                    if (objective(false) < before)
                    {
                        ++m.neural_accepted;
                        break;
                    }
                    x = predicted;
                }
            }
        }
        // Freeze strain-dependent crease compliance for the substep.
        if (g.release > 0)
        {
            std::fill(load.begin(), load.end(), 0.);
            for (auto &s : g.springs)
                if (s.kind == Garment::Kind::Stretch)
                {
                    double strain = len(sub(prev[s.a], prev[s.b])) / s.length - 1;
                    for (int id : {s.a, s.b})
                        load[id] = std::max(load[id], strain);
                }
            for (size_t j = 0; j < g.folds.size(); ++j)
            {
                auto ids = g.folds[j].ids;
                double u = std::clamp((std::max(load[ids[0]], load[ids[1]]) - .01) / .06, 0., 1.);
                crease[j] = g.crease_nmm * (1 - g.release * u * u * (3 - 2 * u));
            }
        }
        for (int i : rim)
            anchors[i] = {};
        // XPBD multipliers accumulate over iterations, reset each substep.
        std::fill(multipliers.begin(), multipliers.end(), 0);
        std::fill(lambda.begin(), lambda.end(), 0);
        for (int iter = 0; iter < options.iterations; ++iter)
        {
            for (int i : rim)
            {
                double c = 1 / (g.band_anchor * dt * dt);
                P delta = add(sub(targets[i], x[i]), anchors[i], -c);
                P dl = add({}, delta, 1 / (inv[i] + c));
                anchors[i] = add(anchors[i], dl, 1);
                x[i] = add(x[i], dl, inv[i]);
            }
            for (size_t j = 0; j < g.springs.size(); ++j)
            {
                size_t k = iter % 2 ? g.springs.size() - 1 - j : j;
                const auto &s = g.springs[k];
                int a = s.a, b = s.b;
                if (alpha[k] < 0 || inv[a] + inv[b] == 0)
                    continue;
                auto d = sub(x[a], x[b]);
                double l = len(d);
                if (l < 1e-9)
                    continue;
                double dl = (s.length - l - alpha[k] * lambda[k]) / (inv[a] + inv[b] + alpha[k]);
                lambda[k] += dl;
                x[a] = add(x[a], d, inv[a] * dl / l);
                x[b] = add(x[b], d, -inv[b] * dl / l);
            }
            if (!hinges.empty())
            {
                // N mm to kg mm^2/s^2.

                for (size_t j = 0; j < hinges.size(); j++)
                {
                    size_t k = iter % 2 ? hinges.size() - 1 - j : j;
                    auto &fold = hinges[k];
                    // Convert the 20 mm reference material bend coefficient to a rotational stiffness.
                    double stiffness = k < g.folds.size() ? crease[k] : f.bend * .008;
                    if (stiffness <= 0)
                        continue;
                    double compliance = 1 / (1000 * stiffness * dt * dt);
                    std::array<P, 4> grad{};
                    double error = std::remainder(fold.angle - hinge(x, fold, grad), 2 * std::numbers::pi);
                    double denom = compliance;
                    for (int q = 0; q < 4; q++)
                        denom += inv[fold.ids[q]] * dot(grad[q], grad[q]);
                    double dl = (error - compliance * multipliers[k]) / denom;
                    multipliers[k] += dl;
                    for (int q = 0; q < 4; q++)
                    {
                        int id = fold.ids[q];
                        x[id] = add(x[id], grad[q], inv[id] * dl);
                    }
                }
            }
            // Woven yarn locks under tension. Limit further extension after the compliant solve.
            if (g.woven)
            {
                for (auto &s : g.springs)
                {
                    if (s.kind == Garment::Kind::Bend)
                        continue;
                    int a = s.a, b = s.b;
                    double w = inv[a] + inv[b];
                    if (w == 0)
                        continue;
                    auto d = sub(x[b], x[a]);
                    double l = len(d), maxLength = s.length * (s.kind == Garment::Kind::Shear ? 1.15 : 1.10);
                    if (l > maxLength)
                    {
                        double move = (l - maxLength) / (w * l);
                        x[a] = add(x[a], d, move * inv[a]);
                        x[b] = add(x[b], d, -move * inv[b]);
                    }
                }
            }
            // A long edge can cut across a convex knee even with both endpoints outside.
            if (surface && g.band_anchor && iter == options.iterations-1)
            {
                for (auto &s : g.springs)
                {
                    int a = s.a, b = s.b;
                    if (s.kind == Garment::Kind::Bend || std::min(gap[a], gap[b]) > 8 || inv[a] + inv[b] == 0)
                        continue;
                    P mid = add(x[a], sub(x[b], x[a]), .5), q = mid;
                    if (surface->project(q, g.clearance_mm * .65, true) < g.clearance_mm * .65)
                    {
                        P correction = sub(q, mid);
                        for (int i : {a, b})
                            x[i] = add(x[i], correction, 2 * inv[i] / (inv[a] + inv[b]));
                    }
                }
            }
            if (options.action == Action::Sit)
                for (size_t i = 0; i < x.size(); ++i)
                    if (inv[i])
                        bench(x[i]);
            for (auto &contact : contacts)
                if (contact.project(x, inv, options.separation_mm))
                    ++m.contact_projections;
            // Reuse the local tangent plane within this substep.
            if (surface)
                for (size_t i = 0; i < x.size(); ++i)
                    if (inv[i])
                    {
                        double penetration = -gap[i] - dot(sub(x[i], prev[i]), normal[i]);
                        if (penetration <= 0)
                            continue;
                        x[i] = add(x[i], normal[i], penetration);
                        auto delta = sub(sub(x[i], prev[i]), motion[i]);
                        auto tangent = add(delta, normal[i], -dot(delta, normal[i]));
                        x[i] =
                            add(x[i], tangent, -std::min(1., f.friction * penetration / std::max(1e-9, len(tangent))));
                    }
        }
        for (size_t i = 0; i < x.size(); ++i)
            if (inv[i])
            {
                P before = x[i];
                if (surface && gap[i] < 10)
                    surface->project(x[i], g.clearance_mm, true);
                auto correction = sub(x[i], before), delta = sub(x[i], prev[i]);
                double push = len(correction);
                if (push > 1e-8)
                {
                    delta = sub(delta, motion[i]);
                    double normal = dot(delta, correction) / (push * push);
                    auto tangent = add(delta, correction, -normal);
                    delta = add(tangent, tangent, -std::min(1., f.friction * push / std::max(1e-9, len(tangent))));
                    delta = add(add(delta, correction, std::max(0., normal)), motion[i], 1);
                }
                v[i] = add({}, delta, std::exp(-f.damping * dt) / dt);
                if (!(len(v[i]) < 50000))
                    throw PatternError(0, "unstable simulation");
            }
        if (tick % substeps == 0)
        {
            m.frame = tick / substeps;
            record();
        }
    }
    return m;
}
} // namespace avatelier
