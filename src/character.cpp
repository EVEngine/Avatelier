#include "avatelier/character.hpp"
#include "axial.hpp"
#include "relief.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace avatelier
{
namespace
{
using Id = std::uint32_t;
using RingIds = std::vector<Id>;
using P = PointMm;
P plus(P a, P b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
P mul(P a, double k)
{
    return {a.x * k, a.y * k, a.z * k};
}
P sub(P a, P b)
{
    return plus(a, mul(b, -1));
}
P mix(P a, P b, double t)
{
    return plus(a, mul(sub(b, a), t));
}
double dot(P a, P b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
P unit(P a)
{
    auto l = std::sqrt(dot(a, a));
    if (!(l > 1e-9))
        throw std::runtime_error("invalid normal");
    return mul(a, 1 / l);
}
Vec3 vec(P p)
{
    return {float(p.x), float(p.y), float(p.z)};
}
constexpr double tau = 2 * std::numbers::pi;
struct Vertex
{
    P p;
    std::array<double, 25> w{};
};
struct Cage
{
    Character out;
    std::vector<Vertex> v;
    std::map<std::string, int> ids;
    explicit Cage(const Skeleton &skeleton)
    {
        out.skeleton = skeleton;
        if (skeleton.joints.size() != 25)
            throw std::logic_error("unexpected template");
        for (int i = 0; i < 25; i++)
            ids.emplace(skeleton.joints[i].name, i);
    }
    P pos(const std::string &name) const
    {
        return out.skeleton.at(name).world_mm;
    }
    Id point(P p, const std::string &name)
    {
        Vertex x{p};
        x.w.at(ids.at(name)) = 1;
        v.push_back(x);
        return Id(v.size() - 1);
    }
    void join(const RingIds &low, const RingIds &high)
    {
        for (unsigned j = 0; j < low.size(); j++)
        {
            unsigned k = (j + 1) % low.size();
            if (low[j] == skip || low[k] == skip || high[j] == skip || high[k] == skip)
                continue;
            out.triangles.push_back({low[j], high[j], low[k]});
            out.triangles.push_back({low[k], high[j], high[k]});
        }
    }
    static constexpr Id skip = ~Id(0);
    RingIds ring(P center, double rx, double rz, const std::string &bone, double angle = 0, double tilt = 0)
    {
        RingIds r;
        for (int j = 0; j < 24; j++)
        {
            double a = angle + tau * j / 24;
            r.push_back(point(plus(center, {rx * std::cos(a), tilt * std::cos(a), rz * std::sin(a)}), bone));
        }
        return r;
    }
    void close(const RingIds &r, Id id, bool top)
    {
        for (unsigned j = 0; j < r.size(); j++)
        {
            Id a = r[j], b = r[(j + 1) % r.size()];
            if (top)
                std::swap(a, b);
            out.triangles.push_back({id, a, b});
        }
    }
    void construct(const BodyRecipe &recipe)
    {
        const auto &d = recipe.dimensions;
        double s = d.height_mm / 1750., pel = d.hip_mm / 980., w = d.waist_mm / 800., c = d.chest_mm / 960.;
        double hip = pos("hip.L").y, waist = pos("lumbar").y, chest = pos("chest").y, shoulder = pos("upper_chest").y;
        double span = d.shoulder_mm / 2;
        std::vector<RingIds> trunk;
        auto row = [&](double y, double rx, double rz, double z, std::string joint, bool hole = false) {
            RingIds r;
            for (int i = 0; i < 32; i++)
            {
                int dist = std::abs(i % 16 - 8);
                if (hole && dist > 4)
                {
                    r.push_back(skip);
                    continue;
                }
                double a = i * tau / 32;
                double x = rx * std::cos(a), depth = rz * std::sin(a), py = y;
                if (joint == "pelvis" && depth < 0)
                {
                    double lobe = std::sin(2 * a);
                    depth += s * (14 * std::pow(std::sin(a), 30) - 24 * lobe * lobe);
                }
                if (joint == "head" && depth > 0 && y < .94 * d.height_mm)
                {
                    double front = std::sin(a);
                    depth += std::pow(front, 22) * (y < .90 * d.height_mm ? 11 : 7) * s;
                }
                if (joint == "upper_chest" && y > shoulder)
                    py += s * (10 - 11 * std::abs(std::cos(a)));
                r.push_back(point({x, py, z + depth}, joint));
            }
            if (!trunk.empty())
                join(trunk.back(), r);
            trunk.push_back(r);
        };
        row(hip - 23 * s, 164 * pel, 112 * pel, -5, "pelvis");
        row(pos("pelvis").y, 176 * pel, 133 * pel, -9, "pelvis");
        row((pos("pelvis").y + waist) / 2, 83 * pel + 69 * w, 62 * pel + 53 * w, -3, "lumbar");
        row(waist, 132 * w, 105 * w, 10 * s, "lumbar");
        row((waist + chest) / 2, std::min(61 * w + 84 * c, span * .78), 48 * w + 71 * c, 7 * s, "chest");
        row(chest, std::min(173 * c, span * .81), 132 * c, 7 * s, "chest");
        const int port = int(trunk.size());
        // Each shoulder socket removes eight columns over four bands.
        for (int k = 0; k <= 4; k++)
        {
            double t = k / 4.;
            row(chest + (shoulder - chest) * (.245 + .91 * t),
                span * (.72 + .21 * t + .08 * std::sin(t * std::numbers::pi)), (124 - 46 * t) * (.65 * s + .35 * c), 0,
                "upper_chest", k > 0 && k < 4);
        }
        row(.828 * d.height_mm, 84 * s, 66 * s, -3 * s, "neck");
        row(.845 * d.height_mm, 53 * s, 57 * s, -5 * s, "neck");
        row(.866 * d.height_mm, 49 * s, 51 * s, 0, "neck");
        row(.877 * d.height_mm, 52 * s, 65 * s, 26 * s, "head");
        row(.891 * d.height_mm, 66 * s, 91 * s, 18 * s, "head");
        row(.914 * d.height_mm, 77 * s, 99 * s, 12 * s, "head");
        row(.935 * d.height_mm, 83 * s, 104 * s, 7 * s, "head");
        row(.967 * d.height_mm, 76 * s, 94 * s, 0, "head");
        row(.99 * d.height_mm, 47 * s, 56 * s, 0, "head");
        row(.998 * d.height_mm, 19 * s, 24 * s, 0, "head");
        close(trunk.back(), point(pos("crown"), "head"), true);
        // A single sagittal seam separates the two leg openings.
        RingIds seam;
        for (int i = 1; i < 8; i++)
        {
            double t = i / 8.;
            seam.push_back(
                point({0, hip - s * (23 + 51 * std::sin(t * std::numbers::pi)), pel * (107 - 224 * t)}, "pelvis"));
        }
        for (int side : {1, -1})
        {
            std::string tag = side > 0 ? ".L" : ".R";
            auto at = [&](std::string name) { return pos(name + tag); };
            int center = side > 0 ? 0 : 16;
            RingIds opening;
            for (int j = -8; j <= 8; j++)
                opening.push_back(trunk.front()[(center + 32 + j) % 32]);
            if (side > 0)
                opening.insert(opening.end(), seam.begin(), seam.end());
            else
                opening.insert(opening.end(), seam.rbegin(), seam.rend());
            auto H = at("hip"), K = at("knee"), A = at("ankle");
            RingIds last = opening;
            auto leg = [&](P p, double x, double z, std::string name) {
                auto r = ring(p, std::min(x * pel, std::abs(p.x) - 4 * s), z * pel, name + tag,
                              -tau / 3 + (side < 0 ? tau / 2 : 0));
                join(r, last);
                last = r;
            };
            leg(mix(H, K, .21), 84, 98, "hip");
            leg(plus(mix(H, K, .42), {0, 0, 11 * s}), 77, 89, "hip");
            leg(mix(H, K, .72), 64, 71, "hip");
            leg(mix(H, K, .91), 53, 59, "hip");
            leg(plus(K, {0, 0, 7 * s}), 50, 58, "knee");
            leg(mix(K, A, .10), 47, 51, "knee");
            leg(plus(mix(K, A, .34), {0, 0, -10 * s}), 59, 64, "knee");
            leg(plus(mix(K, A, .55), {0, 0, -10 * s}), 52, 59, "knee");
            leg(mix(K, A, .84), 35, 42, "knee");
            leg(A, 32, 39, "ankle");
            leg({A.x, 83 * s, 15 * s}, 39, 60, "ankle");
            leg({A.x, 54 * s, 41 * s}, 45, 104, "ankle");
            leg({A.x, 36 * s, 65 * s}, 51, 124, "ankle");
            leg({A.x, 12 * s, 62 * s}, 49, 126, "ankle");
            leg({A.x, 0, 62 * s}, 43, 117, "ankle");
            close(last, point({A.x, 0, 62 * s}, "ankle" + tag), false);
            auto socket = [&](int y, int offset) { return trunk[port + y][(center + 32 + offset) % 32]; };
            last.clear();
            for (int i = 4; i > -4; --i)
                last.push_back(socket(0, i));
            for (int i = 0; i < 4; ++i)
                last.push_back(socket(i, -4));
            for (int i = -4; i < 4; ++i)
                last.push_back(socket(4, i));
            for (int i = 4; i > 0; --i)
                last.push_back(socket(i, 4));
            auto S = at("shoulder"), E = at("elbow"), W = at("wrist"), hand = at("hand");
            auto arm = [&](P p, double x, double z, std::string name, double slope = .42) {
                auto r =
                    ring(p, x * s, z * s, name + tag, -16 * tau / 24 + (side < 0 ? tau / 2 : 0), side * x * s * slope);
                join(r, last);
                last = r;
            };
            arm(plus(mix(S, E, .115), {side * 15 * s, 0, 0}), 51, 56, "shoulder", 1.07);
            arm(plus(mix(S, E, .237), {side * 16 * s, 0, 0}), 57, 62, "shoulder", .59);
            arm(plus(mix(S, E, .38), {side * 11 * s, 0, 0}), 51, 56, "shoulder");
            arm(plus(mix(S, E, .59), {side * 9 * s, 0, 0}), 48, 53, "shoulder");
            arm(mix(S, E, .82), 43, 46, "shoulder");
            arm(mix(S, E, .93), 40, 42, "shoulder");
            arm(E, 38, 40, "elbow");
            arm(mix(E, W, .12), 42, 45, "elbow");
            arm(mix(E, W, .37), 44, 46, "elbow");
            arm(mix(E, W, .74), 31, 35, "elbow");
            arm(W, 21, 28, "wrist");
            arm(mix(W, hand, .13), 23, 33, "wrist");
            arm(plus(mix(W, hand, .33), {0, 0, 4 * s}), 27, 46, "wrist", .17);
            arm(plus(mix(W, hand, .51), {side * 6 * s, 0, 3 * s}), 25, 49, "wrist", .15);
            arm(plus(mix(W, hand, .76), {side * 6 * s, 0, 0}), 18, 38, "hand", .2);
            arm(mix(W, hand, .96), 11, 28, "hand");
            close(last, point(hand, "hand" + tag), false);
        }
    }
    void refine();
    void finish(const BodyRecipe &recipe);
};

// One midpoint subdivision followed by convex smoothing of positions and bone masks.
void Cage::refine()
{
    std::map<std::pair<Id, Id>, Id> mid;
    auto edge = [&](Id a, Id b) {
        if (a > b)
            std::swap(a, b);
        auto [it, inserted] = mid.emplace(std::pair{a, b}, Id(v.size()));
        if (inserted)
        {
            Vertex m{mix(v[a].p, v[b].p, .5)};
            for (int j = 0; j < 25; j++)
                m.w[j] = (v[a].w[j] + v[b].w[j]) * .5;
            v.push_back(m);
        }
        return it->second;
    };
    auto old = std::move(out.triangles);
    out.triangles.clear();
    for (auto [a, b, c] : old)
    {
        Id ab = edge(a, b), bc = edge(b, c), ca = edge(c, a);
        for (auto t : {std::array<Id, 3>{a, ab, ca}, {ab, b, bc}, {ca, bc, c}, {ab, bc, ca}})
            out.triangles.push_back(t);
    }
    std::vector<RingIds> adjacent(v.size());
    for (auto t : out.triangles)
        for (int i = 0; i < 3; i++)
            adjacent[t[i]].push_back(t[(i + 1) % 3]);
    for (int pass = 0; pass < 6; pass++)
    {
        auto next = v;
        for (Id i = 0; i < v.size(); i++)
        {
            auto &ns = adjacent[i];
            if (ns.empty())
                throw std::logic_error("unreferenced cage vertex");
            double k = .5 / ns.size();
            for (auto n : ns)
            {
                if (pass < 4 && v[i].p.y > 0 && v[i].p.y < pos("crown").y)
                    next[i].p = plus(next[i].p, mul(sub(v[n].p, v[i].p), k));
                for (int j = 0; j < 25; j++)
                    next[i].w[j] += k * (v[n].w[j] - v[i].w[j]);
            }
        }
        v.swap(next);
    }
}
struct Kernel
{
    P center;
    double radius;
    double strength;
    int side;
};
void Cage::finish(const BodyRecipe &recipe)
{
    auto normals = [&]() {
        std::vector<P> values(v.size());
        for (auto t : out.triangles)
        {
            auto a = v[t[0]].p;
            auto n = cross(sub(v[t[1]].p, a), sub(v[t[2]].p, a));
            for (auto i : t)
                values[i] = plus(values[i], n);
        }
        for (auto &n : values)
            n = unit(n);
        return values;
    };
    auto n = normals();
    // Fit the exterior to a compact implicit field sampled from actual loft rings.
    std::vector<Kernel> kernels;
    auto fieldParts = anatomy_geometry(recipe);
    for (auto &e : detail::skin_envelopes(out.skeleton))
        fieldParts.push_back(std::move(e));
    for (const auto &part : fieldParts)
    {
        if (part.tissue == Tissue::bone && part.name != "ribcage" && part.name != "pelvis" && part.name != "skull")
            continue;
        auto vertex = [&](unsigned i) {
            return P{part.xyz[i * 3] * 1000., part.xyz[i * 3 + 1] * 1000., part.xyz[i * 3 + 2] * 1000.};
        };
        if (part.sheetColumns)
        {
            // Integrate the outer sheet directly; weight each sample by
            // represented surface area and local bundle thickness.
            unsigned w = part.sheetColumns, count = unsigned(part.xyz.size() / 6);
            for (unsigned j = 0; j + w < count; j++)
                if (j % w + 1 < w)
                {
                    auto p = vertex(j), q = vertex(j + 1), r = vertex(j + w);
                    auto area = cross(sub(q, p), sub(r, p));
                    double mm = std::abs(p.z - vertex(j + count).z);
                    double radius = 46. + mm * .65;
                    kernels.push_back({mul(plus(plus(p, q), plus(r, vertex(j + w + 1))), .25), radius,
                                       std::sqrt(dot(area, area)) * mm / (radius * radius) * .57,
                                       part.name.ends_with(".L") ? 1 : -1});
                }
            continue;
        }
        for (unsigned first = 1; first + 24 < part.xyz.size() / 3; first += 24)
        {
            P p{};
            for (unsigned j = 0; j < 24; j++)
                p = plus(p, vertex(first + j));
            p = mul(p, 1. / 24);
            double r = 0;
            for (unsigned j = 0; j < 24; j++)
            {
                P delta = sub(vertex(first + j), p);
                r += dot(delta, delta) / 24;
            }
            r = std::sqrt(r);
            // Wide, thin muscle sheets should not inflate as spheres.
            // Distribute support across the major axis of the actual ring.
            if (!part.group.empty())
            {
                auto major = sub(vertex(first), p), minor = sub(vertex(first + 6), p);
                double a = dot(major, major), b = dot(minor, minor);
                if (a < b)
                {
                    std::swap(a, b);
                    std::swap(major, minor);
                }
                if (a > 2.25 * b)
                {
                    double radius = std::sqrt(b + .12 * a);
                    for (double along : {-.62, 0., .62})
                        kernels.push_back({plus(p, mul(major, along)), radius * 1.9 + 31,
                                           radius * (along == 0 ? .19 : .14), part.name.ends_with(".L") ? 1 : -1});
                    continue;
                }
            }
            if (part.tissue == Tissue::bone)
                kernels.push_back({p, r * 1.25, 2., 0});
            else
                kernels.push_back({p, r * 1.85 + (part.tissue == Tissue::tendon ? 23 : 31), r * .36,
                                   part.name.ends_with(".L") ? 1 : -1});
        }
    }
    detail::Relief relief(out.skeleton, recipe);
    auto fat = recipe.fat;
    double scale = recipe.dimensions.height_mm / 1750.;
    auto take = [&](std::string name, double fallback = 0.) {
        auto it = fat.find(name);
        if (it == fat.end())
            return fallback;
        double value = it->second;
        if (!(value >= 0 && value <= 25))
            throw std::invalid_argument("fat outside [0,25]: " + name);
        fat.erase(it);
        return value;
    };
    // Regional gains in mm. The baseline is an artistic profile, not a body-fat percentage.
    double base = take("base", 5 * scale), abdomen = take("abdomen"), upper = take("upper_abdomen"),
           lower = take("lower_abdomen"), flanks = take("flanks"), chest = take("chest"), back = take("back"),
           hips = take("hips");
    struct LimbFat
    {
        double arm, thigh, calf, outer, inner, glute;
        int shoulder, elbow, hip, knee;
    };
    auto limb = [&](std::string tag, double extra) {
        return LimbFat{take("arm" + tag) + extra, take("thigh" + tag),       take("calf" + tag),
                       take("outer_thigh" + tag), take("inner_thigh" + tag), take("glute" + tag),
                       ids.at("shoulder" + tag),  ids.at("elbow" + tag),     ids.at("hip" + tag),
                       ids.at("knee" + tag)};
    };
    auto left = limb(".L", recipe.left.fat_mm), right = limb(".R", recipe.right.fat_mm);
    if (!fat.empty())
        throw std::invalid_argument("unknown fat region: " + fat.begin()->first);
    auto bell = [](double x, double center, double radius) {
        double t = (x - center) / radius;
        double q = std::max(0., 1 - t * t);
        return q * q;
    };
    auto y = [&](int joint) { return out.skeleton.joints.at(joint).world_mm.y; };
    double ankleY = pos("ankle.L").y;
    double waistY = pos("lumbar").y, hipY = pos("pelvis").y, chestY = pos("chest").y;
    auto layer = [&](const Vertex &vertex, P normal) {
        auto p = vertex.p;
        const auto &w = vertex.w;
        const auto &l = p.x >= 0 ? left : right;
        double front = std::max(0., normal.z), rear = std::max(0., -normal.z);
        double lateral = normal.x * (p.x >= 0 ? 1 : -1);
        double outside = std::max(0., lateral), inside = std::max(0., -lateral);
        double trunk = w[0] + w[1] + w[2] + w[3];
        // Map longitudinal profiles onto each character's own landmarks.
        double t = (p.y - waistY) / (p.y > waistY ? chestY - waistY : waistY - hipY);
        double belly = front * front *
                       ((.55 * base + .55 * abdomen + upper) * bell(t, .39, .97) +
                        (1.4 * base + abdomen + lower) * bell(t, -.49 + .19 * outside, 1.13));
        double flank = (.85 * base + .45 * abdomen + .25 * back + flanks) * bell(t, -.33, 1.15) * outside * outside *
                       (1 - .6 * front);
        double pec = (.65 * base + chest) * bell(t, 1.02, .69) * front * (.45 + .55 * outside);
        double dorsal = (.6 * base + back) * bell(t, .75, 1.42) * rear * (.42 + .58 * outside);
        double value = trunk * (belly + flank + pec + dorsal + (.32 * base + .19 * back) * rear * bell(t, -.35, 1.15));
        double x = std::abs(p.x) / scale;
        value += (trunk + w[l.hip]) * (1.5 * base + hips + l.glute) * bell(t, -1.17, 1.12) *
                 (rear * bell(x, 83, 116) + .52 * outside * bell(x, 163, 92));
        double armT = (y(l.shoulder) - p.y) / (y(l.shoulder) - y(l.elbow));
        double thighT = (y(l.hip) - p.y) / (y(l.hip) - y(l.knee));
        double calfT = (y(l.knee) - p.y) / (y(l.knee) - ankleY);
        double arm = w[l.shoulder] + w[l.elbow];
        double leg = w[l.hip] + w[l.knee];
        value += arm * (.8 * base + l.arm) * bell(armT, .54, .5) * (.23 + .68 * rear + .16 * inside);
        value += leg * ((base + l.thigh) * bell(thighT, .38, .56) * (.29 + .25 * front + .32 * rear) +
                        (.8 * base + .56 * l.thigh + l.outer) * bell(thighT, .22, .52) * outside * outside +
                        (.55 * base + .42 * l.thigh + l.inner) * bell(thighT, .34, .36) * inside * inside);
        value += leg * (.48 * base + l.calf) * bell(calfT, .4, .46) * (.12 + .65 * rear + .32 * inside);
        // Smoothly bound overlapping pads.
        return 38. * std::tanh(value / 38.);
    };
    std::vector<const Kernel *> nearby;
    for (Id i = 0; i < v.size(); i++)
    {
        auto &vertex = v[i];
        P p = vertex.p;
        nearby.clear();
        for (auto &kernel : kernels)
        {
            if (kernel.side * p.x < 0)
                continue;
            auto d = sub(p, kernel.center);
            double reach = kernel.radius + 16;
            if (dot(d, d) < reach * reach)
                nearby.push_back(&kernel);
        }
        double thickness = layer(vertex, n[i]);
        out.fat_mm.push_back(float(thickness));
        auto field = [&](double distance) {
            P sample = plus(p, mul(n[i], distance));
            double influence = 0;
            for (auto ptr : nearby)
            {
                const auto &kernel = *ptr;
                auto q = sub(sample, kernel.center);
                double k = 1 - dot(q, q) / (kernel.radius * kernel.radius);
                if (k > 0)
                    influence += k * k * kernel.strength;
            }
            return distance - 16 * std::tanh(influence / 16);
        };
        double lo = 0, hi = 16;
        if (field(0) < 0)
        {
            for (int step = 0; step < 14; step++)
            {
                double t = (lo + hi) * .5;
                if (field(t) > 0)
                    hi = t;
                else
                    lo = t;
            }
        }
        // Preserve clearance between opposing surfaces in the axilla and inner thigh.
        const double side = std::abs(p.x);
        auto ramp = [](double a) {
            a = std::clamp(a, 0., 1.);
            return a * a * (3 - 2 * a);
        };
        const double shoulder = recipe.dimensions.shoulder_mm * .5;
        double socket = ramp((side / shoulder - .42) / .24) * ramp((1.22 - side / shoulder) / .32) *
                        ramp((p.y / recipe.dimensions.height_mm - .60) / .09) *
                        ramp((.80 - p.y / recipe.dimensions.height_mm) / .055);
        double shift = (lo + thickness) * (1 - .94 * socket) * ramp((recipe.dimensions.height_mm - p.y) / 24);
        shift += recipe.definition * relief.offset(p, n[i], thickness) * (1 - .45 * socket);
        if (p.x * n[i].x < 0 && p.y < pos("pelvis").y)
            shift = std::min(shift, .7 * side / std::abs(n[i].x));
        vertex.p = plus(p, mul(n[i], shift));
        out.positions.push_back(vec(mul(vertex.p, .001)));
        // A fixed number of ring-blur passes alone overconcentrates weight at hinges.
        // Transfer between adjacent bones in a physical distance band around the pivot.
        for (const auto &tag : {".L", ".R"})
        {
            auto hinge = [&](std::string upper, std::string lower, double width) {
                upper += tag;
                lower += tag;
                double t = .5 + (pos(lower).y - vertex.p.y) / (2 * width);
                auto &a = vertex.w[ids.at(upper)];
                auto &b = vertex.w[ids.at(lower)];
                double sum = a + b;
                if (sum <= 0)
                    return;
                t = std::clamp(t, 0., 1.);
                double weight = t * t * (3 - 2 * t);
                a = sum * (1 - weight);
                b = sum * weight;
            };
            hinge("shoulder", "elbow", 114 * scale);
            hinge("hip", "knee", 148 * recipe.dimensions.hip_mm / 980.);
        }
        // Distribute ankle and upper chest anchors into the foot and collar.
        std::string suffix = p.x >= 0 ? ".L" : ".R";
        auto share = [&](std::string from, std::string to, double amount) {
            double mass = vertex.w[ids.at(from)] * amount;
            vertex.w[ids.at(from)] -= mass;
            vertex.w[ids.at(to)] += mass;
        };
        share("ankle" + suffix, "toe" + suffix, ramp((p.z / scale - 45) / 95));
        share("upper_chest", "clavicle" + suffix,
              .68 * ramp((side / shoulder - .12) / .42) * ramp((p.y / recipe.dimensions.height_mm - .73) / .06));
        SkinWeight skin;
        double total = 0;
        for (int j = 0; j < 4; j++)
        {
            auto it = std::max_element(vertex.w.begin(), vertex.w.end());
            if (*it <= 0)
                break;
            skin.joints[j] = std::uint16_t(it - vertex.w.begin());
            total += *it;
            skin.weights[j] = float(*it);
            *it = 0;
        }
        for (float &weight : skin.weights)
            weight = float(weight / total);
        out.skin.push_back(skin);
    }
    // Relax girths on the subdivided surface while protecting limb vertices.
    const auto &d = recipe.dimensions;
    double target[] = {d.chest_mm, d.waist_mm, d.hip_mm};
    double levels[] = {pos("upper_chest").y, pos("chest").y, pos("lumbar").y, pos("pelvis").y,
                       pos("hip.L").y - 24 * scale};
    for (int pass = 0; pass < 12; ++pass)
    {
        auto measured = measure_girths(out);
        double delta[5] = {}, error = 0;
        for (int j = 0; j < 3; j++)
        {
            error = std::max(error, std::abs(target[j] - measured[j]));
            delta[j + 1] = std::clamp(target[j] / measured[j] - 1., -.06, .06);
        }
        if (error < .1)
            break;
        if (pass == 11)
            throw std::invalid_argument("unable to fit trunk sections");
        for (Id i = 0; i < v.size(); i++)
        {
            auto &p = v[i].p;
            if (p.y >= levels[0] || p.y <= levels[4])
                continue;
            double mask = 0;
            for (int k = 0; k < 4; k++)
                if (out.skin[i].joints[k] < 4)
                    mask += out.skin[i].weights[k];
            int j = 0;
            while (j < 3 && p.y < levels[j + 1])
                ++j;
            double t = (levels[j] - p.y) / (levels[j] - levels[j + 1]);
            t = t * t * (3 - 2 * t);
            double change =
                mask * (1. - .28 * std::tanh(out.fat_mm[i] / 16.)) * ((1 - t) * delta[j] + t * delta[j + 1]);
            double chest = std::clamp((p.y - levels[2]) / (levels[1] - levels[2]), 0., 1.);
            p.x *= 1 + change * (1 - .65 * chest);
            p.z *= 1 + change * (1 + .65 * chest);
            out.positions[i] = vec(mul(p, .001));
        }
    }
    for (auto normal : normals())
        out.normals.push_back(vec(normal));
}
} // namespace
std::array<double, 3> measure_girths(const Character &m)
{
    std::array<double, 3> result{};
    int index = 0;
    for (auto name : {"chest", "lumbar", "pelvis"})
    {
        double h = m.skeleton.at(name).world_mm.y + .01;
        double length = 0;
        for (auto f : m.triangles)
        {
            P hit[2];
            int count = 0;
            for (int k = 0; k < 3; k++)
            {
                auto a = m.positions.at(f[k]), b = m.positions.at(f[(k + 1) % 3]);
                double y = a[1] * 1000., z = b[1] * 1000.;
                if ((y < h) == (z < h))
                    continue;
                double t = (h - y) / (z - y);
                hit[count++] = {a[0] + t * (b[0] - a[0]), 0, a[2] + t * (b[2] - a[2])};
            }
            if (count != 2)
                continue;
            double trunk = 0;
            for (auto id : f)
                for (int k = 0; k < 4; k++)
                    if (m.skin.at(id).joints[k] < 4)
                        trunk += m.skin[id].weights[k];
            if (trunk > 1.5)
                length += 1000 * std::hypot(hit[0].x - hit[1].x, hit[0].z - hit[1].z);
        }
        result[index++] = length;
    }
    return result;
}
Character build_character(const BodyRecipe &recipe)
{
    if (!(recipe.definition >= 0 && recipe.definition <= 1.5))
        throw std::invalid_argument("definition outside [0,1.5]");
    Cage cage(evaluate_body(recipe).skeleton);
    cage.construct(recipe);
    cage.refine();
    cage.finish(recipe);
    return std::move(cage.out);
}
} // namespace avatelier
