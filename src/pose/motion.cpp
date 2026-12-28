#include "avatelier/pose/motion.hpp"
#include "avatelier/body/tissue_field.hpp"
#include "foot_frame.hpp"
#include "hand_frame.hpp"
#include "knee_motion.hpp"
#include "tet_sphere.hpp"
#include "trapezius_solid.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <set>
namespace avatelier
{
namespace
{
using P = PointMm;
using M = RigidMotion;
using S = std::string;
constexpr double rad = std::numbers::pi / 180;
constexpr P X{1, 0, 0}, Y{0, 1, 0}, Z{0, 0, 1};
P operator+(P a, P b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
P operator-(P a, P b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
P operator*(P a, double b)
{
    return {a.x * b, a.y * b, a.z * b};
}
double dot(P a, P b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double norm(P a)
{
    return std::sqrt(dot(a, a));
}
P unit(P a)
{
    if (norm(a) < 1e-10)
        throw std::invalid_argument("zero motion axis");
    return a * (1 / norm(a));
}
P vectorOf(const M &m, P p)
{
    return m.x * p.x + m.y * p.y + m.z * p.z;
}
P inverse(const M &m, P p)
{
    auto v = p - m.translation;
    return {dot(m.x, v), dot(m.y, v), dot(m.z, v)};
}
M operator*(const M &a, const M &b)
{
    return {vectorOf(a, b.x), vectorOf(a, b.y), vectorOf(a, b.z), a.apply(b.translation)};
}
template <class F> M rigid(F f)
{
    P t = f(P{});
    return {f(X) - t, f(Y) - t, f(Z) - t, t};
}
M rotate(P pivot, P axis, double angle)
{
    if (!angle)
        return {};
    auto u = unit(axis);
    double c = cos(angle * rad), s = sin(angle * rad);
    return rigid([&](P p) {
        P a = p - pivot;
        return pivot + a * c + cross(u, a) * s + u * (dot(u, a) * (1 - c));
    });
}
P pos(const AnatomyPart &p, size_t i)
{
    return {1000. * p.xyz[i], 1000. * p.xyz[i + 1], 1000. * p.xyz[i + 2]};
}
S suffix(Side side)
{
    return side == Side::left ? ".L" : ".R";
}
S owner(S name)
{
    S t = name.ends_with(".L") || name.ends_with(".R") ? name.substr(name.size() - 2) : "";
    S k = name.substr(0, name.size() - t.size());
    if (k == "sacrum" || k == "coccyx" || k == "hip_bone")
        return "pelvis";
    if (k.starts_with("spinous"))
        k = k[7] == '_' ? k.substr(8) : "T" + k.substr(7);
    if ((k[0] == 'L' || k[0] == 'T' || k[0] == 'C') && k.size() > 1 && k[1] >= '0' && k[1] <= '9')
        return k;
    if (k.starts_with("rib") || k.starts_with("cartilage") || k == "sternum" || k == "manubrium" || k == "xiphoid")
        return "upper_chest";
    if (k == "clavicle" || k == "scapula" || k == "patella")
        return name;
    if (k == "scapular_spine" || k == "acromion" || k == "glenoid" || k == "coracoid")
        return "scapula" + t;
    if (k.starts_with("humer") || k == "capitulum")
        return "shoulder" + t;
    if (k == "radius" || k == "ulna")
        return k + t;
    if (k == "femur")
        return "hip" + t;
    if (k == "tibia" || k == "fibula")
        return "knee" + t;
    if (k.starts_with("toe_") || k.starts_with("finger_"))
    {
        auto id = k.substr(k.rfind('_') + 1);
        auto n = k.find("proximal") != S::npos ? "1" : (k.find("middle_") != S::npos || id == "1" ? "2" : "3");
        return (k.starts_with("toe_") ? "toe" + id + "_" : id) + n + t;
    }
    if (k == "talus" || k == "calcaneus" || k == "navicular" || k == "cuboid" || k.starts_with("cuneiform") ||
        k.starts_with("metatarsal"))
        return "ankle" + t;
    if (k.starts_with("metacarpal") || k == "scaphoid" || k == "lunate" || k == "triquetrum" || k == "pisiform" ||
        k == "trapezium" || k == "trapezoid" || k == "capitate" || k == "hamate")
        return "wrist" + t;
    return "head";
}
struct Bounds
{
    P lo{1e10, 1e10, 1e10}, hi{-1e10, -1e10, -1e10};
    void add(P p)
    {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    bool overlaps(const Bounds &b) const
    {
        return lo.x <= b.hi.x && hi.x >= b.lo.x && lo.y <= b.hi.y && hi.y >= b.lo.y && lo.z <= b.hi.z && hi.z >= b.lo.z;
    }
};
Bounds bounds(const AnatomyPart &m, const M &frame = {})
{
    Bounds box;
    for (size_t i = 0; i < m.xyz.size(); i += 3)
        box.add(frame.apply(pos(m, i)));
    return box;
}
// Joint neighbours include the coupled shoulder girdle and the axial chain.
// Keep their measured overlap separate from avoidable cross-chain contacts.
int segment(S k)
{
    if (k == "pelvis")
        return 0;
    if (k.size() < 3 || k[k.size() - 2] != '.')
        return -1;
    k.resize(k.size() - 2);
    if (k == "hip")
        return 1;
    if (k == "knee" || k == "patella")
        return 2;
    if (k == "ankle")
        return 3;
    if (k.starts_with("toe"))
        return 4;
    if (k == "scapula" || k == "clavicle")
        return 6;
    if (k == "shoulder")
        return 7;
    if (k == "radius" || k == "ulna")
        return 8;
    if (k == "wrist")
        return 9;
    return 10;
}
bool adjacent(const S &a, const S &b)
{
    int x = segment(a), y = segment(b);
    if (x > y)
        return adjacent(b, a);
    if (x <= 0)
        return y <= 0 || (x == 0 && y == 1) || (x < 0 && y == 6);
    return a.back() == b.back() && y - x <= 1;
}
} // namespace
PointMm RigidMotion::apply(P p) const
{
    return vectorOf(*this, p) + translation;
}
struct MotionRig::Data
{
    BodyRecipe recipe;
    Skeleton rig;
    std::vector<AnatomyPart> contact, display;
    std::map<S, MotionAxis> limits;
    std::map<S, size_t> index;
    std::map<S, std::pair<S, S>> anchors;
    struct Collider
    {
        size_t id;
        S frame;
        TissueField field;
        Bounds rest;
    };
    std::vector<Collider> bones;
    std::map<std::pair<size_t, size_t>, double> baseline;
    static double depth(const AnatomyPart &m, const M &from, const Collider &bone, const M &to)
    {
        double d = 0;
        for (size_t i = 0; i < m.xyz.size(); i += 3)
        {
            auto v = inverse(to, from.apply(pos(m, i)));
            auto &b = bone.rest;
            if (v.x < b.lo.x || v.x > b.hi.x || v.y < b.lo.y || v.y > b.hi.y || v.z < b.lo.z || v.z > b.hi.z)
                continue;
            d = std::max(d, -bone.field.sample(v, .001).distance_mm);
        }
        return d;
    }
    std::vector<ContactHit> check(const MotionResult *o, bool blockingOnly = false) const
    {
        std::vector<ContactHit> hits;
        std::vector<M> frames;
        std::vector<Bounds> boxes;
        for (auto &b : bones)
        {
            frames.push_back(o ? o->frames.at(b.frame) : M{});
            boxes.push_back(o ? bounds(contact[b.id], frames.back()) : b.rest);
        }
        for (size_t i = 0; i < bones.size(); ++i)
            for (size_t j = 0; j < i; ++j)
            {
                auto &a = bones[i], &b = bones[j];
                if (!boxes[i].overlaps(boxes[j]) || a.frame == b.frame)
                    continue;
                bool joint = adjacent(a.frame, b.frame);
                if (blockingOnly && joint)
                    continue;
                auto &u = contact[a.id], &v = contact[b.id];
                double d = std::max(depth(u, frames[i], b, frames[j]), depth(v, frames[j], a, frames[i]));
                if (d <= 1e-5)
                    continue;
                auto it = baseline.find({a.id, b.id});
                double rest = it == baseline.end() ? 0 : it->second;
                if (blockingOnly && d <= rest + .1)
                    continue;
                hits.push_back({u.name, v.name, d, rest, joint});
                if (blockingOnly)
                    return hits;
            }
        return hits;
    }
    // Sliding eyelet expressed in humerus bind coordinates. Its rail follows
    // the upper arm for biceps, and the terminal tendon for the cuff.
    struct Pulley
    {
        P centre;
        double station;
    };
    static bool cuff(const S &k)
    {
        return k.starts_with("supraspinatus.") || k.starts_with("infraspinatus.") || k.starts_with("teres_minor.") ||
               k.starts_with("subscapularis.");
    }
    static bool biceps(const S &k)
    {
        return k.starts_with("biceps_long.") || k.starts_with("biceps_short.");
    }
    Pulley guide(const AnatomyPart &rest, const MotionResult &o, P a, P b) const
    {
        S t = rest.name.substr(rest.name.size() - 2);
        bool arm = biceps(rest.name);
        auto &frame = o.frames.at("shoulder" + t);
        auto head = rig.at("shoulder" + t).world_mm;
        auto shaft = unit(rig.at("elbow" + t).world_mm - head);
        auto origin = pos(rest, 0), end = pos(rest, rest.xyz.size() - 3);
        double station = arm ? .18 : .82;
        auto rail = arm ? shaft : unit(end - origin);
        P centre;
        if (arm)
        {
            auto lateral = unit(cross(Z, shaft)) * (t == ".L" ? 1. : -1.);
            centre = head + shaft * (42 * scale) + Z * (26 * scale) +
                     lateral * ((rest.name.starts_with("biceps_long.") ? 7 : -9) * scale);
        }
        else
        {
            auto radial = unit(end - head);
            centre = end - rail * (15 * scale) + radial * (9 * scale);
        }
        // Minimize the sum of the two tendon spans within the rail limits.
        auto x = inverse(frame, a), y = inverse(frame, b);
        double travel = (arm ? 10 : 6) * scale, lo = -travel, hi = travel;
        for (int i = 0; i < 15; ++i)
        {
            double mid = (lo + hi) * .5;
            auto v = centre + rail * mid;
            auto derivative = [&](P p) { return dot(v - p, rail) / std::max(1e-8, norm(v - p)); };
            if (derivative(x) + derivative(y) > 0)
                hi = mid;
            else
                lo = mid;
        }
        return {frame.apply(centre + rail * ((lo + hi) * .5)), station};
    }
    // Each sheet point controls both faces and both copies of a band seam.
    // Each tendon coordinate controls a full section, never the two poles.
    void shoulderPass(std::vector<AnatomyPart *> parts, const MotionResult &o, const std::vector<Bounds> &boxes) const
    {
        auto &first = *parts.front();
        bool sheet = first.sheetColumns != 0;
        S tag = first.name.substr(first.name.size() - 2);
        auto &chest = o.frames.at("upper_chest"), &blade = o.frames.at("scapula" + tag);
        auto &arm = o.frames.at("shoulder" + tag);
        auto p = rig.at("shoulder" + tag).world_mm;
        double activity = norm(arm.apply(p + X * 60) - chest.apply(p + X * 60)) +
                          norm(arm.apply(p + Z * 60) - chest.apply(p + Z * 60));
        if (sheet)
            activity += norm(o.frames.at("head").apply(p) - chest.apply(p)) +
                        norm(chest.apply(p) - o.frames.at("lumbar").apply(p));
        if (activity < .001)
            return;
        auto axis = unit(pos(first, first.xyz.size() - 3) - pos(first, 0));
        // Roof and floor move independently. Slide within the plane of
        // the tendon sections, normal to the supraspinatus fibre axis.
        auto project = [&](P v) { return sheet ? v : v - axis * dot(v, axis); };
        P up = project(blade.y + arm.y * .25);
        if (norm(up) < .001)
            up = project(blade.z);
        up = unit(up);
        auto back = sheet ? chest.z * (-1) : unit(cross(axis, up));
        if (dot(back, blade.z) > 0)
            back = back * (-1);
        double limit = 26 * scale * std::min(1., activity / 20);
        struct Vertex
        {
            P start, rest;
            size_t group;
            float *dest;
        };
        struct Face
        {
            std::array<size_t, 3> v;
            std::vector<size_t> obstacles;
        };
        struct SheetCell
        {
            std::array<size_t, 4> ids;
            field::TetSphere sphere;
            std::vector<size_t> obstacles;
        };
        std::vector<SheetCell> sheetCells;
        std::vector<Vertex> verts;
        std::vector<Face> faces;
        size_t columns = first.sheetColumns;
        size_t stride = sheet ? (columns - 1) * parts.size() + 1 : 0;
        size_t num = sheet ? stride * first.xyz.size() / 6 / columns : (first.xyz.size() / 3 - 2) / 24;
        std::vector<P> shifts(num + 1);
        std::vector<bool> pinned(num + 1);
        pinned[num] = true;
        for (size_t band = 0; band < parts.size(); band++)
        {
            auto &m = *parts[band];
            auto &base = contact.at(index.at(m.name));
            size_t offset = verts.size(), n = m.xyz.size() / 3;
            for (size_t j = 0; j < n; j++)
            {
                size_t g = num;
                if (sheet)
                {
                    size_t id = j % (n / 2);
                    g = id / columns * stride + band * (columns - 1) + id % columns;
                    if (j == 0 || j == n - 1)
                        pinned[g] = true;
                }
                else if (j && j != n - 1)
                    g = (j - 1) / 24;
                verts.push_back({pos(m, j * 3), pos(base, j * 3), g, m.xyz.data() + 3 * j});
            }
            for (auto f : m.triangles)
            {
                if (sheet && f[0] < n / 2 && f[1] < n / 2 && f[2] < n / 2)
                {
                    // Split both triangles of each sheet quad consistently.
                    // Sorted vertex IDs select the same diagonal on shared sides.
                    std::sort(f.begin(), f.end());
                    size_t a = offset + f[0], b = offset + f[1], c = offset + f[2], h = n / 2;
                    auto addCell = [&](size_t i, size_t j, size_t k, size_t l) {
                        field::TetSphere sphere(verts[i].rest, verts[j].rest, verts[k].rest, verts[l].rest);
                        if (sphere.radius < 1e-6)
                            return;
                        SheetCell cell{{i, j, k, l}, sphere, {}};
                        auto q = sphere.center(verts[i].start, verts[j].start, verts[k].start, verts[l].start);
                        double reach = limit + sphere.radius;
                        Bounds bounds;
                        bounds.add(q - P{reach, reach, reach});
                        bounds.add(q + P{reach, reach, reach});
                        for (size_t id = 0; id < bones.size(); ++id)
                            if (bounds.overlaps(boxes[id]))
                                cell.obstacles.push_back(id);
                        sheetCells.push_back(std::move(cell));
                    };
                    addCell(a, b, c, c + h);
                    addCell(a, b, b + h, c + h);
                    addCell(a, a + h, b + h, c + h);
                }
                Face face{{offset + f[0], offset + f[1], offset + f[2]}, {}};
                Bounds box;
                for (auto j : face.v)
                    box.add(verts[j].start);
                P margin{limit, limit, limit};
                box.lo = box.lo - margin;
                box.hi = box.hi + margin;
                for (size_t b = 0; b < bones.size(); b++)
                    if (box.overlaps(boxes[b]))
                        face.obstacles.push_back(b);
                if (sheet || !face.obstacles.empty())
                    faces.push_back(std::move(face));
            }
        }
        std::vector<const M *> frames;
        for (auto &b : bones)
            frames.push_back(&o.frames.at(b.frame));
        auto point = [&](size_t j) { return verts[j].start + shifts[verts[j].group]; };
        auto triangle = [&](const Face &f, size_t b) {
            auto &frame = *frames[b];
            return std::array<P, 3>{inverse(frame, point(f.v[0])), inverse(frame, point(f.v[1])),
                                    inverse(frame, point(f.v[2]))};
        };
        auto inside = [](P p, const Bounds &box) {
            return p.x >= box.lo.x && p.y >= box.lo.y && p.z >= box.lo.z && p.x <= box.hi.x && p.y <= box.hi.y &&
                   p.z <= box.hi.z;
        };
        auto depthAt = [&](P p, size_t b) {
            auto &bone = bones[b];
            return inside(p, bone.rest) ? std::max(0., -bone.field.sample(p, .001).distance_mm) : 0.;
        };
        auto collider = [&](S name) {
            auto it =
                std::find_if(bones.begin(), bones.end(), [&](auto &b) { return contact[b.id].name == name + tag; });
            return size_t(it - bones.begin());
        };
        size_t roofId = collider("acromion"), floorId = collider("humeral_head");
        std::vector<P> centres(num), restCentres(num);
        if (sheet)
        {
            std::vector<int> count(num);
            for (auto &v : verts)
            {
                auto g = v.group;
                centres[g] = centres[g] + v.start;
                restCentres[g] = restCentres[g] + v.rest;
                ++count[g];
            }
            for (size_t g = 0; g < num; ++g)
            {
                centres[g] = centres[g] * (1. / count[g]);
                restCentres[g] = restCentres[g] * (1. / count[g]);
            }
        }
        // Virtual surface spheres. Subdivide the long edges in mm, using
        // barycentric weights to return the normal impulse to the sheet or
        // ring. No independent dynamics, no tangential friction.
        auto spherePush = [&] {
            std::vector<P> push(num + 1);
            std::vector<double> weights(num + 1);
            // Pressure from within the sheet shares the existing pinned
            // seam DOFs. Surface samples still cover narrow edges.
            for (const auto &cell : sheetCells)
            {
                auto [a, b, c, d] = cell.ids;
                auto q = cell.sphere.center(point(a), point(b), point(c), point(d));
                for (auto id : cell.obstacles)
                {
                    auto hit = bones[id].field.sample(inverse(*frames[id], q), cell.sphere.radius);
                    if (hit.component < 0)
                        continue;
                    auto force = vectorOf(*frames[id], hit.normal) * (cell.sphere.radius - hit.distance_mm);
                    for (int k = 0; k < 4; ++k)
                    {
                        auto g = verts[cell.ids[k]].group;
                        if (pinned[g])
                            continue;
                        double w = cell.sphere.weight[k];
                        push[g] = push[g] + force * w;
                        weights[g] += w;
                    }
                }
            }
            double radius = 2.5 * scale;
            P margin{radius, radius, radius};
            for (auto &face : faces)
            {
                Bounds near;
                for (auto j : face.v)
                    near.add(point(j));
                near.lo = near.lo - margin;
                near.hi = near.hi + margin;
                for (auto b : face.obstacles)
                {
                    if (!near.overlaps(boxes[b]))
                        continue;
                    auto [a, c, d] = triangle(face, b);
                    bool refine = bones[b].field.crosses(a, c, d);
                    int n = std::clamp(int(std::ceil(std::max({norm(a - c), norm(c - d), norm(d - a)}) /
                                                     ((refine ? .65 : 1.6) * radius))),
                                       1, refine ? 48 : 24);
                    for (int i = 0; i <= n; ++i)
                        for (int j = 0; j <= n - i; ++j)
                        {
                            double w[] = {double(n - i - j) / n, double(i) / n, double(j) / n};
                            auto hit = bones[b].field.sample(a * w[0] + c * w[1] + d * w[2], radius);
                            if (hit.component < 0)
                                continue;
                            // Compress the outer shell softly, resolve penetration fully.
                            double amount =
                                .35 * (radius - std::max(0., hit.distance_mm)) + std::max(0., -hit.distance_mm);
                            auto impulse = project(vectorOf(*frames[b], hit.normal)) * amount;
                            for (int k = 0; k < 3; ++k)
                            {
                                auto g = verts[face.v[k]].group;
                                if (pinned[g])
                                    continue;
                                push[g] = push[g] + impulse * w[k];
                                weights[g] += w[k];
                            }
                        }
                }
            }
            for (size_t g = 0; g < num; ++g)
                if (weights[g] > 0)
                    push[g] = push[g] * (1. / weights[g]);
            return push;
        };
        std::vector<P> elastic;
        // Rebuild the active patches after every pass. Group by obstacle so
        // long triangles spanning a rib move together instead of folding.
        for (int sweep = 0; sweep < (sheet ? 8 : 3); sweep++)
        {
            std::map<size_t, std::vector<size_t>> patches;
            for (size_t i = 0; i < faces.size(); i++)
            {
                auto &f = faces[i];
                for (auto b : f.obstacles)
                {
                    auto [a, c, d] = triangle(f, b);
                    if (!bones[b].field.crosses(a, c, d))
                        continue;
                    auto &name = contact[bones[b].id].name;
                    if (sheet && name != "skull" && !name.starts_with("rib") && !name.starts_with("scapul") &&
                        !name.starts_with("spinous") && !name.starts_with("acromion") && !name.starts_with("clavicle"))
                        continue;
                    patches[b].push_back(i);
                }
            }
            // Alternate contact projection with curvature relaxation on the
            // joined grid. Both layers use the same displacement.
            if (sheet && sweep >= 2 && sweep < 7)
                patches[bones.size()] = {};
            if (sweep == 0 || (sheet && sweep == 4))
            {
                elastic = spherePush();
                patches[bones.size() + 1] = {};
            }
            bool changed = false;
            for (auto &[b, patch] : patches)
            {
                // First clear a shared patch. Then solve smaller incident
                // patches so adjacent stations can follow different tangents.
                std::vector<std::vector<size_t>> subsets(1);
                bool smooth = b == bones.size();
                bool soft = b == bones.size() + 1;
                if (soft)
                {
                    subsets.clear();
                    for (size_t g = 0; g < num; ++g)
                        if (norm(elastic[g]) > .01)
                            subsets.push_back({g});
                }
                else if (smooth)
                {
                    subsets.clear();
                    for (size_t g = 0; g < num; ++g)
                        if (!pinned[g] && g >= stride && g + stride < num)
                            subsets.push_back({g});
                }
                else if (sweep > 0)
                {
                    std::set<size_t> ids;
                    for (auto i : patch)
                        for (auto j : faces[i].v)
                            if (!pinned[verts[j].group])
                                ids.insert(verts[j].group);
                    for (auto g : ids)
                        subsets.push_back({g});
                }
                for (auto &subset : subsets)
                {
                    std::vector<bool> active(num + 1);
                    for (auto i : patch)
                        for (auto j : faces[i].v)
                        {
                            auto g = verts[j].group;
                            if (!pinned[g])
                                active[g] = true;
                        }
                    if (!subset.empty())
                    {
                        std::fill(active.begin(), active.end(), false);
                        active[subset.front()] = true;
                    }
                    std::vector<size_t> affected, groups;
                    for (size_t g = 0; g < num; g++)
                        if (active[g])
                            groups.push_back(g);
                    if (groups.empty())
                        continue;
                    for (size_t i = 0; i < faces.size(); i++)
                    {
                        auto &v = faces[i].v;
                        if (active[verts[v[0]].group] || active[verts[v[1]].group] || active[verts[v[2]].group])
                            affected.push_back(i);
                    }
                    auto cost = [&](double cutoff) {
                        double score = 0;
                        for (auto &v : verts)
                            if (active[v.group])
                            {
                                P q = v.start + shifts[v.group];
                                for (size_t k = 0; k < bones.size(); k++)
                                    if (inside(q, boxes[k]))
                                    {
                                        double d = depthAt(inverse(*frames[k], q), k);
                                        if (d > .095 && d > depthAt(v.rest, k) + .095 &&
                                            d > depthAt(inverse(*frames[k], v.start), k) + .0001)
                                            return 1e20;
                                    }
                            }
                        for (auto i : affected)
                        {
                            auto &f = faces[i];
                            if (sheet)
                            {
                                auto [i, j, k] = f.v;
                                auto ref = cross(verts[j].start - verts[i].start, verts[k].start - verts[i].start);
                                auto now = cross(point(j) - point(i), point(k) - point(i));
                                if (dot(ref, now) < .02 * dot(ref, ref))
                                    return 1e20;
                            }
                            Bounds box;
                            for (auto j : f.v)
                                box.add(point(j));
                            for (auto k : f.obstacles)
                                if (box.overlaps(boxes[k]))
                                {
                                    auto [a, c, d] = triangle(f, k);
                                    auto &bone = bones[k];
                                    bool hit = bone.field.crosses(a, c, d);
                                    if (hit)
                                        score += sheet && contact[bone.id].name.starts_with("rib") ? 1.6 : .4;
                                    double worst = 0;
                                    P r = verts[f.v[0]].rest, s = verts[f.v[1]].rest, t = verts[f.v[2]].rest;
                                    auto check = [&](P p, P rest) {
                                        double h = depthAt(p, k);
                                        if (h > worst)
                                            worst = std::max(worst, h - depthAt(rest, k));
                                    };
                                    check((a + c + d) * (1. / 3), (r + s + t) * (1. / 3));
                                    check((a + c) * .5, (r + s) * .5);
                                    check((a + d) * .5, (r + t) * .5);
                                    check((c + d) * .5, (s + t) * .5);
                                    score += worst * worst * (sheet ? 240. : 40.);
                                    if (score >= cutoff)
                                        return 1e20;
                                }
                        }
                        return score;
                    };
                    auto initial = shifts;
                    double best = cost(1e20);
                    if (soft)
                    {
                        size_t g = subset.front();
                        shifts[g] = initial[g] + elastic[g];
                        if (norm(shifts[g]) > limit || cost(best + 1e-8) > best + 1e-9)
                            shifts[g] = initial[g];
                        else
                            changed = true;
                        continue;
                    }
                    if (smooth)
                    {
                        size_t g = subset.front();
                        // Non-uniform spacing along the fibres would otherwise
                        // pull the short medial segments toward the shoulder.
                        auto mid = [&](size_t h) { return centres[h] + shifts[h]; };
                        auto bend = [&](size_t step) {
                            double l = norm(restCentres[g] - restCentres[g - step]);
                            double r = norm(restCentres[g] - restCentres[g + step]);
                            return (mid(g - step) * r + mid(g + step) * l) * (1. / std::max(l + r, 1e-8)) - mid(g);
                        };
                        P delta = bend(stride) * .35;
                        if (g % stride && g % stride + 1 < stride)
                            delta = delta + bend(1) * .32;
                        double length = norm(delta);
                        if (length < .05)
                            continue;
                        delta = delta * std::min(1., 4. * scale / length);
                        for (double w : {1., .5, .2})
                        {
                            shifts[g] = initial[g] + delta * w;
                            if (norm(shifts[g]) <= limit && cost(best + 1e-8) <= best + 1e-9)
                            {
                                changed = true;
                                break;
                            }
                            shifts[g] = initial[g];
                        }
                        continue;
                    }
                    if (best <= 0 || (!subset.empty() && best < .41))
                        continue;
                    P choice{};
                    auto tryMove = [&](P delta) {
                        for (auto g : groups)
                            if (norm(initial[g] + delta) > limit + .0001)
                                return;
                        for (auto g : groups)
                            shifts[g] = initial[g] + delta;
                        double penalty = .004 * dot(delta, delta);
                        double value = cost(best - penalty) + penalty;
                        if (value < best)
                        {
                            best = value;
                            choice = delta;
                        }
                        for (auto g : groups)
                            shifts[g] = initial[g];
                    };
                    // Sweep each intersecting facet to the far side of this
                    // obstacle along the trial direction, then recheck neighbours.
                    auto testDirection = [&](P ray) {
                        auto &f = *frames[b];
                        P travel{dot(f.x, ray) * limit, dot(f.y, ray) * limit, dot(f.z, ray) * limit};
                        double exit = 0;
                        for (auto i : patch)
                        {
                            if (!subset.empty() && std::find(affected.begin(), affected.end(), i) == affected.end())
                                continue;
                            auto [a, c, d] = triangle(faces[i], b);
                            exit = std::max(exit, bones[b].field.sweep(a, c, d, travel));
                        }
                        if (exit > 0)
                            tryMove(ray * std::min(limit, exit * limit + .15 * scale));
                        for (double distance : {.4, 1., 3., 6., 10., 15., 21., 26.})
                            tryMove(ray * (distance * scale));
                    };
                    if (sheet)
                    {
                        testDirection(back);
                        testDirection(unit(blade.z * (-1)));
                        testDirection(unit(back + up * .7));
                        if (!subset.empty())
                        {
                            testDirection(unit(back - up * .7));
                            testDirection(unit(back + chest.x));
                            testDirection(unit(back - chest.x));
                            testDirection(back * (-1));
                            testDirection(up);
                            testDirection(up * (-1));
                            testDirection(chest.x);
                            testDirection(chest.x * (-1));
                        }
                    }
                    else
                    {
                        // Prefer the channel between the roof and the head.
                        // The under-surface of the acromion sets an upper bound.
                        auto &roof = bones.at(roofId);
                        auto &floor = bones.at(floorId);
                        if (!subset.empty() && subset.front() >= 2)
                        {
                            P centre{};
                            for (auto &v : verts)
                                if (active[v.group])
                                    centre = centre + v.start * (1. / 24);
                            auto h = roof.field.sample(inverse(blade, centre));
                            auto l = floor.field.sample(inverse(arm, centre));
                            auto channel = project(vectorOf(blade, h.normal) - vectorOf(arm, l.normal));
                            if (norm(channel) > .01)
                            {
                                auto correction =
                                    unit(channel) * std::clamp((l.distance_mm - h.distance_mm) * .5, -limit, limit);
                                tryMove(correction);
                                auto tangent = unit(cross(axis, channel));
                                for (double dt : {-12., -6., -3., 3., 6., 12.})
                                    tryMove(correction + tangent * (scale * dt));
                            }
                        }
                        for (int k = 0; k < 12; ++k)
                            testDirection(back * cos(k * 30 * rad) + up * sin(k * 30 * rad));
                    }
                    if (norm(choice) > 0 && sheet)
                    {
                        auto centre = choice;
                        for (auto axis : {up, chest.x, back})
                            for (double step : {-.5, .5, -2., 2.})
                                tryMove(centre + axis * (step * scale));
                    }
                    if (norm(choice) > 0)
                    {
                        for (auto g : groups)
                            shifts[g] = initial[g] + choice;
                        changed = true;
                    }
                }
            }
            if (!changed && sweep > (sheet ? 2 : 0))
                break;
        }
        // The attachment and its bone vertex coincide in double precision.
        // Nearest float rounding can put the stored point just inside the
        // rigid mesh. Choose the nearest exterior representation within
        // one float step per coordinate, only for exact bind coincidences.
        auto storePoint = [&](const Vertex &v, P q) {
            auto dest = v.dest;
            dest[0] = float(.001 * q.x);
            dest[1] = float(.001 * q.y);
            dest[2] = float(.001 * q.z);
            if (!pinned[v.group])
                return;
            auto pointMm = [](const float *a) { return P{1000. * a[0], 1000. * a[1], 1000. * a[2]}; };
            for (size_t b = 0; b < bones.size(); ++b)
            {
                auto &bone = bones[b];
                auto &f = *frames[b];
                if (!inside(v.rest, bone.rest) || norm(f.apply(v.rest) - q) > .0003)
                    continue;
                if (std::abs(bone.field.sample(v.rest, .001).distance_mm) > 1e-8)
                    continue;
                if (bone.field.sample(inverse(f, pointMm(dest)), .001).distance_mm >= 0)
                    continue;
                auto target = f.apply(v.rest);
                std::array<float, 3> centre{float(target.x * .001), float(target.y * .001), float(target.z * .001)};
                double best = 1e9;
                for (int option = 0; option < 27; ++option)
                {
                    auto test = centre;
                    int digits = option;
                    for (auto &t : test)
                    {
                        int direction = digits % 3 - 1;
                        digits /= 3;
                        if (direction)
                            t = std::nextafter(t, t + float(direction));
                    }
                    auto candidate = pointMm(test.data());
                    double error = norm(candidate - target);
                    if (error < best && bone.field.sample(inverse(f, candidate), .001).distance_mm >= 0)
                    {
                        best = error;
                        std::copy(test.begin(), test.end(), dest);
                    }
                }
            }
        };
        if (sheet)
        {
            field::TrapeziusSolid solid(stride, num);
            const auto layer = first.xyz.size() / 6;
            auto node = [&](size_t j) { return verts[j].group + ((j / layer) % 2) * num; };
            for (size_t j = 0; j < verts.size(); ++j)
            {
                size_t i = node(j);
                solid.x[i] = point(j);
                solid.bind[i] = verts[j].rest;
                solid.pinned[i] = pinned[verts[j].group];
            }
            solid.goal = solid.x;
            for (auto &cell : sheetCells)
            {
                auto [a, b, c, d] = cell.ids;
                solid.cell({node(a), node(b), node(c), node(d)});
            }
            // A thin rib can give an inward closest normal after crossing.
            // Keep the posterior sheet on the thoracic side of the tangent
            // envelope, using the posed rib vertices, not world-space Z.
            std::vector<P> ribs;
            for (size_t b = 0; b < bones.size(); ++b)
            {
                auto &m = contact[bones[b].id];
                if (!m.name.ends_with(tag) ||
                    !(m.name.starts_with("rib1.") || m.name.starts_with("rib2.") || m.name.starts_with("rib3.")))
                    continue;
                for (size_t j = 0; j < m.xyz.size(); j += 3)
                {
                    auto q = frames[b]->apply(pos(m, j));
                    if (dot(back, q - chest.translation) > 0)
                        ribs.push_back(q);
                }
            }
            for (size_t i = 0; i < solid.x.size(); ++i)
            {
                if (solid.pinned[i])
                    continue;
                auto q = solid.x[i];
                double distance = -10 * scale;
                for (auto r : ribs)
                {
                    auto d = r - q;
                    double depth = dot(d, back);
                    double lateral = dot(d, d) - depth * depth;
                    distance = std::max(distance, depth + 5 * scale - lateral / (50 * scale));
                }
                if (distance > -8 * scale)
                {
                    double step = std::min(distance, limit);
                    solid.x[i] = q + back * std::max(0., step);
                    solid.planes.push_back({{i, i, i}, {1., 0., 0.}, back, dot(q, back) + step});
                }
            }
            for (int pass = 0; pass < 9; ++pass)
            {
                bool ribCrossing = false;
                // Retain supporting planes: dropping contacts as soon as
                // they clear lets volume relaxation re-enter the same bone.
                for (const auto &face : faces)
                {
                    auto [i, j, k] = face.v;
                    std::array<size_t, 3> ids{node(i), node(j), node(k)};
                    Bounds near;
                    for (auto id : ids)
                        near.add(solid.x[id]);
                    P pad{scale, scale, scale};
                    near.lo = near.lo - pad;
                    near.hi = near.hi + pad;
                    for (auto b : face.obstacles)
                    {
                        if (!near.overlaps(boxes[b]))
                            continue;
                        bool rib = contact[bones[b].id].name.starts_with("rib");
                        if (pass >= 6 && !rib)
                            continue;
                        auto &bone = bones[b].field;
                        auto &frame = *frames[b];
                        auto a = inverse(frame, solid.x[ids[0]]), c = inverse(frame, solid.x[ids[1]]),
                             d = inverse(frame, solid.x[ids[2]]);
                        // Subdivide only the facets whose swept pose is near
                        // a bone. Transverse cuts get finer interior samples.
                        bool cut = bone.crosses(a, c, d);
                        if (pass >= 6)
                        {
                            if (!cut)
                                continue;
                            ribCrossing = true;
                            // A long edge can span a rib even when all three
                            // nodes clear it. Sweep the entire facet out on
                            // the posterior side and share travel at seams.
                            P travel{dot(frame.x, back), dot(frame.y, back), dot(frame.z, back)};
                            double span = 12 * scale;
                            double step = std::min(3. * scale, span * bone.sweep(a, c, d, travel * span) + .2 * scale);
                            for (auto id : ids)
                                if (!solid.pinned[id])
                                    solid.planes.push_back(
                                        {{id, id, id}, {1., 0., 0.}, back, dot(solid.x[id], back) + step});
                        }
                        int n = std::clamp(int(std::ceil(std::max({norm(a - c), norm(c - d), norm(d - a)}) /
                                                         ((cut ? 1.25 : 5.) * scale))),
                                           2, cut ? 48 : 16);
                        // Include the edge and centre quadrature explicitly, independent of the adaptive grid.
                        auto support = [&](std::array<double, 3> w) {
                            auto h = bone.sample(a * w[0] + c * w[1] + d * w[2], (pass == 0 ? 1. : .15) * scale);
                            if (h.component < 0)
                                return;
                            auto normal = vectorOf(frame, h.normal);
                            P q{};
                            for (int t = 0; t < 3; ++t)
                                q = q + solid.x[ids[t]] * w[t];
                            solid.planes.push_back({ids, w, normal, dot(q, normal) + .25 * scale - h.distance_mm});
                        };
                        for (int t = 0; t < 3; t++)
                        {
                            std::array<double, 3> w{};
                            w[t] = 1;
                            support(w);
                            w[t] = w[(t + 1) % 3] = .5;
                            support(w);
                        }
                        support({1. / 3, 1. / 3, 1. / 3});
                        if (!cut && pass > 0)
                            continue;
                        double deepest = .75 * scale;
                        auto startPlane = solid.planes.size();
                        for (int u = 0; u <= n; ++u)
                            for (int v = 0; v <= n - u; ++v)
                            {
                                std::array<double, 3> w{double(n - u - v) / n, double(u) / n, double(v) / n};
                                auto h = bone.sample(a * w[0] + c * w[1] + d * w[2], .75 * scale);
                                if (h.component < 0 || h.distance_mm >= deepest)
                                    continue;
                                deepest = h.distance_mm;
                                solid.planes.resize(startPlane);
                                auto normal = vectorOf(frame, h.normal);
                                P q{};
                                for (int t = 0; t < 3; t++)
                                    q = q + solid.x[ids[t]] * w[t];
                                solid.planes.push_back({ids, w, normal, dot(q, normal) + .22 * scale - h.distance_mm});
                            }
                    }
                }
                if (pass >= 6 && !ribCrossing)
                    break;
                solid.relax(scale, std::min(1., activity / 20));
            }
            for (size_t j = 0; j < verts.size(); ++j)
            {
                auto q = solid.x[node(j)];
                storePoint(verts[j], q);
            }
            return;
        }
        for (auto &v : verts)
            storePoint(v, v.start + shifts[v.group]);
    }
    void surfaceSlide(AnatomyPart &m, const MotionResult &o, const std::vector<Bounds> &boxes) const
    {
        bool sheet = m.sheetColumns != 0;
        if (!m.name.starts_with("trapezius_") && !biceps(m.name) && !cuff(m.name) &&
            !m.name.starts_with("elbow_tendon."))
            return;
        const auto &base = contact.at(index.at(m.name));
        size_t n = m.xyz.size() / 3;
        if (m.xyz == base.xyz)
            return;
        auto axis = unit(pos(m, m.xyz.size() - 3) - pos(m, 0));
        size_t count = sheet ? n / 2 : (n - 2) / 24;
        std::vector<P> move(count + 1), dir(count + 1);
        auto group = [&](size_t k) {
            if (!sheet)
                return k == 0 || k == n - 1 ? count : (k - 1) / 24;
            auto j = k % count;
            return j % m.sheetColumns == 0 || j % m.sheetColumns == m.sheetColumns - 1 ? count : j;
        };
        if (sheet)
            for (size_t i = 0; i < count; i++)
            {
                auto v = pos(m, 3 * i) - pos(m, 3 * (i + count));
                if (norm(v) > 1e-6)
                    dir[i] = unit(v);
            }
        auto project = [&](size_t i, P d) {
            if (i == count)
                return P{};
            return sheet ? dir[i] * dot(d, dir[i]) : d - axis * dot(d, axis);
        };
        struct Sample
        {
            P point, rest;
            std::array<size_t, 3> id;
            int arity;
        };
        std::vector<Sample> samples;
        auto add = [&](unsigned a, unsigned b, unsigned c, int arity) {
            auto average = [&](const AnatomyPart &part) {
                auto p = pos(part, 3 * a);
                if (arity > 1)
                    p = p + pos(part, 3 * b);
                if (arity > 2)
                    p = p + pos(part, 3 * c);
                return p * (1. / arity);
            };
            samples.push_back({average(m), average(base), {group(a), group(b), group(c)}, arity});
        };
        for (unsigned j = 0; j < n; j++)
            add(j, 0, 0, 1);
        for (auto f : m.triangles)
        {
            add(f[0], f[1], f[2], 3);
            for (int i = 0; i < 3; i++)
                if (f[i] < f[(i + 1) % 3])
                    add(f[i], f[(i + 1) % 3], 0, 2);
        }
        struct Constraint
        {
            size_t sample, bone;
            double allowance;
        };
        std::vector<Constraint> constraints;
        double cap = (sheet ? 10 : 15) * scale;
        auto muscleBox = bounds(m);
        for (size_t i = 0; i < bones.size(); i++)
        {
            auto &b = bones[i];
            auto box = boxes[i];
            P margin{cap, cap, cap};
            box.lo = box.lo - margin;
            box.hi = box.hi + margin;
            if (!box.overlaps(muscleBox))
                continue;
            for (size_t j = 0; j < samples.size(); j++)
            {
                auto &p = samples[j];
                auto v = p.point;
                if (v.x < box.lo.x || v.y < box.lo.y || v.z < box.lo.z || v.x > box.hi.x || v.y > box.hi.y ||
                    v.z > box.hi.z)
                    continue;
                double rest = std::max(0., -b.field.sample(p.rest, .001).distance_mm);
                if (p.arity == 1)
                {
                    auto q = inverse(o.frames.at(b.frame), v);
                    rest = std::max(rest, -b.field.sample(q, .001).distance_mm);
                }
                constraints.push_back({j, i, rest});
            }
        }
        auto sample = [&](const Constraint &c) {
            auto &p = samples[c.sample];
            auto &b = bones[c.bone];
            auto &f = o.frames.at(b.frame);
            auto v = p.point;
            for (int i = 0; i < p.arity; ++i)
                v = v + move[p.id[i]] * (1. / p.arity);
            auto q = inverse(f, v);
            auto &box = b.rest;
            if (q.x < box.lo.x || q.x > box.hi.x || q.y < box.lo.y || q.y > box.hi.y || q.z < box.lo.z ||
                q.z > box.hi.z)
                return std::pair{0., P{}};
            auto h = b.field.sample(q, .001);
            return std::pair{-h.distance_mm - c.allowance, vectorOf(f, h.normal)};
        };
        auto best = move;
        double score = 1e30;
        for (int iter = 0; iter <= 8; iter++)
        {
            double cost = 0;
            bool clear = true;
            for (auto &c : constraints)
            {
                double d = sample(c).first;
                if (d <= .001)
                    continue;
                if (c.sample < n && d > .003)
                    clear = false;
                cost += d * d;
            }
            if (clear && cost < score)
            {
                score = cost;
                best = move;
            }
            if (cost < .0025 || iter == 8)
                break;
            // Resolve interior samples first, then enforce existing vertex clearance.
            for (auto it = constraints.rbegin(); it != constraints.rend(); ++it)
            {
                auto [d, normal] = sample(*it);
                if (d < .001)
                    continue;
                auto &p = samples[it->sample];
                for (int i = 0; i < p.arity; i++)
                {
                    auto id = p.id[i];
                    if (id == count)
                        continue;
                    auto g = project(id, normal);
                    auto next = move[id] + g * (std::min(3., (d + .015) / std::max(.1, dot(g, g))) / p.arity);
                    move[id] = norm(next) > cap ? unit(next) * cap : next;
                }
            }
        }
        // Near a narrow passage the closest-point normal may reverse.
        // Test the opposite tangent directions against the entire incident
        // patch, rejecting any trial that would lose vertex clearance.
        move = best;
        if (score > .01)
        {
            std::vector<std::vector<size_t>> incident(count);
            for (size_t k = 0; k < constraints.size(); ++k)
            {
                auto &p = samples[constraints[k].sample];
                for (int i = 0; i < p.arity; i++)
                {
                    auto id = p.id[i];
                    if (id != count && (incident[id].empty() || incident[id].back() != k))
                        incident[id].push_back(k);
                }
            }
            auto u = unit(cross(axis, std::abs(axis.z) < .9 ? Z : X)), v = cross(axis, u);
            for (double radius : {8., 4., 2., 1., .5})
            {
                for (size_t id = 0; id < count; id++)
                {
                    auto cost = [&](double limit) {
                        double peak = 0, integral = 0;
                        for (auto k : incident[id])
                        {
                            auto &c = constraints[k];
                            auto d = sample(c).first;
                            if (d <= 0)
                                continue;
                            if (c.sample < n && d > .003)
                                return 1e20;
                            peak = std::max(peak, d);
                            integral += d * d;
                            if (peak * peak + .05 * integral >= limit)
                                return 1e20;
                        }
                        return peak * peak + .05 * integral;
                    };
                    double low = cost(1e20);
                    if (low < .008)
                        continue;
                    P centre = move[id], choice = centre;
                    for (int k = 0; k < (sheet ? 2 : 8); k++)
                    {
                        auto ray = sheet ? dir[id] * (k ? 1. : -1.) : u * cos(k * 45 * rad) + v * sin(k * 45 * rad);
                        auto candidate = centre + ray * (radius * scale);
                        if (norm(candidate) > cap)
                            continue;
                        move[id] = candidate;
                        auto val = cost(low);
                        if (val < low)
                        {
                            choice = candidate;
                            low = val;
                        }
                    }
                    move[id] = choice;
                }
            }
            best = move;
        }
        for (size_t i = 0; i < n; ++i)
        {
            auto v = best[group(i)];
            m.xyz[3 * i] += float(.001 * v.x);
            m.xyz[3 * i + 1] += float(.001 * v.y);
            m.xyz[3 * i + 2] += float(.001 * v.z);
        }
    }
    void wrap(AnatomyPart &m, const MotionResult &o, const std::vector<Bounds> &boxes) const
    {
        if (!m.sheetColumns && (m.xyz.size() < 78 || (m.xyz.size() - 6) % 72))
            return;
        auto &rest = contact.at(index.at(m.name));
        auto axis = unit(pos(m, m.xyz.size() - 3) - pos(m, 0));
        auto box = bounds(m);
        bool trap = m.name.starts_with("trapezius_");
        bool routed = cuff(m.name) || biceps(m.name);
        bool refine = routed || m.name.starts_with("elbow_tendon.") || m.name.starts_with("deltoid_") ||
                      m.name.starts_with("teres_major.");
        P margin = P{1, 1, 1} * ((refine || trap ? 36 : 18) * scale);
        box.lo = box.lo - margin;
        box.hi = box.hi + margin;
        std::vector<size_t> candidates;
        for (size_t i = 0; i < bones.size(); ++i)
            if (box.overlaps(boxes[i]))
                candidates.push_back(i);
        if (candidates.empty())
            return;
        if (m.sheetColumns)
        {
            // Paired sheet faces differ only along the transformed bind Z.
            // Moving both by the same amount keeps thickness and projected winding.
            size_t count = m.xyz.size() / 6, cols = m.sheetColumns;
            std::vector<double> offsets(count);
            P normal{};
            for (size_t j = 0; j < count; ++j)
            {
                auto v = pos(m, 3 * j) - pos(m, 3 * (j + count));
                if (norm(v) > 1e-5)
                {
                    normal = unit(v);
                    break;
                }
            }
            if (norm(normal) < .9)
                return;
            // The upper trapezius passes over the moving scapular spine.
            // Permit sliding up to the attachment poles on both faces.
            size_t border = trap ? 0 : cols;
            auto fixed = [&](size_t k) {
                size_t j = (k / 3) % count;
                bool edge = j % cols == 0 || j % cols == cols - 1;
                return edge && ((j < cols && k / 3 < count) || (j >= count - cols && k / 3 >= count));
            };
            auto direction = [&](size_t j) {
                auto diff = pos(m, 3 * j) - pos(m, 3 * (j + count));
                return trap && norm(diff) > 1e-6 ? unit(diff) : normal;
            };
            for (size_t j = border; j < count - border; ++j)
            {
                auto cost = [&](double h) {
                    double worst = 0;
                    for (auto i : candidates)
                    {
                        auto &b = bones[i];
                        auto &f = o.frames.at(b.frame);
                        for (auto k : {3 * j, 3 * (j + count)})
                        {
                            if (fixed(k))
                                continue;
                            auto p = inverse(f, pos(m, k) + direction(j) * h);
                            auto &box = b.rest;
                            if (p.x < box.lo.x || p.x > box.hi.x || p.y < box.lo.y || p.y > box.hi.y ||
                                p.z < box.lo.z || p.z > box.hi.z)
                                continue;
                            double d = -b.field.sample(p, .001).distance_mm;
                            if (d > worst)
                                d += std::min(0., b.field.sample(pos(rest, k), .001).distance_mm);
                            worst = std::max(worst, d);
                        }
                    }
                    return worst + (trap ? .002 : .08) * std::abs(h);
                };
                double score = cost(0);
                if (score < .1)
                    continue;
                for (int n = 1; n <= (trap ? 22 : 8); ++n)
                    for (double sign : {1., -1.})
                    {
                        double h = sign * n * 1.5 * scale;
                        if ((trap ? .002 : .08) * std::abs(h) > score)
                            continue;
                        auto v = cost(h);
                        if (v < score)
                        {
                            score = v;
                            offsets[j] = h;
                        }
                    }
                if (trap && offsets[j] != 0)
                {
                    // Approach the first clear surface along the sheet normal.
                    double h = offsets[j];
                    for (int k = 1; k < 8; ++k)
                    {
                        double q = h - std::copysign(1.5 * scale * k / 8, h);
                        if (cost(q) < score)
                        {
                            score = cost(q);
                            offsets[j] = q;
                        }
                    }
                }
            }
            for (size_t j = border; j < count - border; ++j)
            {
                auto h = offsets[j];
                if (!trap)
                    h = h * .6 + .1 * (offsets[j - cols] + offsets[j + cols] + offsets[j - (j % cols != 0)] +
                                       offsets[j + (j % cols != cols - 1)]);
                if (fixed(3 * j) || fixed(3 * (j + count)))
                {
                    auto thickness = norm(pos(m, 3 * j) - pos(m, 3 * (j + count)));
                    h = std::clamp(h, -.65 * thickness, .65 * thickness);
                }
                auto shift = direction(j) * h;
                for (auto k : {3 * j, 3 * (j + count)})
                {
                    if (fixed(k))
                        continue;
                    m.xyz[k] += float(.001 * shift.x);
                    m.xyz[k + 1] += float(.001 * shift.y);
                    m.xyz[k + 2] += float(.001 * shift.z);
                }
            }
            return;
        }
        auto begin = pos(m, 0), finish = pos(m, m.xyz.size() - 3);
        Pulley eye{};
        double engagement = 0;
        if (routed)
        {
            eye = guide(rest, o, begin, finish);
            auto t = m.name.substr(m.name.size() - 2);
            auto &f = o.frames.at("scapula" + t);
            auto localEnd = inverse(f, finish);
            engagement = std::clamp(
                norm(localEnd - pos(rest, rest.xyz.size() - 3)) / (scale * (biceps(m.name) ? 55 : 18)), 0., 1.);
        }
        for (size_t start = 3; start + 72 < m.xyz.size(); start += 72)
        {
            P shift{};
            auto evaluate = [&](P offset, P &correction) {
                double worst = 0;
                for (auto i : candidates)
                {
                    auto &b = bones[i];
                    auto &f = o.frames.at(b.frame);
                    for (size_t j = start; j < start + 72; j += 3)
                    {
                        auto v = inverse(f, pos(m, j) + offset);
                        if (v.x < b.rest.lo.x || v.y < b.rest.lo.y || v.z < b.rest.lo.z || v.x > b.rest.hi.x ||
                            v.y > b.rest.hi.y || v.z > b.rest.hi.z)
                            continue;
                        auto hit = b.field.sample(v, .001);
                        if (-hit.distance_mm <= worst + .05)
                            continue;
                        double allowance = routed ? std::max(0., 1. - engagement * 4) : 1.;
                        double d =
                            -hit.distance_mm + allowance * std::min(0., b.field.sample(pos(rest, j), .001).distance_mm);
                        if (d > worst)
                        {
                            worst = d;
                            auto n = vectorOf(f, hit.normal);
                            correction = n - axis * dot(n, axis);
                        }
                    }
                }
                return worst;
            };
            P preferred{};
            if (engagement > 0)
            {
                P centre{};
                for (size_t k = start; k < start + 72; k += 3)
                    centre = centre + pos(m, k) * (1. / 24);
                double t = std::clamp(dot(centre - begin, axis) / norm(finish - begin), 0., 1.);
                double influence = std::min(t / eye.station, (1 - t) / (1 - eye.station));
                auto pull = eye.centre - centre;
                preferred = (pull - axis * dot(pull, axis)) * (influence * engagement);
                if (norm(preferred) > 30 * scale)
                    preferred = unit(preferred) * (30 * scale);
                shift = preferred;
            }
            P direction{};
            double d = evaluate(shift, direction);
            for (int iter = 0; iter < 5 && d > .15 && norm(direction) > .01; ++iter)
            {
                auto step = unit(direction) * std::min(d / norm(direction), 5 * scale);
                auto next = shift + step;
                if (norm(next) > (refine ? 34 : 15) * scale)
                    next = unit(next) * ((refine ? 34 : 15) * scale);
                P n{};
                double error = evaluate(next, n);
                if (error >= d)
                    break;
                direction = n;
                d = error;
                shift = next;
            }
            // A deeply embedded section can straddle both sides of a bone.
            // Search the section plane when opposing normals trap the local step.
            if (refine && d > .06)
            {
                // Constrain axial motion, then slide tangentially towards the
                // eyelet while keeping the entire ring outside each surface.
                auto u = unit(cross(axis, std::abs(axis.z) < .9 ? Z : X)), v = cross(axis, u);
                auto score = [&](P p) {
                    P ignored{};
                    return evaluate(p, ignored) + .002 * norm(p - preferred);
                };
                double best = score(shift);
                auto consider = [&](P p) {
                    if (norm(p) > 35 * scale || .002 * norm(p - preferred) >= best)
                        return;
                    double value = score(p);
                    if (value < best)
                    {
                        best = value;
                        shift = p;
                    }
                };
                consider({});
                for (int k = 0; k < 16; ++k)
                {
                    auto ray = u * cos(k * 22.5 * rad) + v * sin(k * 22.5 * rad);
                    for (double r : {4., 8., 12., 16., 21., 26., 31., 35.})
                        consider(ray * (r * scale));
                }
                for (double r : {2., 1., .5, .25})
                {
                    auto base = shift;
                    for (int k = 0; k < 8; ++k)
                        consider(base + (u * cos(k * 45 * rad) + v * sin(k * 45 * rad)) * (r * scale));
                }
            }
            else if (d > 3 * scale)
            {
                auto u = unit(cross(axis, std::abs(axis.z) < .9 ? Z : X)), v = cross(axis, u);
                double score = d + .06 * norm(shift);
                for (int k = 0; k < 10; ++k)
                {
                    auto ray = u * cos(k * 36 * rad) + v * sin(k * 36 * rad);
                    for (double radius : {6., 12., 18.})
                    {
                        P n{};
                        auto proposal = ray * (radius * scale);
                        double candidate = evaluate(proposal, n) + .06 * radius * scale;
                        if (candidate < score)
                        {
                            score = candidate;
                            shift = proposal;
                        }
                    }
                }
            }
            if (norm(shift) > 0)
                for (size_t j = start; j < start + 72; j += 3)
                {
                    m.xyz[j] += float(.001 * shift.x);
                    m.xyz[j + 1] += float(.001 * shift.y);
                    m.xyz[j + 2] += float(.001 * shift.z);
                }
        }
    }
    double scale;
    explicit Data(BodyRecipe r)
        : recipe(r), contact(anatomy_geometry(r)), display(display_anatomy_geometry(r)),
          scale(r.dimensions.height_mm / 1750.)
    {
        r.finger_joints = r.toe_joints = true;
        rig = evaluate_body(r).skeleton;
        for (S a : {"x", "y", "z"})
            limits["root." + a] = {-1e5, 1e5};
        for (S a : {"pitch", "roll", "yaw"})
            limits["pelvis." + a] = {-180, 180};
        limits["spine.pitch"] = {-35, 65};
        limits["spine.roll"] = {-35, 35};
        limits["spine.yaw"] = {-55, 55};
        limits["neck.pitch"] = {-45, 55};
        limits["neck.yaw"] = {-75, 75};
        for (S t : {".L", ".R"})
        {
            limits["lift" + t] = {0, 150};
            limits["reach" + t] = {-40, 105};
            limits["twist" + t] = {-65, 80};
            limits["elbow" + t] = {0, 110};
            limits["pronation" + t] = {-80, 80};
            limits["wrist" + t] = {-65, 70};
            limits["grip" + t] = {0, 1};
            limits["hip" + t] = {-25, 120};
            limits["abduct" + t] = {-25, 50};
            limits["turn" + t] = {-40, 45};
            limits["knee" + t] = {0, 120};
            limits["ankle" + t] = {-45, 30};
            limits["invert" + t] = {-15, 25};
            limits["toe" + t] = {-30, 60};
        }
        for (size_t i = 0; i < contact.size(); i++)
            index.emplace(contact[i].name, i);
        for (size_t i = 0; i < contact.size(); ++i)
        {
            auto &m = contact[i];
            if (m.tissue == Tissue::bone)
                bones.push_back({i, owner(m.name), TissueField({&m, 1}), bounds(m)});
        }
        for (auto &h : check(nullptr))
            baseline[{index.at(h.first), index.at(h.second)}] = h.depth_mm;
        // Bind once in rest space. A muscle must never switch bones during a pose.
        auto nearest = [&](P v) {
            double best = 1e30;
            const AnatomyPart *hit = nullptr;
            for (auto &b : contact)
                if (b.tissue == Tissue::bone)
                    for (size_t i = 0; i < b.xyz.size(); i += 3)
                    {
                        auto d = pos(b, i) - v;
                        double q = dot(d, d);
                        if (q < best)
                        {
                            best = q;
                            hit = &b;
                        }
                    }
            return owner(hit->name);
        };
        for (auto &m : contact)
            if (m.tissue != Tissue::bone)
            {
                auto &a = anchors[m.name];
                a = {nearest(pos(m, 0)), nearest(pos(m, m.xyz.size() - 3))};
                // Preserve the author's bind coordinates. Assign their motion to the
                // named landmarks in geometry.cpp, including shared tendon junctions.
                S t = m.name.substr(m.name.size() - 2);
                if (t != ".L" && t != ".R")
                    continue;
                S k = m.name.substr(0, m.name.size() - 2);
                auto on = [&](S key) { return key.ends_with("*") ? key.substr(0, key.size() - 1) + t : key; };
                auto link = [&](S origin, S end) { a = {on(origin), on(end)}; };
                auto any = [&](std::initializer_list<std::string_view> names) {
                    return std::find(names.begin(), names.end(), k) != names.end();
                };
                if (any({"biceps_long", "biceps_short"}))
                    link("scapula*", "biceps_join*");
                else if (k == "elbow_tendon")
                    link("biceps_join*", "radius*");
                else if (k == "triceps_long")
                    link("scapula*", "ulna*");
                else if (any({"triceps_lateral", "triceps_medial", "brachialis"}))
                    link("shoulder*", "ulna*");
                else if (any({"brachialis_tendon", "triceps_tendon"}))
                    link("ulna*", "ulna*");
                else if (any({"supraspinatus", "infraspinatus", "teres_minor", "subscapularis", "coracobrachialis",
                              "teres_major", "deltoid_lateral", "deltoid_posterior"}))
                    link("scapula*", "shoulder*");
                else if (any({"deltoid_anterior", "pectoralis_clavicular"}))
                    link("clavicle*", "shoulder*");
                else if (k.starts_with("serratus_anterior_"))
                    link("upper_chest", "scapula*");
                else if (k.starts_with("pectoralis_"))
                    link("upper_chest", "shoulder*");
                else if (k.starts_with("latissimus_"))
                    link(k == "latissimus_thoracic" ? "T7" : k == "latissimus_iliac" ? "T12" : "pelvis", "shoulder*");
                else if (k.starts_with("trapezius_"))
                    link(k == "trapezius_upper" ? "head" : k == "trapezius_middle" ? "T1" : "T5", "scapula*");
                else if (any({"pronator_teres", "supinator", "brachioradialis"}))
                    link("shoulder*", "radius*");
                else if (k == "pronator_quadratus")
                    link("ulna*", "radius*");
                else if (k == "sternocleidomastoid")
                    link("clavicle*", "head");
                else if (k == "rectus")
                    link("upper_chest", "pelvis");
                else if (k == "psoas_major")
                    link("lumbar", "hip*");
                else if (any({"iliacus", "gluteus", "gluteus_medius", "gluteus_minimus", "piriformis",
                              "obturator_internus", "quadratus_femoris", "adductors", "adductor_longus",
                              "adductor_brevis", "tensor_fasciae_latae"}))
                    link("pelvis", "hip*");
                else if (any({"sartorius", "gracilis", "hamstrings", "semitendinosus", "semimembranosus"}))
                    link("pelvis", "knee*");
                else if (any({"biceps_femoris_short", "iliotibial_tract", "gastrocnemius", "gastrocnemius_lateral"}))
                    link("hip*", "knee*");
                else if (k == "quadriceps")
                    link("pelvis", "hip*");
                else if (k == "vastus_intermedius")
                    link("hip*", "hip*");
                else if (k.starts_with("vastus_") || k == "quadriceps_tendon")
                    link("hip*", "patella*");
                else if (k == "patellar_ligament")
                    link("patella*", "knee*");
                else if (k == "achilles")
                    link("knee*", "ankle*");
                else if (any({"soleus", "tibialis", "tibialis_posterior", "fibularis_longus", "fibularis_brevis",
                              "flexor_hallucis_longus", "flexor_digitorum_longus", "extensor_digitorum_longus"}))
                    link("knee*", "knee*");
            }
    }
    MotionResult fk(const Channels &, std::map<std::pair<S, double>, ShoulderPose> &, bool preview = false) const;
};
S MotionRig::bone_frame(const S &name)
{
    return owner(name);
}
MotionRig::MotionRig(const BodyRecipe &r) : data(std::make_shared<Data>(r))
{
}
const std::map<S, MotionAxis> &MotionRig::axes() const
{
    return data->limits;
}
MotionResult MotionRig::Data::fk(const Channels &q, std::map<std::pair<S, double>, ShoulderPose> &cache,
                                 bool preview) const
{
    MotionResult out;
    auto &f = out.frames;
    out.pose = q;
    auto at = [&](S k) { return rig.at(k).world_mm; };
    auto a = [&](S k) { return q.at(k); };
    auto trunk = [&](P p, S k, double w) {
        return rotate(p, Y, w * a(k + ".yaw")) * rotate(p, X, w * a(k + ".pitch")) * rotate(p, Z, w * a(k + ".roll"));
    };
    M root;
    root.translation = {a("root.x"), a("root.y"), a("root.z")};
    auto m = f["pelvis"] = root * trunk(at("pelvis"), "pelvis", 1);
    for (int i = 5; i >= 1; --i)
    {
        auto p = at("pelvis") + (at("lumbar") - at("pelvis")) * ((6 - i) / 5.);
        m = f["L" + std::to_string(i)] = m * trunk(p, "spine", .11);
    }
    f["lumbar"] = m;
    for (int i = 12; i >= 1; --i)
    {
        auto p = at("lumbar") + (at("upper_chest") - at("lumbar")) * ((13 - i) / 12.);
        m = f["T" + std::to_string(i)] = m * trunk(p, "spine", .45 / 12);
        if (i == 6)
            f["chest"] = m;
    }
    f["upper_chest"] = m;
    for (int i = 7; i >= 1; --i)
    {
        auto p = at("neck") + (at("head") - at("neck")) * ((7 - i) / 7.);
        m = f["C" + std::to_string(i)] = m * rotate(p, Y, a("neck.yaw") / 7) * rotate(p, X, a("neck.pitch") / 7);
        if (i == 7)
            f["neck"] = m;
    }
    f["head"] = f["crown"] = m;
    for (auto side : {Side::left, Side::right})
    {
        auto t = suffix(side);
        double sign = side == Side::left ? 1 : -1;
        auto j = [&](S k) { return at(k + t); };
        auto v = [&](S k) { return a(k + t); };
        auto [it, fresh] = cache.try_emplace(std::make_pair(t, v("lift")));
        auto &sp = it->second;
        if (fresh)
        {
            sp = shoulder_pose(rig, side, v("lift"));
            if (!preview && v("lift") > 0)
                fit_scapula(sp, side, contact, scale);
        }
        auto chest = f.at("upper_chest");
        f["clavicle" + t] = chest * rigid([&](P p) { return sp.clavicle(p); });
        f["scapula" + t] = chest * rigid([&](P p) { return sp.scapula(p); });
        auto upper = f["shoulder" + t] = chest * rigid([&](P p) { return sp.arm(p); }) *
                                         rotate(j("shoulder"), X, -v("reach")) *
                                         rotate(j("shoulder"), j("elbow") - j("shoulder"), sign * v("twist"));
        // The trochlea/capitulum in geometry.cpp lie above the rig elbow.
        auto hinge = j("elbow") + P{0, 5.5, 1} * scale;
        auto radialHead = j("elbow") + P{sign * 11, -6, 2} * scale;
        auto elbow = f["ulna" + t] = f["elbow" + t] = upper * rotate(hinge, X, -v("elbow"));
        auto radius = f["radius" + t] = elbow * rotate(radialHead, j("wrist") - radialHead, sign * v("pronation"));
        // The common musculotendinous junction stays on the anterior
        // upper arm. Allow proximal travel as the elbow flexes; only the
        // insertion beyond this guide follows pronation of the radius.
        M glide;
        glide.translation = unit(j("shoulder") - j("elbow")) * (12 * scale * std::sin(.5 * rad * v("elbow")));
        f["biceps_join" + t] = upper * glide;
        auto wrist = f["hand" + t] = f["wrist" + t] = radius * rotate(j("wrist"), Z, -sign * v("wrist"));
        Grip grip{v("grip"), v("grip")};
        for (int d = 0; d < 5; ++d)
        {
            auto finger = wrist;
            for (int n = 0; n < 3; ++n)
            {
                auto key = detail::HandFrame::joint(d, n, t);
                auto [x, y, z, w] = grip.rotation(key, recipe.hand);
                P axis{x, y, z};
                if (norm(axis) > 1e-10)
                    finger = finger * rotate(at(key), axis, 2 * atan2(norm(axis), w) / rad);
                f[key] = finger;
            }
        }
        auto hip = f["hip" + t] = f.at("pelvis") * rotate(j("hip"), Z, sign * v("abduct")) *
                                  rotate(j("hip"), X, -v("hip")) * rotate(j("hip"), Y, sign * v("turn"));
        auto bend = [&](bool cap) {
            return hip * rigid([&](P p) { return detail::knee_motion(p, j("knee"), scale, v("knee") * rad, cap); });
        };
        f["patella" + t] = bend(true);
        auto shin = f["knee" + t] = bend(false);
        auto foot = f["ankle" + t] =
            shin * rotate(j("ankle") + Z * (10 * scale), X, -v("ankle")) * rotate(j("ankle"), Z, sign * v("invert"));
        f["toe" + t] = foot * rotate(j("toe"), X, -v("toe"));
        for (int d = 0; d < 5; ++d)
        {
            auto toe = foot;
            for (int n = 0; n < detail::FootFrame::segments(d); ++n)
            {
                auto key = detail::FootFrame::joint(d, n, t);
                toe = f[key] = toe * rotate(at(key), X, -v("toe") * (n ? .15 : .85));
            }
        }
    }
    out.skeleton = rig;
    for (auto &j : out.skeleton.joints)
    {
        // The original elbow marker belongs to the distal humerus. The
        // forearm rotates about the offset condylar axis, not this marker.
        auto parentMarker = j.name.starts_with("elbow.") ? "shoulder" + j.name.substr(5) : j.name;
        j.world_mm = f.at(parentMarker).apply(j.world_mm);
        j.local_mm = j.world_mm - (j.parent < 0 ? P{} : out.skeleton.joints[j.parent].world_mm);
    }
    auto world = [&](S k) { return out.skeleton.at(k).world_mm; };
    out.center_mm = world("pelvis") * .18 + world("chest") * .32 + world("head") * .08;
    for (S t : {".L", ".R"})
        out.center_mm = out.center_mm + (world("hip" + t) + world("knee" + t)) * .065 + world("ankle" + t) * .03 +
                        world("elbow" + t) * .035 + world("wrist" + t) * .015;
    return out;
}
std::pair<std::string, std::string> MotionRig::attachment_frames(const std::string &name) const
{
    return data->anchors.at(name);
}
MotionResult MotionRig::solve(const MotionRequest &r) const
{
    Channels q;
    for (auto &[k, l] : axes())
        q[k] = 0;
    for (auto &[k, v] : r.pose)
    {
        if (!std::isfinite(v) || !axes().contains(k))
            throw std::invalid_argument("invalid pose: " + k);
        q[k] = std::clamp(v, axes().at(k).min, axes().at(k).max);
    }
    std::set<S> active(r.free_axes.begin(), r.free_axes.end());
    for (auto &k : active)
        if (!axes().contains(k))
            throw std::invalid_argument("unknown IK axis");
    if (!std::isfinite(r.supportMarginMm) || r.supportMarginMm < 0 || !std::isfinite(r.floor_mm) ||
        r.iterations > 200 || (r.balance && r.planted.empty()))
        throw std::invalid_argument("invalid support");
    for (auto &g : r.targets)
        if (!(g.weight > 0 && std::isfinite(g.weight + norm(g.bind_mm) + norm(g.goal_mm))))
            throw std::invalid_argument("invalid goal");
    std::map<std::pair<S, double>, ShoulderPose> cache;
    auto fk = [&](const Channels &v) { return data->fk(v, cache, r.previewShoulders); };
    const auto reference = q;
    for (auto &[k, w] : r.stiffness)
        if (!axes().contains(k) || !std::isfinite(w) || w < 0)
            throw std::invalid_argument("invalid stiffness");
    // Three sole landmarks lock the support foot in the neutral horizontal
    // footprint.
    auto residual = [&](MotionResult &o) {
        std::vector<double> e;
        auto append = [&](P p, double w) {
            for (double v : {p.x, p.y, p.z})
                e.push_back(v * w);
        };
        for (auto &g : r.targets)
        {
            auto d = o.frames.at(g.frame).apply(g.bind_mm) - g.goal_mm;
            o.target_error_mm = std::max(o.target_error_mm, norm(d));
            append(d, g.weight);
        }
        double lo = 1e9, hi = -1e9, s = data->scale;
        const detail::FootFrame foot(data->recipe.foot);
        double halfWidth = 32 * s * foot.breadth(136), forefoot = s * foot.forward(136);
        for (auto side : r.planted)
        {
            S k = "ankle" + suffix(side);
            auto x = data->rig.at(k).world_mm.x;
            lo = std::min(lo, x - halfWidth);
            hi = std::max(hi, x + halfWidth);
            for (auto p : {P{x, 0, -37 * s}, P{x + halfWidth, 0, forefoot}, P{x - halfWidth, 0, forefoot}})
            {
                auto d = o.frames.at(k).apply(p) - (p + Y * r.floor_mm);
                o.floor_error_mm = std::max(o.floor_error_mm, norm(d));
                append(d, 2);
            }
        }
        if (r.balance)
        {
            auto c = o.center_mm;
            P d{c.x - std::clamp(c.x, lo - r.supportMarginMm, hi + r.supportMarginMm), 0,
                c.z - std::clamp(c.z, -37 * s, forefoot)};
            o.imbalance_mm = norm(d);
            append(d, 1);
        }
        for (auto &[k, w] : r.stiffness)
            e.push_back(w * (o.pose.at(k) - reference.at(k)));
        return e;
    };
    auto cost = [](auto &v) { return std::inner_product(v.begin(), v.end(), v.begin(), 0.); };
    auto out = fk(q);
    auto e = residual(out);
    // Finite difference columns include the coupled blade, wrist and rolling
    // knee.
    for (unsigned iter = 0; iter < r.iterations && !active.empty() && cost(e) > .0001; ++iter)
    {
        std::map<S, std::vector<double>> jac;
        for (auto &k : active)
        {
            auto probe = q;
            auto l = axes().at(k);
            double h = k.starts_with("grip") ? .001 : .05;
            if (q.at(k) + h > l.max)
                h = -h;
            probe[k] += h;
            auto pose = fk(probe);
            auto &col = jac[k];
            col = residual(pose);
            for (size_t i = 0; i < e.size(); i++)
                col[i] = (col[i] - e[i]) / h;
        }
        // Solve the damped linearized least squares problem by coordinate
        // relaxation.
        auto err = e;
        Channels delta;
        for (int sweep = 0; sweep < 32; sweep++)
            for (auto &[k, c] : jac)
            {
                auto l = axes().at(k);
                double &d = delta[k];
                double cap = k.starts_with("root.") ? 80 : 10;
                double step = -(std::inner_product(c.begin(), c.end(), err.begin(), 0.) + .03 * d) / (cost(c) + .03);
                double next = std::clamp(d + step, std::max(-cap, l.min - q[k]), std::min(cap, l.max - q[k]));
                for (size_t i = 0; i < err.size(); i++)
                    err[i] += c[i] * (next - d);
                d = next;
            }
        bool improved = false;
        for (double w = 1; w > .01; w *= .5)
        {
            auto trial = q;
            for (auto &[k, d] : delta)
                trial[k] += w * d;
            auto pose = fk(trial);
            auto err2 = residual(pose);
            if (cost(err2) + 1e-10 < cost(e))
            {
                q = trial;
                out = std::move(pose);
                e = std::move(err2);
                improved = true;
                break;
            }
        }
        if (!improved)
            break;
    }
    // Test all moving vertices against a closed obstacle in obstacle bind space.
    // Backtrack together so fixing one contact cannot invalidate another.
    if (r.automatic != AutoContact::off)
        out.contacts_before = data->check(&out);
    auto blocking = [](const ContactHit &h) { return !h.joint && h.depth_mm > h.bind_mm + .1; };
    bool resolve = r.automatic == AutoContact::resolve;
    if (!r.contacts.empty() ||
        (resolve && std::any_of(out.contacts_before.begin(), out.contacts_before.end(), blocking)))
    {
        struct Pair
        {
            const AnatomyPart &part;
            S from, to, label;
            TissueField field;
            double rest;
        };
        std::vector<Pair> pairs;
        auto depth = [](const Pair &c, const MotionResult &o) {
            const auto &u = o.frames.at(c.from);
            const auto &v = o.frames.at(c.to);
            double d = 0;
            for (size_t i = 0; i < c.part.xyz.size(); i += 3)
            {
                auto sample = c.field.sample(inverse(v, u.apply(pos(c.part, i))));
                d = std::max(d, -sample.distance_mm);
            }
            return d;
        };
        auto zero = q;
        for (auto &[k, v] : zero)
            if (!k.starts_with("root.") && !k.starts_with("pelvis."))
                v = 0;
        auto bind = fk(zero);
        for (auto &[a, b] : r.contacts)
        {
            auto &u = data->contact.at(data->index.at(a));
            auto &v = data->contact.at(data->index.at(b));
            if (a == b || u.tissue != Tissue::bone || v.tissue != Tissue::bone)
                throw std::invalid_argument("expected distinct bones");
            pairs.push_back({u, owner(a), owner(b), a + "/" + b, TissueField({&v, 1}), 0});
            pairs.back().rest = depth(pairs.back(), bind);
            pairs.push_back({v, owner(b), owner(a), b + "/" + a, TissueField({&u, 1}), 0});
            pairs.back().rest = depth(pairs.back(), bind);
        }
        auto safe = [&](MotionResult &o) {
            bool ok = true;
            for (auto &c : pairs)
            {
                auto d = o.penetration_mm[c.label] = depth(c, o);
                if (d > c.rest + .1)
                    ok = false;
            }
            return ok && (!resolve || data->check(&o, true).empty());
        };
        if (!safe(out))
        {
            auto before = std::move(out.contacts_before);
            double lo = 0, hi = 1;
            // Roll back only the implicated limb chains when that produces a safe seed.
            auto seed = q;
            auto release = [&](const S &name) {
                auto frame = owner(name);
                int group = segment(frame);
                if (group <= 0)
                    return;
                for (auto &[key, value] : seed)
                {
                    if (!key.ends_with(frame.substr(frame.size() - 2)))
                        continue;
                    S axis = key.substr(0, key.size() - 2);
                    bool leg = axis == "hip" || axis == "abduct" || axis == "turn" || axis == "knee" ||
                               axis == "ankle" || axis == "invert" || axis == "toe";
                    if (leg == (group < 6))
                        value = 0;
                }
            };
            for (auto &h : before)
                if (blocking(h))
                {
                    release(h.first);
                    release(h.second);
                }
            for (auto &[a, b] : r.contacts)
            {
                release(a);
                release(b);
            }
            out = fk(seed);
            if (!safe(out))
            {
                seed = zero;
                out = bind;
                safe(out);
            }
            for (int i = 0; i < 12; i++)
            {
                double w = (lo + hi) * .5;
                auto trial = seed;
                for (auto &[k, v] : trial)
                    v += w * (q[k] - v);
                auto pose = fk(trial);
                if (safe(pose))
                {
                    out = std::move(pose);
                    lo = w;
                }
                else
                    hi = w;
            }
            out.contacts_before = std::move(before);
            out.contact_correction = 1 - lo;
            residual(out);
        }
    }
    if (r.automatic != AutoContact::off)
        out.contacts_after = out.contact_correction ? data->check(&out) : out.contacts_before;
    return out;
}
std::vector<ContactHit> MotionRig::muscle_contacts(const MotionResult &o, bool shoulder_faces) const
{
    std::vector<ContactHit> hits;
    std::vector<Bounds> boxes;
    for (auto &bone : data->bones)
        boxes.push_back(bounds(data->contact[bone.id], o.frames.at(bone.frame)));
    for (auto &m : geometry(o, false))
        if (m.tissue == Tissue::muscle || m.name.starts_with("elbow_tendon."))
        {
            auto box = bounds(m);
            auto base = data->contact.at(data->index.at(m.name));
            auto restBox = bounds(base);
            if (shoulder_faces && (Data::cuff(m.name) || Data::biceps(m.name) || m.name.starts_with("trapezius_") ||
                                   m.name.starts_with("elbow_tendon.")))
            {
                // Sample the same barycentric coordinates on posed and bind surfaces.
                auto refine = [](AnatomyPart &part) {
                    auto sample = [&](P p) {
                        for (double v : {p.x, p.y, p.z})
                            part.xyz.push_back(float(.001 * v));
                    };
                    for (auto f : part.triangles)
                    {
                        P sum{};
                        for (unsigned e = 0; e < 3; ++e)
                        {
                            auto a = f[e], b = f[(e + 1) % 3];
                            auto v = pos(part, 3 * a);
                            sum = sum + v;
                            if (a < b)
                                sample((v + pos(part, 3 * b)) * .5);
                        }
                        sample(sum * (1. / 3));
                    }
                };
                refine(base);
                refine(m);
            }
            for (size_t i = 0; i < data->bones.size(); ++i)
            {
                auto &bone = data->bones[i];
                auto &b = data->contact[bone.id];
                auto &frame = o.frames.at(bone.frame);
                bool exact =
                    shoulder_faces && (m.name.starts_with("trapezius_") || m.name.starts_with("supraspinatus."));
                if (!box.overlaps(boxes[i]) && !(exact && restBox.overlaps(bone.rest)))
                    continue;
                double d = Data::depth(m, {}, bone, frame);
                auto crossings = [&](const AnatomyPart &part, const M &transform) {
                    size_t count = 0;
                    for (auto f : part.triangles)
                    {
                        auto v = [&](int j) { return inverse(transform, pos(part, 3 * f[j])); };
                        if (bone.field.crosses(v(0), v(1), v(2)))
                            ++count;
                    }
                    return count;
                };
                auto n = exact ? crossings(m, frame) : 0;
                auto restCount = exact ? crossings(base, {}) : 0;
                if (d > .001 || n || restCount)
                    hits.push_back({m.name, b.name, d, Data::depth(base, {}, bone, {}), false, n, restCount});
            }
        }
    return hits;
}
std::vector<AnatomyPart> MotionRig::geometry(const MotionResult &o, bool display) const
{
    auto result = display ? data->display : data->contact;
    std::vector<Bounds> boxes;
    for (auto &b : data->bones)
        boxes.push_back(bounds(data->contact[b.id], o.frames.at(b.frame)));
    for (auto &m : result)
    {
        // Three bands share four attachment lines. Use the same boundary
        // transforms on both sides of a seam, including both sheet faces.
        if (m.name.starts_with("trapezius_") && m.sheetColumns)
        {
            S t = m.name.substr(m.name.size() - 2);
            int band = m.name.starts_with("trapezius_upper") ? 0 : m.name.starts_with("trapezius_middle") ? 1 : 2;
            const char *roots[] = {"head", "T1", "T5", "T12"};
            auto &left = o.frames.at(roots[band]);
            auto &right = o.frames.at(roots[band + 1]);
            auto &blade = o.frames.at("scapula" + t);
            auto &collar = o.frames.at("clavicle" + t);
            auto cols = m.sheetColumns;
            auto count = m.xyz.size() / 6;
            for (size_t i = 0; i < m.xyz.size(); i += 3)
            {
                size_t j = (i / 3) % count;
                double u = double(j % cols) / (cols - 1), v = double(j / cols) / (count / cols - 1);
                P p = pos(m, i);
                auto a = left.apply(p) * (1 - u) + right.apply(p) * u;
                auto b = (band ? blade : collar).apply(p) * (1 - u) + blade.apply(p) * u;
                auto point = a * (1 - v) + b * v;
                m.xyz[i] = float(.001 * point.x);
                m.xyz[i + 1] = float(.001 * point.y);
                m.xyz[i + 2] = float(.001 * point.z);
            }
            data->wrap(m, o, boxes);
            data->surfaceSlide(m, o, boxes);
            continue;
        }
        M map;
        P axis{}, extra{}, p{};
        double len = 1;
        if (m.tissue == Tissue::bone)
            map = o.frames.at(owner(m.name));
        else
        {
            auto &[a, b] = data->anchors.at(m.name);
            map = o.frames.at(a);
            p = pos(m, 0);
            P end = pos(m, m.xyz.size() - 3);
            P start = map.apply(p), goal = o.frames.at(b).apply(end);
            len = norm(end - p);
            if (len > 1e-6 && norm(goal - start) > 1e-6)
            {
                axis = unit(end - p);
                auto u = vectorOf(map, axis), v = unit(goal - start), n = cross(u, v);
                if (norm(n) <= 1e-9 && dot(u, v) < 0)
                    map = rotate(start, cross(u, std::abs(u.y) < .9 ? Y : X), 180) * map;
                else if (norm(n) > 1e-9)
                    map = rotate(start, n, atan2(norm(n), dot(u, v)) / rad) * map;
                extra = goal - map.apply(end);
            }
            else
                len = 1;
        }
        for (size_t i = 0; i < m.xyz.size(); i += 3)
        {
            auto x = pos(m, i);
            auto v = map.apply(x) + extra * (dot(x - p, axis) / len);
            m.xyz[i] = float(.001 * v.x);
            m.xyz[i + 1] = float(.001 * v.y);
            m.xyz[i + 2] = float(.001 * v.z);
        }
        if (m.tissue == Tissue::muscle || m.name.starts_with("elbow_tendon."))
        {
            data->wrap(m, o, boxes);
            data->surfaceSlide(m, o, boxes);
        }
    }
    for (S tag : {".L", ".R"})
    {
        auto part = [&](S name) {
            auto it = std::find_if(result.begin(), result.end(), [&](auto &m) { return m.name == name + tag; });
            if (it == result.end())
                throw std::logic_error("missing shoulder mesh");
            return &*it;
        };
        data->shoulderPass({part("trapezius_upper"), part("trapezius_middle"), part("trapezius_lower")}, o, boxes);
        data->shoulderPass({part("supraspinatus")}, o, boxes);
    }
    return result;
}
Character MotionRig::skin(const Character &bind, const MotionResult &o) const
{
    auto c = bind;
    if (c.skin.size() != c.positions.size())
        throw std::invalid_argument("missing skin weights");
    for (size_t i = 0; i < c.positions.size(); i++)
    {
        auto &p = c.positions[i];
        auto &n = c.normals.at(i);
        P v{}, normal{};
        for (int j = 0; j < 4; j++)
        {
            double w = c.skin[i].weights[j];
            if (!w)
                continue;
            auto &m = o.frames.at(bind.skeleton.joints.at(c.skin[i].joints[j]).name);
            v = v + m.apply(P{p[0], p[1], p[2]} * 1000) * w;
            normal = normal + vectorOf(m, {n[0], n[1], n[2]}) * w;
        }
        p = {float(.001 * v.x), float(.001 * v.y), float(.001 * v.z)};
        if (norm(normal) > 1e-10)
            normal = unit(normal);
        n = {float(normal.x), float(normal.y), float(normal.z)};
    }
    for (auto &j : c.skeleton.joints)
    {
        const auto &posed = o.skeleton.at(j.name);
        j.world_mm = posed.world_mm;
        j.local_mm = posed.local_mm;
    }
    return c;
}
BodyMuscles MotionRig::muscles(const Character &bind, const MotionResult &o, const Channels &activation, TissueHistory *history) const
{
    std::map<S, MuscleDrive> drives;
    for (auto &[k, v] : activation)
        drives[k].activation = v;
    auto parts = geometry(o, false);
    return solve_body_muscles(skin(bind, o), parts, drives, true, history);
}
MotionResult MotionRig::step(MotionState &state, MotionRequest request, std::span<const MuscleMotor> motors,
                             double dt) const
{
    if (!(dt > 0 && dt <= .03334))
        throw std::invalid_argument("motion dt");
    for (auto &[k, v] : state.pose)
        request.pose[k] = v;
    auto initial = solve(request);
    MotionState next{initial.pose, state.velocity_deg_s, {}};
    std::map<S, double> inertia;
    std::map<std::pair<S, double>, ShoulderPose> cache;
    for (auto &m : motors)
    {
        auto &k = m.axis;
        if (k.starts_with("root.") || k.starts_with("grip") ||
            !(m.activation >= 0 && m.activation <= 1 && m.max_force_n >= 0 && m.inertia_kg_m2 > 0 &&
              std::isfinite(m.max_force_n + m.inertia_kg_m2)))
            throw std::invalid_argument("motor parameters");
        if (inertia.contains(k) && inertia.at(k) != m.inertia_kg_m2)
            throw std::invalid_argument("conflicting joint inertia");
        inertia[k] = m.inertia_kg_m2;
        const auto &part = data->contact.at(data->index.at(m.muscle));
        if (part.tissue != Tissue::muscle)
            throw std::invalid_argument("expected muscle");
        auto &[a, b] = data->anchors.at(part.name);
        auto length = [&](double angle) {
            auto q = initial.pose;
            q.at(k) = angle;
            auto o = data->fk(q, cache);
            auto start = o.frames.at(a).apply(pos(part, 0)),
                 finish = o.frames.at(b).apply(pos(part, part.xyz.size() - 3));
            if (Data::cuff(part.name) || Data::biceps(part.name))
            {
                auto pulley = data->guide(part, o, start, finish);
                double length = norm(start - pulley.centre) + norm(finish - pulley.centre);
                if (Data::biceps(part.name))
                {
                    S tag = part.name.substr(part.name.size() - 2);
                    auto &tendon = data->contact.at(data->index.at("elbow_tendon" + tag));
                    auto insertion = o.frames.at("radius" + tag).apply(pos(tendon, tendon.xyz.size() - 3));
                    length += norm(insertion - finish);
                }
                return .001 * length;
            }
            return norm(start - finish) * .001;
        };
        auto l = axes().at(k);
        double v = initial.pose.at(k), low = std::max(l.min, v - .05), high = std::min(l.max, v + .05);
        // Virtual work: torque = -force * d(length)/d(angle).
        next.torque_nm[k] -= m.activation * m.max_force_n * (length(high) - length(low)) / ((high - low) * rad);
    }
    request.pose = initial.pose;
    for (auto &[k, I] : inertia)
    {
        auto &v = next.velocity_deg_s[k];
        v = (v + dt * next.torque_nm[k] / (I * rad)) * exp(-4 * dt);
        request.pose[k] += dt * v;
    }
    auto result = solve(request);
    for (auto &[k, I] : inertia)
    {
        auto l = axes().at(k);
        double value = result.pose.at(k);
        next.velocity_deg_s[k] = (value == l.min || value == l.max) ? 0 : (value - initial.pose.at(k)) / dt;
    }
    next.pose = result.pose;
    state = std::move(next);
    return result;
}
} // namespace avatelier
