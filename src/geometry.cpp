#include "avatelier/geometry.hpp"
#include "axial.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>
namespace avatelier
{
namespace
{
PointMm sub(PointMm a, PointMm b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
PointMm add(PointMm a, PointMm v, double s = 1)
{
    return {a.x + s * v.x, a.y + s * v.y, a.z + s * v.z};
}
PointMm cross(PointMm a, PointMm b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
PointMm unit(PointMm p)
{
    double len = std::hypot(p.x, p.y, p.z);
    if (!(len > 1e-8))
        throw std::invalid_argument("empty segment");
    return {p.x / len, p.y / len, p.z / len};
}
struct Section
{
    double t, width, depth, shift = 0;
};
// Parallel elliptical sections with a transverse offset. u cross v points endward.
AnatomyPart loft(std::string name, Tissue tissue, PointMm a, PointMm b, double rx, double rz,
                 std::initializer_list<Section> profile, PointMm bend = {}, bool vertical = false)
{
    AnatomyPart part{std::move(name), tissue, {}, {}};
    auto axis = unit(sub(b, a));

    auto u = unit(cross(axis, std::abs(axis.z) < .99 ? PointMm{0, 0, 1} : PointMm{0, 1, 0}));
    if (vertical)
        u = unit(cross(cross(axis, PointMm{0, 1, 0}), axis));
    auto v = cross(axis, u);
    constexpr unsigned n = 24;
    auto vertex = [&](PointMm p) {
        for (double x : {p.x, p.y, p.z})
            part.xyz.push_back(float(x / 1000));
        return static_cast<unsigned>(part.xyz.size() / 3 - 1);
    };
    auto start = vertex(a);
    unsigned first = 1;
    for (auto row : profile)
    {
        auto p = add(add(a, sub(b, a), row.t), v, row.shift);
        p = add(p, bend, 4 * row.t * (1 - row.t));
        for (unsigned j = 0; j < n; j++)
        {
            auto angle = 2 * std::numbers::pi * j / n;
            vertex(add(add(p, u, rx * row.width * std::cos(angle)), v, rz * row.depth * std::sin(angle)));
        }
        for (unsigned j = 0; j < n; j++)
        {
            unsigned i = first + j, k = first + (j + 1) % n;
            if (first == 1)
                part.triangles.push_back({start, k, i});
            else
            {
                part.triangles.push_back({i - n, k - n, k});
                part.triangles.push_back({i - n, k, i});
            }
        }
        first += n;
    }
    auto end = vertex(b);
    for (unsigned j = 0; j < n; j++)
        part.triangles.push_back({end, first - n + j, first - n + (j + 1) % n});
    return part;
}
} // namespace
std::vector<AnatomyPart> detail::skin_envelopes(const Skeleton &rig)
{
    std::vector<AnatomyPart> parts;
    auto pos = [&](const char *name) { return rig.at(name).world_mm; };
    double scale = pos("crown").y / 1750.;
    auto hip = pos("hip.L"), pelvis = pos("pelvis"), lumbar = pos("lumbar"), chest = pos("chest"),
         upper = pos("upper_chest");
    double p = scale, c = scale;
    parts.push_back(loft("pelvis", Tissue::bone, {0, hip.y - 35 * scale, 0}, add(pelvis, sub(lumbar, pelvis), .63),
                         142 * p, 90 * p,
                         {{.06, .42, .48}, {.23, .76, .69}, {.43, .81, .81}, {.78, 1, 1}, {.95, .92, .85}}));
    parts.push_back(
        loft("ribcage", Tissue::bone, add(lumbar, sub(chest, lumbar), .26), upper, 140 * c, 95 * c,
             {{.03, .64, .71}, {.14, .93, .9}, {.42, 1, 1}, {.72, .94, .91}, {.92, .68, .69}, {.98, .41, .45}}));
    return parts;
}
Girdle shoulder_frame(const Skeleton &rig, Side side, double elevation_deg)
{
    if (!(elevation_deg >= 0 && elevation_deg <= 150))
        throw std::invalid_argument("arm elevation outside [0,150]");
    double sign = side == Side::left ? 1 : -1;
    std::string tag = sign > 0 ? ".L" : ".R";
    double k = rig.at("crown").world_mm.y / 1750.;
    auto sc = rig.at("clavicle" + tag).world_mm, socket = rig.at("shoulder" + tag).world_mm;
    auto rest = add(socket, {-11 * sign, 20, -18}, k);
    auto rotate = [&](PointMm v, double degrees) {
        double a = sign * degrees * std::numbers::pi / 180;
        return PointMm{v.x * std::cos(a) - v.y * std::sin(a), v.x * std::sin(a) + v.y * std::cos(a), v.z};
    };
    // Simplified frontal rhythm, with a late start and rigid scapular triangle.
    double t = elevation_deg > 20 ? (elevation_deg - 20) / 130 : 0;
    auto ac = add(sc, rotate(sub(rest, sc), 17 * t));
    auto blade = [&](double x, double y, double z) { return add(ac, rotate({sign * x * k, y * k, z * k}, 44 * t)); };
    return {sc, ac, blade(11, -20, 18), blade(-115, -28, -64), blade(-101, -155, -71), blade(-25, -14, 47)};
}
std::vector<PointMm> knee_path(const Skeleton &rig, Side side, double flexion_deg)
{
    if (!(flexion_deg >= 0 && flexion_deg <= 120))
        throw std::invalid_argument("knee flexion outside [0,120]");
    std::string tag = side == Side::left ? ".L" : ".R";
    double k = rig.at("crown").world_mm.y / 1750.;
    auto knee = rig.at("knee" + tag).world_mm;
    double a = flexion_deg * std::numbers::pi / 180.;
    auto around = [&](double t, double y, double z) {
        return add(knee, {0, y * std::cos(t) - z * std::sin(t), y * std::sin(t) + z * std::cos(t)}, k);
    };
    // Sample the extensor path over a circular condyle proxy. The patella tracks half the bend.
    std::vector<PointMm> path{rig.attachment("knee" + tag, .84, 0, 44 * k)};
    for (int i = 0; i <= 8; ++i)
        path.push_back(around(a * i / 8, 21 - 5.25 * i, 39));
    path.push_back(around(a, -57, 28));
    return path;
}
std::vector<AnatomyPart> anatomy_geometry(const BodyRecipe &recipe)
{
    for (const auto &[key, value] : recipe.muscles)
        if (!(value >= .5 && value <= 1.6))
            throw std::invalid_argument("muscle factor outside [0.5,1.6]: " + key);
    auto body = evaluate_body(recipe);
    const auto &s = body.skeleton;
    auto pos = [&](const std::string &name) { return s.at(name).world_mm; };
    double scale = recipe.dimensions.height_mm / 1750.;
    std::vector<AnatomyPart> parts;
    auto bone = [&](std::string name, PointMm a, PointMm b, double r, double depth = 1) {
        parts.push_back(loft(name, Tissue::bone, a, b, r * scale, r * depth * scale,
                             {{.02, .7, .7},
                              {.065, 1, 1},
                              {.16, .68, .67},
                              {.42, .51, .52},
                              {.7, .53, .55},
                              {.89, .78, .73},
                              {.95, 1, .9},
                              {.985, .64, .6}}));
    };
    auto skull = pos("head");
    parts.push_back(loft("skull", Tissue::bone, skull, pos("crown"), 74 * scale, 91 * scale,
                         {{.025, .46, .45, -22 * scale},
                          {.17, .74, .75, -12 * scale},
                          {.43, 1, 1},
                          {.69, .96, .96},
                          {.86, .76, .76},
                          {.96, .44, .44}}));
    auto pelvis = pos("pelvis"), lumbar = pos("lumbar"), upper = pos("upper_chest");
    detail::axial_bones(parts, s);
    pelvis.z = -56 * scale;
    lumbar.z = -35 * scale;

    upper.z = -51 * scale;
    bone("lumbar", pelvis, lumbar, 21);

    bone("neck.lower", upper, pos("neck"), 16);
    bone("neck.upper", pos("neck"), skull, 16);
    pelvis = pos("pelvis");
    upper = pos("upper_chest");
    for (bool left : {true, false})
    {
        const std::string suffix = left ? ".L" : ".R";
        auto at = [&](std::string name) { return pos(name + suffix); };
        const auto &arm = left ? body.left : body.right;
        const auto &control = left ? recipe.left : recipe.right;
        // Paired coarse muscle volumes. Each path uses the current bind chain.
        auto offset = [&](PointMm a, double x, double y, double z) {
            return PointMm{a.x + (left ? 1 : -1) * x * scale, a.y + y * scale, a.z + z * scale};
        };
        auto g = shoulder_frame(s, left ? Side::left : Side::right);
        auto head = [&](std::string key, PointMm center, double radius) {
            double r = radius * scale;
            parts.push_back(loft(key + suffix, Tissue::bone, add(center, {0, 1, 0}, r), add(center, {0, -1, 0}, r), r,
                                 r,
                                 {{.025, .312, .312},
                                  {.095, .587, .587},
                                  {.206, .809, .809},
                                  {.345, .951, .951},
                                  {.5, 1, 1},
                                  {.655, .951, .951},
                                  {.794, .809, .809},
                                  {.905, .587, .587},
                                  {.975, .312, .312}}));
        };
        head("humeral_head", g.glenoid, 20);
        head("femoral_head", at("hip"), 21);
        bone("humerus" + suffix, g.glenoid, arm.elbow, 21);
        bone("radius" + suffix, offset(arm.elbow, 11, -6, 2), offset(arm.wrist, 12, 0, 0), 12);
        bone("ulna" + suffix, offset(arm.elbow, -10, 5, -12), offset(arm.wrist, -11, 0, 0), 11);
        bone("hand" + suffix, arm.wrist, at("hand"), 22, .55);
        auto path = knee_path(s, left ? Side::left : Side::right);
        auto knee = at("knee"), ankle = at("ankle"), heel = offset(ankle, 0, -96, -33), cap = path[5];
        auto shaft = offset(at("hip"), 32, -36, 0);
        bone("femoral_neck" + suffix, at("hip"), shaft, 17);
        bone("femur" + suffix, shaft, knee, 29);
        bone("tibia" + suffix, knee, ankle, 22);
        bone("fibula" + suffix, offset(knee, 28, -28, -5), offset(ankle, 24, -14, 0), 9);
        bone("patella" + suffix, offset(cap, 0, 21, 0), offset(cap, 0, -21, 0), 18, .55);
        bone("hindfoot" + suffix, ankle, heel, 25);
        auto arch = offset(ankle, -12, -65, 43);
        bone("midfoot" + suffix, heel, arch, 22);
        bone("forefoot" + suffix, arch, at("toe"), 29, .48);

        auto cord = [&](std::string key, PointMm a, PointMm b, double r) {
            parts.push_back(loft(key + suffix, Tissue::tendon, a, b, r * scale, r * .55 * scale,
                                 {{.04, .9, 1}, {.5, 1, 1}, {.96, .9, 1}}));
        };
        cord("patellar_ligament", path[9], path.back(), 11);
        cord("quadriceps_tendon", path.front(), path[1], 15);
        cord("achilles", s.attachment("ankle" + suffix, .79, 0, -32 * scale), heel, 8);
        auto muscle = [&](std::string name, PointMm a, PointMm b, double w, double d) {
            auto key = name + suffix;
            auto it = recipe.muscles.find(key);
            double factor = it == recipe.muscles.end() ? 1 : it->second;
            parts.push_back(loft(
                key, Tissue::muscle, a, b, w * scale * factor, d * scale * factor,
                {{.04, .19, .15}, {.20, .70, .65}, {.43, 1, 1}, {.63, .94, .92}, {.83, .58, .55}, {.97, .18, .14}}));
        };
        auto ab = [&](double t, double z) { return s.attachment("elbow" + suffix, t, 0, z * scale); };
        auto fa = [&](double t, double z) { return s.attachment("wrist" + suffix, t, 0, z * scale); };
        auto thigh = [&](double t, double z) { return s.attachment("knee" + suffix, t, 0, z * scale); };
        auto calf = [&](double t, double z) { return s.attachment("ankle" + suffix, t, 0, z * scale); };
        auto mid = [&](double t, double x, double z) { return offset(add(pelvis, sub(upper, pelvis), t), x, 0, z); };
        // Resolve attachment sites on the current bone meshes, in bind mm.
        auto surface = [&](std::string name, PointMm hint) {
            for (const auto &part : parts)
                if (part.name == name && part.tissue == Tissue::bone)
                {
                    PointMm result{};
                    double best = 1e30;
                    for (size_t i = 0; i < part.xyz.size(); i += 3)
                    {
                        PointMm p{1000. * part.xyz[i], 1000. * part.xyz[i + 1], 1000. * part.xyz[i + 2]};
                        auto d = sub(p, hint);
                        double distance = d.x * d.x + d.y * d.y + d.z * d.z;
                        if (distance < best)
                        {
                            best = distance;
                            result = p;
                        }
                    }
                    return result;
                }
            throw std::logic_error("missing attachment bone: " + name);
        };
        auto local = [&](std::string name, PointMm hint) { return surface(name + suffix, hint); };
        std::vector<PointMm> support;
        for (const auto &bone : parts)
            if ((bone.name.starts_with("rib") || bone.name.starts_with("scapula")) && bone.name.ends_with(suffix))
            {
                for (size_t j = 0; j < bone.xyz.size(); j += 3)
                    if (bone.xyz[j + 2] < .01)
                        support.push_back({1000. * bone.xyz[j], 1000. * bone.xyz[j + 1], 1000. * bone.xyz[j + 2]});
            }
        auto bundle = [&](std::string group, std::string region, PointMm a, PointMm b, PointMm via, double width,
                          double depth, bool vertical = false) {
            std::string key = group + region + suffix;
            auto it = recipe.muscles.find(key);
            if (it == recipe.muscles.end())
                it = recipe.muscles.find(group + suffix);
            double gain = it == recipe.muscles.end() ? 1. : it->second;
            // Increase thickness preferentially. Parallel sections keep the
            // routed belly ordered even at the extremes of the gain range.

            auto axis = unit(sub(b, a));

            auto midpoint = add(a, sub(b, a), .5);
            auto bend = sub(via, midpoint);
            bend = add(bend, axis, -(bend.x * axis.x + bend.y * axis.y + bend.z * axis.z));
            auto mesh = loft(key, Tissue::muscle, a, b, width * scale * std::sqrt(gain), depth * scale * gain,
                             {{.035, .38, .24},
                              {.12, .76, .58},
                              {.23, .95, .85},
                              {.35, 1, 1},
                              {.48, .97, 1},
                              {.60, .89, .9},
                              {.71, .73, .73},
                              {.81, .55, .54},
                              {.9, .32, .34},
                              {.97, .16, .18}},
                             bend, vertical);
            mesh.group = group + suffix;
            parts.push_back(std::move(mesh));
        };
        auto clav = [&](double t) {
            return local("clavicle", offset(add(g.sternum, sub(g.acromion, g.sternum), t), 0, 0, 12));
        };
        auto hum = [&](double t, double x, double z) { return local("humerus", offset(ab(t, 0), x, 0, z)); };
        auto spine = [&](int n) {
            return surface("spinous" + std::to_string(n), offset(upper, 6, -23 * (n - 1) - 24, -100));
        };
        auto ridge = [&](double t) { return local("scapular_spine", add(g.medial, sub(g.acromion, g.medial), t)); };
        // Route eight separate slips around the lateral rib wall. The lower
        // slips converge towards the inferior angle on the costal face.
        for (int rib = 1; rib <= 8; ++rib)
        {
            auto id = std::to_string(rib);
            auto sideWall = local("rib" + id, offset(spine(rib), 190, -40, 90));
            auto origin = local("rib" + id, offset(sideWall, -8, -20, 55));
            double along = std::min(1., .18 * (rib - 1));
            auto target = add(g.medial, sub(g.inferior, g.medial), along);
            auto insertion = local("scapula", offset(target, rib >= 6 ? (8 - rib) * 6 : -8,
                                                         rib == 1 ? 32 : 0, 14));
            auto via = offset(sideWall, 7, .36 * (insertion.y - sideWall.y) / scale, -24);
            bundle("serratus_anterior", "_rib" + id, origin, insertion, via, rib < 4 ? 15 : 16, 5, true);
        }
        auto teresOrigin = local("scapula", offset(g.inferior, 14, 15, -12));
        auto teresEnd = hum(.23, -21, 10);
        bundle("teres_major", "", teresOrigin, teresEnd, offset(g.glenoid, -14, -68, -40), 20, 11);

        auto chestPoint = pos("chest");
        // A fan is bounded by four fibre paths. Adjacent bands sample
        // exactly the same two-sided edge even under separate gain controls.
        struct Fibre
        {
            PointMm start, end;
            double arch, drop = 0, inset = 0;
        };
        auto fan = [&](std::string group, std::array<std::string, 3> regions, std::array<Fibre, 4> paths, double depth,
                       bool back) {
            constexpr unsigned cols = 9, rows = 17, count = cols * rows;
            double face = back ? -1. : 1.;
            auto path = [&](int j, double t) {
                const auto &f = paths[j];
                // Match transverse samples across the wide shoulder and narrow scapular root.
                if (group == "trapezius" && j < 2)
                {
                    double ratio = recipe.dimensions.shoulder_mm / scale;
                    double speed = std::max(2.3, 11.0 - .075 * (ratio - 265));
                    t = t / (speed * (1 - t) + t);
                }
                auto p = add(f.start, sub(f.end, f.start), t);
                p.z += face * scale * f.arch * 4 * t * (1 - t);
                p.y -= scale * f.drop * 4 * t * (1 - t);
                p.x -= (left ? 1 : -1) * scale * f.inset * 4 * t * (1 - t);
                if (!back && j == 3)
                    p.y -= scale * 65 * t * t * (1 - t) * (1 - t);
                return p;
            };
            for (int band = 0; band < 3; ++band)
            {
                AnatomyPart part{group + "_" + regions[band] + suffix, Tissue::muscle, {}, {}, group + suffix};
                part.sheetColumns = cols;
                auto it = recipe.muscles.find(part.name);
                if (it == recipe.muscles.end())
                    it = recipe.muscles.find(part.group);
                double gain = it == recipe.muscles.end() ? 1. : it->second;
                for (unsigned layer = 0; layer < 2; layer++)
                    for (unsigned i = 0; i < rows; i++)
                    {
                        double t = double(i) / (rows - 1), belly = 4 * t * (1 - t);
                        auto a = path(band, t), b = path(band + 1, t);
                        // Smooth depth by projected distance without folding the attachment grid.
                        auto tangent = [&](int k) {
                            if (k == 0 || k == 3)
                                return sub(b, a);
                            auto before = sub(path(k, t), path(k - 1, t));
                            auto after = sub(path(k + 1, t), path(k, t));
                            double l = std::hypot(before.x, before.y);
                            double r = std::hypot(after.x, after.y);
                            return add({}, add(before, after), (k == band ? r : l) / std::max(1e-6, l + r));
                        };
                        auto da = sub(tangent(band), sub(b, a));
                        auto db = sub(tangent(band + 1), sub(b, a));
                        for (unsigned j = 0; j < cols; j++)
                        {
                            double u = double(j) / (cols - 1);
                            auto p = j == cols - 1 ? b : add(a, sub(b, a), u);
                            p.z += u * (1 - u) * ((1 - u) * da.z - u * db.z);
                            double across = (band + u) / 3., edge = 4 * across * (1 - across);
                            double local = 4 * u * (1 - u);
                            // The gain adjustment and its first derivative vanish at shared boundaries.
                            double field = belly * (.14 + .86 * edge);
                            if (!back)
                            {
                                // Pull the deep sternal fibres behind the clavicular lip near the arm.
                                double fold = std::exp(-60 * (t - .79) * (t - .79));
                                p.z -= scale * 9 * fold * across * belly;
                                field *= (1.32 - .76 * t) * (.78 + .47 * across);
                            }
                            if (group == "latissimus")
                            {
                                // Broad thin lumbar sheet thickens into the posterior axillary fold.
                                double fold = std::exp(-21 * (t - .76) * (t - .76));
                                field = belly * (.10 + .38 * t + 1.52 * fold) *
                                        (.28 + .72 * edge + .46 * across);
                            }
                            if (group == "trapezius")
                            {
                                // Keep the central aponeurosis shallow and soften the inferior tail.
                                double neck = std::exp(-12 * (across - .20) * (across - .20));
                                double medial = std::clamp(std::abs(p.x) / (45 * scale), 0., 1.);
                                field = belly * (.18 + .82 * medial * medial * (3 - 2 * medial)) *
                                        (.34 + .61 * edge + .75 * neck);
                            }
                            double height = scale * (1.3 + depth * field * (1 + (gain - 1) * local * local));
                            double base = p.z;
                            if (back && i > 0 && i + 1 < rows)
                            {
                                double wall = 1e6;
                                for (auto q : support)
                                {
                                    auto d = sub(p, q);
                                    wall = std::min(wall, q.z + (d.x * d.x + d.y * d.y) / (58 * scale) - 4 * scale);
                                }
                                double gap = (wall - base) / scale;
                                if (gap < 6)
                                    base = wall - 6 * scale / (1 + (6 - gap) / 6);
                            }
                            p.z = base + (layer ? 0 : face * height);
                            for (auto x : {p.x, p.y, p.z})
                                part.xyz.push_back(float(x * .001));
                        }
                    }
                // Close both faces and the thin perimeter using opposite windings.
                auto quad = [&](unsigned a, unsigned b, unsigned c, unsigned d) {
                    part.triangles.push_back({a, b, c});
                    part.triangles.push_back({a, c, d});
                };
                for (unsigned i = 0; i + 1 < rows; i++)
                    for (unsigned j = 0; j + 1 < cols; j++)
                    {
                        unsigned a = i * cols + j, b = a + 1, c = b + cols, d = a + cols;
                        quad(a, b, c, d);
                        quad(a + count, d + count, c + count, b + count);
                        if (!i)
                            quad(b, a, a + count, b + count);
                        if (!j)
                            quad(a, d, d + count, a + count);
                        if (i + 2 == rows)
                            quad(d, c, c + count, d + count);
                        if (j + 2 == cols)
                            quad(c, b, b + count, c + count);
                    }
                if (left == back)
                    for (auto &tri : part.triangles)
                        std::swap(tri[1], tri[2]);
                parts.push_back(std::move(part));
            }
        };
        auto insertion = [&](PointMm top, PointMm bottom, double t) { return add(top, sub(bottom, top), t); };
        auto pecTop = hum(.07, 2, 22), pecEnd = hum(.42, 2, 25);
        fan("pectoralis", {"clavicular", "sternal", "costal"},
            {{{clav(.46), pecTop, 33, 2},
              {surface("manubrium", offset(chestPoint, 15, 113, 88)), insertion(pecTop, pecEnd, .34), 49, 6},
              {surface("sternum", offset(chestPoint, 13, 28, 108)), insertion(pecTop, pecEnd, .7), 50, 13},
              {local("cartilage6", offset(chestPoint, 35, -12, 112)), pecEnd, 44, 18}}},
            22, false);
        auto root = local("scapular_spine", offset(g.medial, 22, -6, -5));
        auto distal = local("scapular_spine", offset(g.medial, 42, -15, 3));
        fan("trapezius", {"upper", "middle", "lower"},
            {{{surface("skull", offset(pos("head"), 9, 8, -70)), clav(.96), 24, 58, 12},
              {spine(1), ridge(.83), 21, -6, 2},
              {spine(5), root, 16, -(root.y - spine(5).y) / scale * .25, 3},
              {spine(12), distal, 20, 1, 2}}},
            15, true);
        // The inferior edge follows the iliac crest and ascends beside rib 10.
        auto latTop = hum(.07, -18, 10), latEnd = hum(.42, -22, 12);
        auto crest = [&](double x, double z) { return local("iliac_crest", offset(pelvis, x, 73, z)); };
        auto lateral = crest(89, -24);
        auto lowerRib = local("rib10", offset(pos("lumbar"), 134, 73, -10));
        double pull = (left ? 1 : -1) * (.5 * (lateral.x + latEnd.x) - lowerRib.x) / scale;
        // Use only the posterior part of the new layer as a bed for the lat.
        for (const auto &m : parts)
            if (m.group == "teres_major" + suffix || m.group == "serratus_anterior" + suffix)
                for (size_t j = 0; j < m.xyz.size(); j += 3)
                    if (m.xyz[j + 2] < 0)
                        support.push_back({1000. * m.xyz[j], 1000. * m.xyz[j + 1], 1000. * m.xyz[j + 2]});
        fan("latissimus", {"thoracic", "iliac", "costal"},
            {{{spine(7), latTop, 43, -25, 6},
              {spine(12), insertion(latTop, latEnd, .34), 44, -14, 11},
              {crest(42, -80), insertion(latTop, latEnd, .71), 36, 4, .42 * pull},
              {lateral, latEnd, 40, 9, .72 * pull}}},
            16, true);
        auto tuberosity = hum(.45, 22, 0);
        bundle("deltoid", "_anterior", clav(.82), tuberosity, offset(arm.shoulder, 28, -53, 47), 29, 18);
        bundle("deltoid", "_lateral", local("acromion", offset(g.acromion, 13, 0, 6)), tuberosity,
               offset(arm.shoulder, 63, -57, 0), 23, 34);
        bundle("deltoid", "_posterior", ridge(.7), tuberosity, offset(arm.shoulder, 28, -60, -49), 32, 19);
        muscle("rectus", mid(.58, 34, 91), mid(.04, 32, 81), 32, 17);
        muscle("oblique", mid(.55, 122, 25), mid(.10, 119, 27), 25, 42);

        muscle("triceps", ab(.06, -18), ab(.96, -24), 30, 22);
        muscle("forearm_flexor", fa(.04, 16), fa(.94, 15), 26, 17);
        muscle("forearm_extensor", fa(.08, -17), fa(.91, -12), 25, 17);
        muscle("gluteus", mid(.13, 75, -68), offset(thigh(.19, -50), 12, 0, 0), 62, 41);
        muscle("quadriceps", offset(pelvis, 109, 25, 48), path.front(), 35, 29);
        muscle("vastus_lateralis", offset(thigh(.11, 9), 33, 0, 0), offset(cap, 12, 19, 0), 31, 30);
        muscle("vastus_medialis", offset(thigh(.24, 15), -22, 0, 0), offset(cap, -13, 16, 0), 24, 26);
        muscle("hamstrings", offset(at("hip"), -21, -24, -45), offset(knee, 28, -28, -5), 40, 29);
        muscle("semitendinosus", offset(at("hip"), -24, -20, -44), offset(knee, -27, -43, 5), 26, 23);
        muscle("adductors", offset(thigh(.04, 0), -36, 0, 0), offset(thigh(.81, 0), -27, 0, 0), 29, 34);
        muscle("gastrocnemius", offset(knee, 0, 26, -32), calf(.79, -32), 42, 26);
        muscle("tibialis", calf(.06, 30), calf(.95, 19), 23, 16);
        muscle("soleus", calf(.20, -13), calf(.93, -18), 29, 18);

        // The front-facing belly tapers into a tendon just before the elbow.
        auto join = s.attachment("elbow" + suffix, .86, 0, 27 * scale);
        double radius = 16 * scale + .65 * control.muscle_mm;
        if (auto it = recipe.muscles.find("arm_flexor" + suffix); it != recipe.muscles.end())
            radius *= it->second;
        parts.push_back(loft("arm_flexor" + suffix, Tissue::muscle, g.coracoid, join, radius, radius,
                             {{.05, .17, .15, -4 * scale},
                              {.25, .72, .66, -14 * scale},
                              {.52, 1, 1, -16 * scale},
                              {.74, .91, .86, -10 * scale},
                              {.92, .47, .44, -3 * scale},
                              {.99, .22, .2}}));
        muscle("biceps_long", offset(g.glenoid, 0, 11, 4), join, 15, 18);
        double thickness = 3 * scale + control.tendon_mm;
        parts.push_back(loft(
            "elbow_tendon" + suffix, Tissue::tendon, join, offset(arm.insertion, 11, 0, 3), thickness, thickness * .75,
            {{.03, 1, 1}, {.32, .86, .86, -6 * scale}, {.6, .8, .8, -8 * scale}, {.92, .95, .85, -2 * scale}}));
    }
    for (const auto &[key, value] : recipe.muscles)
    {
        bool found = false;
        for (const auto &part : parts)
            if (part.tissue == Tissue::muscle && (part.name == key || (!part.group.empty() && part.group == key)))
                found = true;
        if (!found)
            throw std::invalid_argument("unknown muscle: " + key);
    }
    return parts;
}
} // namespace avatelier
