#include "avatelier/geometry.hpp"
#include "axial.hpp"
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
                 std::initializer_list<Section> profile)
{
    AnatomyPart part{std::move(name), tissue, {}, {}};
    auto axis = unit(sub(b, a));
    auto u = unit(cross(axis, std::abs(axis.z) < .99 ? PointMm{0, 0, 1} : PointMm{0, 1, 0}));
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
        muscle("pectoralis", mid(.68, 9, 81), offset(arm.shoulder, -22, -58, 54), 62, 24);
        muscle("trapezius", offset(pos("neck"), 14, 0, -37), mid(.48, 55, -73), 44, 20);
        muscle("latissimus", mid(.79, 110, -59), mid(.17, 64, -66), 45, 23);
        muscle("rectus", mid(.58, 34, 91), mid(.04, 32, 81), 32, 17);
        muscle("oblique", mid(.55, 122, 25), mid(.10, 119, 27), 25, 42);
        muscle("deltoid", g.acromion, offset(ab(.41, 0), 19, 0, 0), 44, 43);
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
            if (part.tissue == Tissue::muscle && part.name == key)
                found = true;
        if (!found)
            throw std::invalid_argument("unknown muscle: " + key);
    }
    return parts;
}
} // namespace avatelier
