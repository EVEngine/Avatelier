#include "avatelier/geometry.hpp"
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
std::vector<AnatomyPart> anatomy_geometry(const BodyRecipe &recipe)
{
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
    auto hip = pos("hip.L"), pelvis = pos("pelvis"), lumbar = pos("lumbar"), chest = pos("chest"),
         upper = pos("upper_chest");
    double p = recipe.dimensions.hip_mm / 980, c = recipe.dimensions.chest_mm / 960;
    parts.push_back(loft("pelvis", Tissue::bone, {0, hip.y - 35 * scale, 0}, add(pelvis, sub(lumbar, pelvis), .63),
                         142 * p, 90 * p,
                         {{.06, .42, .48}, {.23, .76, .69}, {.43, .81, .81}, {.78, 1, 1}, {.95, .92, .85}}));
    parts.push_back(
        loft("ribcage", Tissue::bone, add(lumbar, sub(chest, lumbar), .26), upper, 140 * c, 95 * c,
             {{.03, .64, .71}, {.14, .93, .9}, {.42, 1, 1}, {.72, .94, .91}, {.92, .68, .69}, {.98, .41, .45}}));
    bone("lumbar", pelvis, lumbar, 21);
    bone("thoracic.lower", lumbar, chest, 19);
    bone("thoracic.upper", chest, upper, 18);
    bone("neck.lower", upper, pos("neck"), 16);
    bone("neck.upper", pos("neck"), skull, 16);
    for (bool left : {true, false})
    {
        const std::string suffix = left ? ".L" : ".R";
        auto at = [&](std::string name) { return pos(name + suffix); };
        const auto &arm = left ? body.left : body.right;
        const auto &control = left ? recipe.left : recipe.right;
        bone("clavicle" + suffix, at("clavicle"), at("shoulder"), 11);
        bone("humerus" + suffix, arm.shoulder, arm.elbow, 21);
        bone("forearm" + suffix, arm.elbow, arm.wrist, 17);
        bone("hand" + suffix, arm.wrist, at("hand"), 22, .55);
        bone("femur" + suffix, at("hip"), at("knee"), 29);
        bone("shin" + suffix, at("knee"), at("ankle"), 24);
        bone("foot" + suffix, at("ankle"), at("toe"), 26);
        // The front-facing belly tapers into a tendon just before the elbow.
        auto join = s.attachment("elbow" + suffix, .86, 0, 27 * scale);
        double radius = 16 * scale + .65 * control.muscle_mm;
        parts.push_back(loft("arm_flexor" + suffix, Tissue::muscle, arm.origin, join, radius, radius,
                             {{.05, .17, .15, -4 * scale},
                              {.25, .72, .66, -14 * scale},
                              {.52, 1, 1, -16 * scale},
                              {.74, .91, .86, -10 * scale},
                              {.92, .47, .44, -3 * scale},
                              {.99, .22, .2}}));
        double thickness = 3 * scale + control.tendon_mm;
        parts.push_back(
            loft("elbow_tendon" + suffix, Tissue::tendon, join, arm.insertion, thickness, thickness * .75,
                 {{.03, 1, 1}, {.32, .86, .86, -6 * scale}, {.6, .8, .8, -8 * scale}, {.92, .95, .85, -2 * scale}}));
    }
    return parts;
}
} // namespace avatelier
