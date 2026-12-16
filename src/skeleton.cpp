#include "avatelier/anatomy.hpp"
#include "bind_height.hpp"
#include <cmath>
#include <stdexcept>
#include <utility>
namespace avatelier
{
namespace
{
PointMm minus(PointMm a, PointMm b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
PointMm cross(PointMm a, PointMm b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
PointMm unit(PointMm a)
{
    auto n = std::hypot(a.x, a.y, a.z);
    if (n < 1e-9)
        throw std::invalid_argument("zero length segment");
    return {a.x / n, a.y / n, a.z / n};
}
} // namespace
const Joint &Skeleton::at(std::string_view name) const
{
    for (const auto &j : joints)
        if (j.name == name)
            return j;
    throw std::out_of_range("unknown joint: " + std::string(name));
}
PointMm Skeleton::attachment(std::string_view child, double fraction, double lateral, double depth) const
{
    const auto &joint = at(child);
    if (joint.parent < 0 || !(fraction >= 0 && fraction <= 1) || !std::isfinite(lateral) || !std::isfinite(depth))
        throw std::invalid_argument("invalid attachment");
    const auto &a = joints.at(joint.parent).world_mm;
    auto v = minus(joint.world_mm, a);
    auto axis = unit(v);
    auto side = unit(cross(axis, std::abs(axis.z) < .999 ? PointMm{0, 0, 1} : PointMm{0, 1, 0}));
    auto forward = cross(side, axis);
    return {a.x + fraction * v.x + lateral * side.x + depth * forward.x,
            a.y + fraction * v.y + lateral * side.y + depth * forward.y,
            a.z + fraction * v.z + lateral * side.z + depth * forward.z};
}

Skeleton resolve_skeleton(const BodyRecipe &recipe)
{
    Skeleton result;
    auto add = [&](std::string name, int parent, PointMm p) {
        PointMm base = parent < 0 ? PointMm{} : result.joints.at(parent).world_mm;
        result.joints.push_back({std::move(name), parent, minus(p, base), p});
        return int(result.joints.size()) - 1;
    };
    const double h = recipe.dimensions.height_mm;
    const double scale = h / 1750.;
    auto y = [&](double t) { return h * bind_height(t, recipe.legs); };
    auto pelvis = add("pelvis", -1, {0, y(.53), 0});
    auto lumbar = add("lumbar", pelvis, {0, y(.603), 0});
    auto chest = add("chest", lumbar, {0, y(.705), 0});
    auto upper = add("upper_chest", chest, {0, .792 * h, 0});
    auto neck = add("neck", upper, {0, .831 * h, 0});
    auto head = add("head", neck, {0, .882 * h, 0});
    add("crown", head, {0, h, 0});
    for (bool left : {true, false})
    {
        const std::string suffix = left ? ".L" : ".R";
        const auto &controls = left ? recipe.left : recipe.right;
        double side = left ? 1 : -1;
        auto arm = [&](double x, double t) {
            return PointMm{side * (recipe.dimensions.shoulder_mm * .5 + x * scale), t * h, 0};
        };
        auto shoulder = arm(-3, .789), elbow = arm(92, .614), wrist = arm(160, .478), hand = arm(204, .389);
        auto advance = [](PointMm base, PointMm v, double scale) {
            return PointMm{base.x + v.x * scale, base.y + v.y * scale, base.z + v.z * scale};
        };
        auto e = advance(shoulder, minus(elbow, shoulder), controls.upper_scale);
        auto w = advance(e, minus(wrist, elbow), controls.forearm_scale);
        auto clavicle = add("clavicle" + suffix, upper, {side * 16 * scale, .78 * h, 65 * scale});
        auto a = add("shoulder" + suffix, clavicle, shoulder);
        auto b = add("elbow" + suffix, a, e);
        auto c = add("wrist" + suffix, b, w);
        add("hand" + suffix, c, advance(w, minus(hand, wrist), 1));
        auto hip = add("hip" + suffix, pelvis, {side * 90 * scale, y(.505), 0});
        auto knee = add("knee" + suffix, hip, {side * 82 * scale, y(.267), 6 * scale});
        auto ankle = add("ankle" + suffix, knee, {side * 89 * scale, y(.075), 0});
        add("toe" + suffix, ankle, {side * 89 * scale, y(.026), 145 * scale});
    }
    return result;
}
} // namespace avatelier
