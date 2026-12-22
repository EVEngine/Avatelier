#include "hand_frame.hpp"
#include "avatelier/body/anatomy.hpp"
#include "foot_frame.hpp"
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
    const auto &handShape = recipe.hand;
    if (!(handShape.width >= .9 && handShape.width <= 1.1 && handShape.length >= .9 && handShape.length <= 1.1 &&
          handShape.thickness >= .9 && handShape.thickness <= 1.1 && handShape.thickness <= 1.05 * handShape.width))
        throw std::invalid_argument("hand gains outside [0.9,1.1] or fingers too thick for palm");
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
        double drop = 12 * scale * recipe.shape.shoulder_slope;
        shoulder.y -= drop;
        elbow.y -= drop;
        wrist.y -= drop;
        hand.y -= drop;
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
        auto hip = add("hip" + suffix, pelvis, {side * 90 * scale * recipe.legs.hip_span_scale, y(.505), 0});
        auto knee = add("knee" + suffix, hip, {side * 82 * scale, y(.267), 6 * scale});
        auto ankle = add("ankle" + suffix, knee, {side * 89 * scale, y(.075), 0});
        add("toe" + suffix, ankle, {side * 89 * scale, y(.026), detail::FootFrame(recipe.foot).forward(145) * scale});
    }
    if (recipe.finger_joints)
        for (int side : {1,-1})
        {
            std::string tag = side > 0 ? ".L" : ".R";
            auto &hand = result.at("hand" + tag);
            int root = int(&hand - result.joints.data());
            detail::HandFrame frame{result.at("wrist" + tag).world_mm, hand.world_mm, side, scale, recipe.hand};
            for (int digit = 0; digit < 5; ++digit)
            {
                int parent = root;
                int segment = 0;
                for (double t : {0., .46, .73})
                    parent = add(frame.joint(digit,segment++,tag),parent,frame.digit(digit,t));
            }
        }
    if (recipe.toe_joints)
        for (int side : {1, -1})
        {
            const std::string suffix = side > 0 ? ".L" : ".R";
            const int root = int(&result.at("toe" + suffix) - result.joints.data());
            const detail::FootFrame frame(recipe.foot);
            for (int k = 0; k < 5; ++k)
            {
                int parent = root;
                const double center = .5 * (frame.bounds[k] + frame.bounds[k + 1]);
                for (int j = 0; j < frame.segments(k); ++j)
                {
                    const double t = frame.pivot(k, j);
                    const double z = frame.base(center) + frame.lengths[k] * t;
                    const double x = 89 + center * (1 + .012 * t) * frame.breadth(z);
                    parent = add(frame.joint(k, j, suffix), parent,
                                 {side * x * scale, (frame.heights[k] + 1 + t * t) * scale, frame.forward(z) * scale});
                }
            }
        }
    return result;
}
} // namespace avatelier
