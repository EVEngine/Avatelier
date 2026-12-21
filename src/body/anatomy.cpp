#include "avatelier/body/anatomy.hpp"
#include "proportions.hpp"
#include "foot_frame.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace avatelier
{
namespace
{
constexpr double max_muscle = 20;
void validate(const ArmControls &c)
{
    auto range = [](double x, double lo, double hi, const char *label) {
        if (!(x >= lo && x <= hi))
            throw std::invalid_argument(label);
    };
    range(c.upper_scale, .75, 1.25, "upper_scale outside [0.75,1.25]");
    range(c.forearm_scale, .75, 1.25, "forearm_scale outside [0.75,1.25]");
    range(c.muscle_mm, 0, max_muscle, "muscle_mm outside [0,20]");
    range(c.tendon_mm, 0, 6, "tendon_mm outside [0,6]");
    range(c.fat_mm, 0, 15, "fat_mm outside [0,15]");
}
PointMm center(const Mannequin &m, const Mannequin::Loop &ring)
{
    PointMm p{};
    for (auto id : ring)
    {
        p.x += m.xyz[3 * id] * 1000.;
        p.y += m.xyz[3 * id + 1] * 1000.;
        p.z += m.xyz[3 * id + 2] * 1000.;
    }
    return {p.x / ring.size(), p.y / ring.size(), p.z / ring.size()};
}
ArmSnapshot deform(Mannequin &m, const Mannequin::ArmRegion &region, const ArmControls &c, const Skeleton &rig,
                   std::string suffix)
{
    const auto &rows = region.rows;
    const auto shoulder = center(m, rows[region.shoulder]);
    const auto neutral_elbow = center(m, rows[region.elbow]);
    const auto neutral_wrist = center(m, rows[region.wrist]);
    const auto elbow = rig.at("elbow" + suffix).world_mm;
    const auto distal = rig.at("wrist" + suffix).world_mm;
    const auto origin = rig.attachment("elbow" + suffix, .12);
    const auto insertion = rig.attachment("wrist" + suffix, .18);
    auto move = [&](std::uint32_t id, PointMm delta) {
        m.xyz[3 * id] += float(delta.x / 1000);
        m.xyz[3 * id + 1] += float(delta.y / 1000);
        m.xyz[3 * id + 2] += float(delta.z / 1000);
    };
    const PointMm hand = c.upper_scale == 1 && c.forearm_scale == 1
                             ? PointMm{}
                             : PointMm{distal.x - neutral_wrist.x, distal.y - neutral_wrist.y, 0};
    move(region.hand_cap, hand);
    for (unsigned r = 0; r < region.shoulder; ++r)
    {
        const auto p = center(m, rows[r]);
        PointMm delta = hand;
        if (r >= region.elbow)
        {
            delta = {(c.upper_scale - 1) * (p.x - shoulder.x), (c.upper_scale - 1) * (p.y - shoulder.y), 0};
        }
        else if (r >= region.wrist && (c.upper_scale != 1 || c.forearm_scale != 1))
        {
            delta = {elbow.x - neutral_elbow.x + (c.forearm_scale - 1) * (p.x - neutral_elbow.x),
                     elbow.y - neutral_elbow.y + (c.forearm_scale - 1) * (p.y - neutral_elbow.y), 0};
        }
        // Sample smooth axial profiles on the deformed bind-pose sections.
        double y = p.y + delta.y;
        auto bump = [](double t) { return t > 0 && t < 1 ? 4 * t * (1 - t) : 0.; };
        double belly = bump((origin.y - y) / (origin.y - elbow.y));
        double tendon = bump((elbow.y + (elbow.y - insertion.y) - y) / (2 * (elbow.y - insertion.y)));
        double fat = bump((shoulder.y - y) / (shoulder.y - distal.y));
        for (auto id : rows[r])
        {
            double x = m.xyz[3 * id] * 1000. - p.x, z = m.xyz[3 * id + 2] * 1000. - p.z;
            double radius = std::hypot(x, z);
            double front = std::max(0., z / radius);
            double offset = c.fat_mm * fat + c.muscle_mm * belly * (.4 + .6 * front) +
                            c.tendon_mm * tendon * front * front * front * front;
            move(id, {delta.x + offset * x / radius, delta.y, offset * z / radius});
        }
    }
    auto upper = rows[region.upper], forearm = rows[region.forearm];
    return {shoulder,
            elbow,
            distal,
            origin,
            insertion,
            upper,
            rows[region.elbow],
            forearm,
            circumference_mm(m.xyz, upper),
            circumference_mm(m.xyz, forearm)};
}
} // namespace
Skeleton resolve_skeleton(const BodyRecipe &);
BodySnapshot evaluate_body(const BodyRecipe &recipe)
{
    const auto &shape = recipe.shape;
    for (double x : {shape.pelvic_flare, shape.rib_size, shape.shoulder_slope, shape.waist_curve})
        if (!(x >= -1 && x <= 1))
            throw std::invalid_argument("body shape outside [-1,1]");
    for (double x : {shape.chest, shape.glute, shape.outer_thigh, shape.hips, shape.back})
        if (!(x >= 0 && x <= 25))
            throw std::invalid_argument("regional tissue outside [0,25] mm");
    validate(recipe.left);
    validate(recipe.right);
    BodySnapshot out{};
    out.mesh = mannequin(recipe.dimensions, recipe.legs, shape.shoulder_slope);
    out.skeleton = resolve_skeleton(recipe);
    if (recipe.foot.length != 1 || recipe.foot.width != 1)
    {
        const detail::FootFrame foot(recipe.foot);
        const double unit = recipe.dimensions.height_mm / 1750000.;
        auto &xyz = out.mesh.xyz;
        for (size_t i = 0; i < xyz.size(); i += 3)
        {
            if (xyz[i + 1] > .06 * recipe.dimensions.height_mm / 1000.)
                continue;
            const double z = xyz[i + 2] / unit;
            const double pivot = std::copysign(90 * recipe.dimensions.hip_mm / 980000., xyz[i]);
            xyz[i] = float(pivot + (xyz[i] - pivot) * foot.breadth(z));
            xyz[i + 2] = float(unit * foot.forward(z));
        }
    }
    out.left = deform(out.mesh, out.mesh.left_arm, recipe.left, out.skeleton, ".L");
    out.right = deform(out.mesh, out.mesh.right_arm, recipe.right, out.skeleton, ".R");
    if (recipe.proportions != Proportions{})
    {
        detail::ProportionMap map(recipe);
        map.apply(out.mesh.xyz);
        map.apply(out.skeleton);
        for (auto arm : {&out.left, &out.right})
        {
            for (auto p : {&arm->shoulder, &arm->elbow, &arm->wrist, &arm->origin, &arm->insertion})
                *p = map(*p);
            arm->upper_mm = circumference_mm(out.mesh.xyz, arm->upper_ring);
            arm->forearm_mm = circumference_mm(out.mesh.xyz, arm->forearm_ring);
        }
    }
    return out;
}
Fit fit_upper_arm(const BodyRecipe &recipe, Side side, double target, double tolerance)
{
    validate(recipe.left);
    validate(recipe.right);
    auto trial = recipe;
    return fit_channel(
        [&](double weight) {
            (side == Side::left ? trial.left : trial.right).muscle_mm = max_muscle * weight;
            auto result = evaluate_body(trial);
            return side == Side::left ? result.left.upper_mm : result.right.upper_mm;
        },
        target, tolerance);
}
} // namespace avatelier
