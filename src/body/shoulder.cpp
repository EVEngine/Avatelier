#include "avatelier/body/shoulder.hpp"
#include "avatelier/body/hybrid_skin.hpp"
#include "avatelier/body/slide.hpp"
#include "field_math.hpp"
#include <numbers>
#include <stdexcept>
namespace avatelier
{
using namespace field;
namespace
{
P zrot(P p, double a)
{
    return {p.x * cos(a) - p.y * sin(a), p.x * sin(a) + p.y * cos(a), p.z};
}
P yrot(P p, double a)
{
    return {p.x * cos(a) + p.z * sin(a), p.y, p.z * cos(a) - p.x * sin(a)};
}
P xrot(P p, double a)
{
    return {p.x, p.y * cos(a) - p.z * sin(a), p.y * sin(a) + p.z * cos(a)};
}
} // namespace
P ShoulderPose::clavicle(P p) const
{
    return collar_rad == 0 ? p : rest.sternum + zrot(p - rest.sternum, collar_rad);
}
P ShoulderPose::scapula(P p) const
{
    return blade_rad == 0 && contact_rad == 0
               ? p
               : frame.acromion + yrot(xrot(zrot(p - rest.acromion, blade_rad), tilt_rad), contact_rad);
}
P ShoulderPose::arm(P p, double weight) const
{
    if (!(weight >= 0 && weight <= 1))
        throw std::invalid_argument("arm weight");
    if ((!lift_rad && !contact_rad) || !weight)
        return p;
    auto q = p - rest.glenoid;
    double twist = weight * twist_rad;
    auto turned = q * cos(twist) + cross(axis, q) * sin(twist) + axis * (dot(axis, q) * (1 - cos(twist)));
    auto center = weight == 1 ? frame.glenoid : rest.glenoid + (frame.glenoid - rest.glenoid) * weight;
    return center + zrot(turned, weight * lift_rad);
}
ShoulderPose shoulder_pose(const Skeleton &rig, Side side, double degrees)
{
    if (!(degrees >= 0 && degrees <= 150))
        throw std::invalid_argument("arm elevation outside [0,150]");
    constexpr double rad = std::numbers::pi / 180;
    double sign = side == Side::left ? 1 : -1, k = rig.at("crown").world_mm.y / 1750.;
    std::string tag = sign > 0 ? ".L" : ".R";
    ShoulderPose p{};
    auto &a = p.rest;
    a.sternum = rig.at("clavicle" + tag).world_mm;
    a.glenoid = rig.at("shoulder" + tag).world_mm;
    a.acromion = a.glenoid + P{-11 * sign, 20, -18} * k;
    a.medial = a.acromion + P{-115 * sign, -28, -64} * k;
    a.inferior = a.acromion + P{-101 * sign, -155, -71} * k;
    a.coracoid = a.acromion + P{-25 * sign, -14, 47} * k;
    auto shaft = rig.at("elbow" + tag).world_mm - a.glenoid;
    if (!(k > 0 && len(shaft) > 1e-8))
        throw std::invalid_argument("shoulder rig");
    p.axis = unit(shaft);
    // Smoothly decelerate into the upper stop. Ease into the scapular rhythm
    // over 10 degrees either side of 20, retaining the original endpoints.
    double u = std::max(0., (degrees - 120) / 30);
    double lift = degrees + 30 * u * u * (1 - u);
    double onset = std::max(0., lift - 10);
    double t = (lift < 30 ? onset * onset / 40 : lift - 20) / 130;
    p.lift_rad = sign * lift * rad;
    p.twist_rad = -sign * 25 * rad * t * t * (3 - 2 * t);
    p.collar_rad = sign * 17 * t * rad;
    p.blade_rad = sign * 44 * t * rad;
    auto &b = p.frame;
    b.sternum = a.sternum;
    b.acromion = p.clavicle(a.acromion);
    // Fit the inferior angle to a curved chest proxy anchored at its bind
    // depth. Rotate about the AC joint so no scapular lengths can change.
    auto tip = p.scapula(a.inferior);
    double advance = (tip.x * tip.x - a.inferior.x * a.inferior.x) / (900 * k);
    if (advance > 0)
    {
        double lo = -18 * rad, hi = 0;
        for (int i = 0; i < 28; i++)
        {
            p.tilt_rad = (lo + hi) / 2;
            if (p.scapula(a.inferior).z > a.inferior.z + advance)
                lo = p.tilt_rad;
            else
                hi = p.tilt_rad;
        }
    }
    b.glenoid = p.scapula(a.glenoid);
    b.medial = p.scapula(a.medial);
    b.inferior = p.scapula(a.inferior);
    b.coracoid = p.scapula(a.coracoid);
    return p;
}
ScapularContact fit_scapula(ShoulderPose &pose, Side side, std::span<const AnatomyPart> parts, double scale, double yaw)
{
    if (!(scale > 0 && std::isfinite(scale) && std::isfinite(yaw)))
        throw std::invalid_argument("scapular scale or yaw");
    std::vector<P> ribs, blade;
    std::string tag = side == Side::left ? ".L" : ".R";
    for (auto &m : parts)
    {
        bool plate = m.name == "scapula" + tag;
        if (!plate && !(m.name.starts_with("rib") && m.name.ends_with(tag)))
            continue;
        if (m.xyz.size() % 3)
            throw std::invalid_argument("contact geometry");
        for (size_t i = 0; i < m.xyz.size() / 3; i++)
        {
            P p = read(m, i);
            if (plate)
                blade.push_back(p);
            else if (p.z < 0)
                ribs.push_back(p);
        }
    }
    if (blade.empty() || ribs.empty())
        throw std::invalid_argument("missing scapula or ribs");
    // Roll a quadratic envelope over the posterior rib samples. This bridges
    // intercostal gaps without fitting the blade to individual rib grooves.
    auto clearance = [&](bool rest) {
        double gap = 1e9;
        for (auto p : blade)
        {
            if (!rest)
                p = pose.rest.sternum + yrot(pose.scapula(p) - pose.rest.sternum, yaw);
            for (auto r : ribs)
            {
                double x = r.x - p.x, y = r.y - p.y;
                gap = std::min(gap, r.z - p.z + (x * x + y * y) / (36 * scale));
            }
        }
        return gap;
    };
    pose.contact_rad = 0;
    ScapularContact result{clearance(true), clearance(false)};
    double target = std::max(1. * scale, result.rest_mm);
    double best = std::abs(result.before_mm - target), bestAngle = 0;
    result.after_mm = result.before_mm;
    // Search from the free pose and stop at the closest bracket. Preserve the
    // best attainable clearance if a different part of the blade takes contact.
    double direction = (side == Side::left ? 1. : -1.) * (result.before_mm > target ? 1. : -1.);
    double lo = 0, hi = 0;
    auto trial = [&](double angle) {
        pose.contact_rad = direction * angle;
        double g = clearance(false);
        if (std::abs(g - target) < best)
        {
            best = std::abs(g - target);
            bestAngle = pose.contact_rad;
            result.after_mm = g;
        }
        return (g - target) * (result.before_mm - target) <= 0;
    };
    for (int i = 1; i <= 6 && best > .01 * scale; i++)
    {
        hi = i * 2. * std::numbers::pi / 180;
        if (trial(hi))
        {
            for (int j = 0; j < 10 && best > .01 * scale; j++)
            {
                double mid = (lo + hi) / 2;
                if (trial(mid))
                    hi = mid;
                else
                    lo = mid;
            }
            break;
        }
        lo = hi;
    }
    pose.contact_rad = bestAngle;
    auto &b = pose.frame;
    b.glenoid = pose.scapula(pose.rest.glenoid);
    b.medial = pose.scapula(pose.rest.medial);
    b.inferior = pose.scapula(pose.rest.inferior);
    b.coracoid = pose.scapula(pose.rest.coracoid);
    return result;
}
Girdle shoulder_frame(const Skeleton &rig, Side side, double degrees)
{
    return shoulder_pose(rig, side, degrees).frame;
}
namespace
{
struct Driver
{
    const ShoulderPose *pose = nullptr;
    bool arm = false;
    bool blade = false;
    P apply(P a) const
    {
        if (blade)
            return pose->scapula(a);
        return arm ? pose->arm(a) : pose->clavicle(a);
    }
};
std::vector<Driver> shoulder_drivers(const Skeleton &rig, const ShoulderPose &l, const ShoulderPose &r)
{
    const auto &joints = rig.joints;
    std::vector<Driver> drivers(joints.size());
    for (size_t j = 0; j < joints.size(); j++)
    {
        const auto &joint = joints[j];
        if (joint.parent >= int(j))
            throw std::invalid_argument("joint order");
        if (joint.parent >= 0)
            drivers[j] = drivers[joint.parent];
        if (joint.name == "clavicle.L" || joint.name == "clavicle.R")
            drivers[j] = {joint.name.ends_with(".L") ? &l : &r, false};
        if (joint.name == "shoulder.L" || joint.name == "shoulder.R")
            drivers[j] = {joint.name.ends_with(".L") ? &l : &r, true};
        if (joint.name == "scapula.L" || joint.name == "scapula.R")
            drivers[j] = {joint.name.ends_with(".L") ? &l : &r, false, true};
    }
    return drivers;
}
} // namespace
std::vector<SkinTransform> shoulder_palette(const Skeleton &rig, const ShoulderPose &left, const ShoulderPose &right)
{
    std::vector<SkinTransform> result;
    for (const auto &d : shoulder_drivers(rig, left, right))
    {
        SkinTransform t;
        if (d.pose)
        {
            const P o = d.apply({});
            const P x = d.apply({1, 0, 0}) - o, y = d.apply({0, 1, 0}) - o, z = d.apply({0, 0, 1}) - o;
            // The shoulder solver limits elevation to 150 degrees (positive quaternion scalar).
            double w = .5 * std::sqrt(1 + x.x + y.y + z.z);
            t.rotation = {(y.z - z.y) / (4*w), (z.x - x.z) / (4*w), (x.y - y.x) / (4*w), w};
            t.translation = {float(.001*o.x),float(.001*o.y),float(.001*o.z)};
        }
        result.push_back(t);
    }
    return result;
}
Character pose_shoulders(const Character &bind, double left, double right, std::span<const AnatomyPart> anatomy)
{
    auto l = shoulder_pose(bind.skeleton, Side::left, left), r = shoulder_pose(bind.skeleton, Side::right, right);
    auto out = bind;
    if (!left && !right)
        return out;
    if (!anatomy.empty())
    {
        double k = bind.skeleton.at("crown").world_mm.y / 1750.;
        if (left)
            fit_scapula(l, Side::left, anatomy, k);
        if (right)
            fit_scapula(r, Side::right, anatomy, k);
    }
    if (bind.skin.size() != bind.positions.size() || bind.normals.size() != bind.positions.size())
        throw std::invalid_argument("shoulder skin");
    auto drivers = shoulder_drivers(bind.skeleton, l, r);
    for (size_t i = 0; i < bind.positions.size(); i++)
    {
        auto v = bind.positions[i], n = bind.normals[i];
        P p{1000. * v[0], 1000. * v[1], 1000. * v[2]}, normal{n[0], n[1], n[2]}, q = p, m = normal;
        bool active = false;
        for (int j = 0; j < 4; j++)
        {
            double w = bind.skin[i].weights[j];
            if (!w)
                continue;
            auto d = drivers.at(bind.skin[i].joints[j]);
            if (!d.pose || !d.pose->lift_rad)
                continue;
            active = true;
            auto apply = [&](P a) { return d.apply(a); };
            auto moved = apply(p);
            q = q + (moved - p) * w;
            m = m + (apply(p + normal) - moved - normal) * w;
        }
        if (active)
        {
            out.positions[i] = {float(.001 * q.x), float(.001 * q.y), float(.001 * q.z)};
            m = unit(m);
            out.normals[i] = {float(m.x), float(m.y), float(m.z)};
        }
    }
    return out;
}

Character shoulder_slide_target(const Character &bind, double left, double right)
{
    const auto posed = pose_shoulders(bind, left, right);
    auto out = scapular_slide(bind, posed, {left / 150}, {right / 150});
    const auto l = shoulder_pose(bind.skeleton, Side::left, left);
    const auto r = shoulder_pose(bind.skeleton, Side::right, right);
    const auto drivers = shoulder_drivers(bind.skeleton, l, r);
    // glTF applies morphs before skinning. Invert each vertex's blended
    // rotation, not the rotations of its influences taken separately.
    for (size_t i = 0; i < bind.positions.size(); ++i)
    {
        const auto p = out.positions[i], n = out.normals[i];
        out.positions[i] = bind.positions[i];
        out.normals[i] = bind.normals[i];
        if (p == posed.positions[i] && n == posed.normals[i])
            continue;
        auto rotate = [&](P axis) {
            P v = axis;
            for (int k = 0; k < 4; ++k)
            {
                auto d = drivers.at(bind.skin[i].joints[k]);
                if (d.pose && d.pose->lift_rad)
                    v = v + (d.apply(axis) - d.apply({}) - axis) * bind.skin[i].weights[k];
            }
            return v;
        };
        const P x = rotate({1,0,0}), y = rotate({0,1,0}), z = rotate({0,0,1});
        const double det = dot(x, cross(y,z));
        if (std::abs(det) < 1e-8)
            throw std::runtime_error("singular shoulder blend");
        auto inverse = [&](P v) {
            return P{dot(v,cross(y,z))/det, dot(v,cross(z,x))/det, dot(v,cross(x,y))/det};
        };
        const auto q = posed.positions[i];
        const auto delta = inverse({p[0]-q[0], p[1]-q[1], p[2]-q[2]});
        out.positions[i][0] += float(delta.x);
        out.positions[i][1] += float(delta.y);
        out.positions[i][2] += float(delta.z);
        if (n != posed.normals[i])
        {
            const auto normal = unit(inverse({n[0], n[1], n[2]}));
            out.normals[i] = {float(normal.x),float(normal.y),float(normal.z)};
        }
    }
    return out;
}
} // namespace avatelier
