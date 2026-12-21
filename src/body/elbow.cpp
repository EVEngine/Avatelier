#include "avatelier/body/body_muscles.hpp"
#include "field_math.hpp"
#include <numbers>
#include <stdexcept>

namespace avatelier
{
BodyMuscles flex_elbow(const Character &bind, std::span<const AnatomyPart> anatomy, Side side, double degrees)
{
    using namespace field;
    if (!(degrees >= 0 && degrees <= 110) || bind.skin.size() != bind.positions.size() ||
        bind.normals.size() != bind.positions.size())
        throw std::invalid_argument("invalid elbow pose");
    if (degrees == 0)
        return solve_body_muscles(bind, anatomy, {});
    const std::string tag = side == Side::left ? ".L" : ".R";
    auto &rig = bind.skeleton;
    auto elbow = rig.at("elbow" + tag).world_mm;
    auto upper = unit(rig.at("shoulder" + tag).world_mm - elbow);
    auto distal = unit(rig.at("wrist" + tag).world_mm - elbow);
    auto hinge = unit(cross(distal, {0, 0, 1}));
    double angle = degrees * std::numbers::pi / 180.;
    auto rotate = [&](P p, double t) {
        double c = std::cos(angle * t), s = std::sin(angle * t);
        return p * c + cross(hinge, p) * s + hinge * (dot(hinge, p) * (1 - c));
    };
    auto posed = bind;
    std::vector<bool> follows(rig.joints.size());
    for (size_t j = 0; j < follows.size(); ++j)
    {
        auto &bone = rig.joints[j];
        follows[j] = bone.name == "elbow" + tag || (bone.parent >= 0 && follows.at(bone.parent));
    }
    for (size_t i = 0; i < posed.positions.size(); ++i)
    {
        double weight = 0;
        for (int k = 0; k < 4; k++)
            if (follows.at(bind.skin[i].joints[k]))
                weight += bind.skin[i].weights[k];
        if (!weight)
            continue;
        auto &v = posed.positions[i], &n = posed.normals[i];
        P p = elbow + rotate(P{v[0] * 1000., v[1] * 1000., v[2] * 1000.} - elbow, weight);
        auto normal = rotate({n[0], n[1], n[2]}, weight);
        v = {float(p.x * .001), float(p.y * .001), float(p.z * .001)};
        n = {float(normal.x), float(normal.y), float(normal.z)};
    }
    // Approximate excursion with a finite moment arm. One shared endpoint
    // per tendon keeps all contributing heads together during flexion.
    double scale = rig.at("crown").world_mm.y / 1750.;
    double effort = std::sin(angle * .75);
    P flex = upper * (14 * scale * angle), deep = upper * (9 * scale * angle), extend = upper * (-10 * scale * angle);
    std::map<std::string, MuscleDrive> drives;
    for (auto name : {"biceps_long", "biceps_short"})
        drives[name + tag] = {.8 * effort, {}, flex};
    drives["brachialis" + tag] = {.65 * effort, {}, deep};
    for (auto name : {"triceps_long", "triceps_lateral", "triceps_medial"})
        drives[name + tag] = {0, {}, extend};
    std::vector<AnatomyPart> parts(anatomy.begin(), anatomy.end());
    for (auto &m : parts)
    {
        if (!m.name.ends_with(tag))
            continue;
        auto name = m.name.substr(0, m.name.size() - 2);
        bool tendon = name == "elbow_tendon" || name == "triceps_tendon" || name == "brachialis_tendon";
        bool forearm = name == "radius" || name == "ulna" || name == "hand" || name.starts_with("forearm_") ||
                       name == "pronator_teres" || name == "pronator_quadratus" || name == "supinator" ||
                       name == "brachioradialis";
        bool hand = m.embedded && read(m, 0).y > elbow.y * .4 && read(m, 0).y < elbow.y;
        if (!(forearm || hand || tendon))
            continue;
        size_t last = m.xyz.size() / 3 - 1;
        auto a = read(m, 0), axis = read(m, last) - a;
        auto start = name == "elbow_tendon" ? flex : name == "triceps_tendon" ? extend : deep;
        for (size_t i = 0; i <= last; i++)
        {
            P p = read(m, i);
            double t = std::clamp(dot(p - a, axis) / dot(axis, axis), 0., 1.);
            auto q = elbow + rotate(p - elbow, 1);
            if (tendon)
                q = (p + start) * (1 - t) + q * t;
            if (name == "brachioradialis" || name == "pronator_teres" || name == "supinator")
            {
                // Keep the proximal attachment, rotate the distal insertion,
                // and align each cross section with the new centreline.
                auto newAxis = elbow + rotate(a + axis - elbow, 1) - a;
                auto u = unit(axis), v = unit(newAxis), h = cross(u, v);
                auto radial = p - a - axis * t;
                q = a + newAxis * t + radial + cross(h, radial) + cross(h, cross(h, radial)) * (1 / (1 + dot(u, v)));
            }
            write(m, i, q);
        }
    }
    return solve_body_muscles(posed, parts, drives);
}
} // namespace avatelier
