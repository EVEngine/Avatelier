#include "crest_guide.hpp"
#include "avatelier/body/geometry.hpp"
#include "arm_profiles.hpp"
#include "axial.hpp"
#include "axilla.hpp"
#include "foot_frame.hpp"
#include "knee_motion.hpp"
#include "hand_frame.hpp"
#include "proportions.hpp"
#include "reference_tables.hpp"
#include "sheet_reference.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string_view>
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
                 std::initializer_list<Section> profile, PointMm bend = {}, bool vertical = false,
                 bool mirrorRing = false)
{
    AnatomyPart part{std::move(name), tissue, {}, {}};
    auto axis = unit(sub(b, a));

    auto u = unit(cross(axis, std::abs(axis.z) < .99 ? PointMm{0, 0, 1} : PointMm{0, 1, 0}));
    if (vertical)
        u = unit(cross(cross(axis, PointMm{0, 1, 0}), axis));
    auto v = cross(axis, u);
    // Match opposite shoulders vertex for vertex so the solid solver
    // splits corresponding prisms along mirrored diagonals.
    if (mirrorRing)
        rx = -rx;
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
    if (mirrorRing)
        for (auto &triangle : part.triangles)
            std::swap(triangle[1], triangle[2]);
    return part;
}
// The template's fitted hip centre is the origin. The knee landmark lies
// 1 mm below the condyles. Blend translations only within the diaphysis.
AnatomyPart fit_femur(PointMm hip, PointMm knee, double scale, bool left)
{
    const auto &mesh = detail::femur_table().mesh;
    AnatomyPart bone{left ? "femur.L" : "femur.R", Tissue::bone, {}, {}};
    double side = left ? 1. : -1.;
    auto correction = sub(sub(knee, hip), {side * -15.1 * scale, -404.17 * scale, 1.8 * scale});
    bone.xyz.reserve(3 * mesh.xyz.size());
    bone.triangles.reserve(mesh.faces.size());
    for (const auto &v : mesh.xyz)
    {
        double t = std::clamp((-.01 * v[1] - 92.) / 235., 0., 1.);
        auto p = add(hip, {side * v[0], double(v[1]), double(v[2])}, .01 * scale);
        p = add(p, correction, t * t * (3 - 2 * t));
        for (double c : {p.x, p.y, p.z})
            bone.xyz.push_back(float(c * .001));
    }
    for (const auto &f : mesh.faces)
        bone.triangles.push_back({unsigned(f[0]), unsigned(f[left ? 1 : 2]), unsigned(f[left ? 2 : 1])});
    return bone;
}

// The mandible and its teeth share the surface rig's hinge and 14 degree range.
void append_skull(std::vector<AnatomyPart> &parts, PointMm head, double scale, double opening)
{
    const auto &skull = detail::skull_table();
    auto data = skull.coords.data();
    double angle = opening * 14 * std::numbers::pi / 180;
    for (const auto &part : skull.parts)
    {
        AnatomyPart m{part.name, Tissue::bone, {}, {}};
        bool moving = m.name == "mandible" || m.name == "lower_teeth";
        m.xyz.reserve(3 * part.vertices);
        m.triangles.reserve(part.faces);
        for (int i = 0; i < part.vertices; ++i, data += 3)
        {
            double x = data[0] * .01, y = data[1] * .01 + 6, z = data[2] * .01;
            if (moving)
            {
                double dy = y - 70.5, dz = z - 13;
                y = 70.5 + dy * std::cos(angle) - dz * std::sin(angle);
                z = 13 + dy * std::sin(angle) + dz * std::cos(angle);
            }
            for (double v : {head.x + x * scale, head.y + y * scale, head.z + z * scale})
                m.xyz.push_back(float(v * .001));
        }
        for (int i = 0; i < part.faces; ++i, data += 3)
            m.triangles.push_back({unsigned(data[0]), unsigned(data[1]), unsigned(data[2])});
        parts.push_back(std::move(m));
    }
}
} // namespace
std::vector<AnatomyPart> detail::skin_envelopes(const Skeleton &rig)
{
    std::vector<AnatomyPart> parts;
    auto pos = [&](const char *name) { return rig.at(name).world_mm; };
    double scale = pos("crown").y / 1750.;
    auto skull = pos("head");
    parts.push_back(loft("head_envelope", Tissue::bone, skull, pos("crown"), 74 * scale, 91 * scale,
                         {{.025, .46, .45, -22 * scale},
                          {.17, .74, .75, -12 * scale},
                          {.43, 1, 1},
                          {.69, .96, .96},
                          {.86, .76, .76},
                          {.96, .44, .44}}));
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
namespace
{
PointMm rotate_sagittal(PointMm p, PointMm pivot, double a)
{
    auto v = sub(p, pivot);
    return {p.x, pivot.y + v.y * std::cos(a) - v.z * std::sin(a),
            pivot.z + v.y * std::sin(a) + v.z * std::cos(a)};
}
// The rig's knee landmark is at the plateau, below the condylar axis.
PointMm bend_knee(PointMm p, PointMm knee, double scale, double a, bool patella)
{
    auto pivot = add(knee, {0, 20, -6}, scale);
    // Roll the plateau away from the posterior condyle and keep the
    // patella close to the narrowing anterior contour in deep flexion.
    double t = a / (2 * std::numbers::pi / 3);
    if (patella)
        p.z -= 12 * t * t * scale;
    else
        p.y -= 1.6 * t * t * scale;
    return rotate_sagittal(p, pivot, patella ? .5 * a : a);
}
AnatomyPart kneecap(const std::string &tag, PointMm center, double scale)
{
    return loft("patella" + tag, Tissue::bone, add(center, {0, 21, 0}, scale), add(center, {0, -21, 0}, scale),
                18 * scale, 10 * scale, {{.08, .63, .64}, {.28, 1, 1}, {.56, .96, .95}, {.85, .59, .6}});
}
} // namespace
PointMm detail::knee_motion(PointMm p, PointMm knee, double scale, double radians, bool patella)
{
    return bend_knee(p, knee, scale, radians, patella);
}
std::vector<PointMm> knee_path(const Skeleton &rig, Side side, double flexion_deg)
{
    if (!(flexion_deg >= 0 && flexion_deg <= 120))
        throw std::invalid_argument("knee flexion outside [0,120]");
    std::string tag = side == Side::left ? ".L" : ".R";
    double k = rig.at("crown").world_mm.y / 1750.;
    auto knee = rig.at("knee" + tag).world_mm;
    double a = flexion_deg * std::numbers::pi / 180.;
    std::vector<PointMm> path{rig.attachment("knee" + tag, .84, 0, 44 * k)};
    for (int i = 0; i <= 8; ++i)
        path.push_back(bend_knee(add(knee, {0, 41 - 5.25 * i, 39}, k), knee, k, a, true));
    path.push_back(bend_knee(add(knee, {0, -57, 28}, k), knee, k, a, false));
    return path;
}
std::vector<AnatomyPart> leg_joint_geometry(const BodyRecipe &recipe, Side side, double hip_deg, double knee_deg)
{
    if (!(hip_deg >= 0 && hip_deg <= 120 && knee_deg >= 0 && knee_deg <= 120))
        throw std::invalid_argument("leg flexion outside [0,120]");
    if (recipe.proportions != Proportions{})
    {
        auto base = recipe;
        base.proportions = {};
        auto parts = leg_joint_geometry(base, side, hip_deg, knee_deg);
        detail::ProportionMap map(recipe);
        for (auto &part : parts)
            map.apply(part.xyz);
        return parts;
    }
    auto rig = evaluate_body(recipe).skeleton;
    bool left = side == Side::left;
    std::string tag = left ? ".L" : ".R";
    auto hip = rig.at("hip" + tag).world_mm, knee = rig.at("knee" + tag).world_mm;
    double scale = recipe.dimensions.height_mm / 1750.;
    std::vector<AnatomyPart> trunk, out;
    detail::axial_bones(trunk, rig, recipe.shape);
    for (auto &m : trunk)
        if (m.name == "hip_bone" + tag)
            out.push_back(std::move(m));
    out.push_back(fit_femur(hip, knee, scale, left));
    detail::shin_bones(out, knee, rig.at("ankle" + tag).world_mm, scale, left);
    out.push_back(kneecap(tag, knee_path(rig, side)[5], scale));
    for (auto &m : out)
    {
        if (m.name == "hip_bone" + tag)
            continue;
        for (size_t i = 0; i < m.xyz.size(); i += 3)
        {
            PointMm p{1000. * m.xyz[i], 1000. * m.xyz[i+1], 1000. * m.xyz[i+2]};
            if (m.name != "femur" + tag)
                p = bend_knee(p, knee, scale, knee_deg * std::numbers::pi / 180, m.name == "patella" + tag);
            p = rotate_sagittal(p, hip, -hip_deg * std::numbers::pi / 180);
            m.xyz[i+1] = float(p.y * .001);
            m.xyz[i+2] = float(p.z * .001);
        }
    }
    return out;
}
std::vector<AnatomyPart> anatomy_geometry(const BodyRecipe &recipe)
{
    for (const auto &[key, value] : recipe.muscles)
        if (!(value >= .5 && value <= 1.6))
            throw std::invalid_argument("muscle factor outside [0.5,1.6]: " + key);
    if (recipe.proportions != Proportions{})
    {
        detail::ProportionMap map(recipe);
        auto base = recipe;
        base.proportions = {};
        auto parts = anatomy_geometry(base);
        for (auto &part : parts)
            map.apply(part.xyz);
        return parts;
    }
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
    append_skull(parts, skull, scale, recipe.face.jaw_open);
    auto pelvis = pos("pelvis"), upper = pos("upper_chest");
    detail::axial_bones(parts, s, recipe.shape);
    const auto guide = detail::trunk_guide(recipe, s);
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
        head("humeral_trochlea", offset(arm.elbow, -6, 6, 0), 13);
        head("capitulum", offset(arm.elbow, 10, 5, 1), 11);
        bone("humerus" + suffix, g.glenoid, arm.elbow, 21);
        bone("radius" + suffix, offset(arm.elbow, 11, -6, 2), offset(arm.wrist, 12, 0, 0), 12);
        bone("ulna" + suffix, offset(arm.elbow, -10, 5, -12), offset(arm.wrist, -11, 0, 0), 11);
        auto path = knee_path(s, left ? Side::left : Side::right);
        auto knee = at("knee"), ankle = at("ankle"), heel = offset(ankle, 0, -96, -33), cap = path[5];
        const size_t femurIndex = parts.size();
        parts.push_back(fit_femur(at("hip"), knee, scale, left));
        detail::shin_bones(parts, knee, ankle, scale, left);
        parts.push_back(kneecap(suffix, cap, scale));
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
        // Posterior bed shared by all three trapezius sheets, including
        // the broad insertion between the discrete bony landmarks.
        std::vector<PointMm> bed;
        for (const auto &bone : parts)
            if (bone.name.starts_with("spinous") ||
                (bone.name.ends_with(suffix) && (bone.name.starts_with("scapul") || bone.name.starts_with("acromion") ||
                                                 bone.name.starts_with("clavicle") || bone.name.starts_with("rib1.") ||
                                                 bone.name.starts_with("rib2."))))
                for (size_t j = 0; j < bone.xyz.size(); j += 3)
                    bed.push_back({1000. * bone.xyz[j], 1000. * bone.xyz[j + 1], 1000. * bone.xyz[j + 2]});
        std::vector<PointMm> support, blades;
        for (const auto &bone : parts)
            if ((bone.name.starts_with("rib") || bone.name.starts_with("scapula")) && bone.name.ends_with(suffix))
            {
                for (size_t j = 0; j < bone.xyz.size(); j += 3)
                    if (bone.xyz[j + 2] < .01)
                    {
                        support.push_back({1000. * bone.xyz[j], 1000. * bone.xyz[j + 1], 1000. * bone.xyz[j + 2]});
                        if (bone.name.starts_with("scapula"))
                            blades.push_back(support.back());
                    }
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
                             bend, vertical, !left && group == "deltoid");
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
            auto insertion = local("scapula", offset(target, rib >= 6 ? (8 - rib) * 6 : -8, rib == 1 ? 32 : 0, 14));
            auto via = offset(sideWall, 7, .36 * (insertion.y - sideWall.y) / scale, -24);
            bundle("serratus_anterior", "_rib" + id, origin, insertion, via, rib < 4 ? 15 : 16, 5, true);
        }
        auto teresOrigin = local("scapula", offset(g.inferior, 14, 15, -12));
        auto teresEnd = hum(.23, -21, 10);
        bundle("teres_major", "", teresOrigin, teresEnd, offset(g.glenoid, -14, -38, -15), 20, 11);

        auto chestPoint = pos("chest");
        // A fan is bounded by four fibre paths. Adjacent bands sample
        // exactly the same two-sided edge even under separate gain controls.
        struct Fibre
        {
            PointMm start, end;
            double arch, drop = 0, inset = 0;
        };
        auto fan = [&](std::string group, std::array<std::string, 3> regions, std::array<Fibre, 4> paths, bool back) {
            constexpr unsigned cols = 9, rows = 17, count = cols * rows;
            double face = back ? -1. : 1.;
            double routing = 1.;
            // Narrow shoulder spans leave less room for the anterior fold
            // to turn around the ribs before reaching the upper arm.
            const double span = recipe.dimensions.shoulder_mm / scale;
            const double wrap = back ? 17. : 12. + 3. * std::clamp((420. - span) / 15., 0., 1.);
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
                    p.y -= scale * 200 * t * t * (1 - t) * (1 - t);
                // Route the lower fibres over the axillary opening without
                // displacing either endpoint of the insertion.
                double turn = routing * 9.48 * t * t * t * (1 - t);
                // Follow the rib cage medially before wrapping onto the humerus.
                // Use the same displacement on shared edges of adjacent sheets.
                if (group == "latissimus" || !back)
                    p.x -= (left ? 1 : -1) * scale * turn * wrap;
                if (group == "latissimus")
                {
                    constexpr double rise[] = {0, 17, 64, 82};
                    p.y += scale * turn * rise[j];
                }
                if (!back)
                {
                    constexpr double rise[] = {0, 7, 24, 46};
                    p.y += scale * turn * rise[j];
                }
                return p;
            };
            // On extreme shoulder spans reduce lift for the entire fan.
            // XY is bilinear per strip, so check orientation at all corners.
            auto ordered = [&]() {
                for (unsigned i = 0; i + 1 < rows; ++i)
                    for (int j = 0; j < 3; ++j)
                    {
                        double t = double(i) / (rows - 1), u = double(i + 1) / (rows - 1);
                        PointMm q[] = {path(j, t), path(j + 1, t), path(j + 1, u), path(j, u)};
                        for (int k = 0; k < 4; ++k)
                        {
                            auto a = sub(q[(k + 1) % 4], q[k]), b = sub(q[(k + 3) % 4], q[k]);
                            if ((left ? 1 : -1) * cross(a, b).z <= .01)
                                return false;
                        }
                    }
                return true;
            };
            if (group != "trapezius")
                while (routing > 0 && !ordered())
                    routing = std::max(0., routing - .125);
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
                                field = belly * (.10 + .38 * t + 1.52 * fold) * (.28 + .72 * edge + .46 * across);
                            }
                            if (group == "trapezius")
                            {
                                // Keep the central aponeurosis shallow and soften the inferior tail.
                                double neck = std::exp(-12 * (across - .20) * (across - .20));
                                double medial = std::clamp(std::abs(p.x) / (45 * scale), 0., 1.);
                                field = belly * (.18 + .82 * medial * medial * (3 - 2 * medial)) *
                                        (.34 + .61 * edge + .75 * neck);
                            }
                            double nominal = 1.;
                            if (group == "trapezius")
                            {
                                const auto &ref = detail::trapezius;
                                double ratio = ref.lower_mm2 / ref.upper_mm2;
                                // Broaden the lower fan in depth across T5-T10 while
                                // retaining the thin interscapular transition above it.
                                double tail = std::clamp((across - .61) / .17, 0., 1.);
                                tail = tail * tail * (3 - 2 * tail);
                                double shoulder = std::exp(-30 * (across - .17) * (across - .17));
                                nominal += ref.thickness_mm * field * (1.04 + 1.35 * shoulder + (1 + ratio) * tail);
                            }
                            if (!back)
                            {
                                // Fan from the sternal bed into a thin, folded humeral insertion.
                                const auto &ref = detail::pectoralis;
                                double gradient = ref.lower_mm2 / ref.upper_mm2;
                                nominal = 1. + ref.thickness_mm * field * (.88 + .32 * gradient * across);
                            }
                            if (group == "latissimus")
                            {
                                const auto &ref = detail::latissimus;
                                double ratio = ref.lower_mm2 / ref.upper_mm2;
                                nominal = .9 + ref.thickness_mm * field * (1.18 + ratio * (1 - t));
                            }
                            // Preserve the pre-routing sectional mass. The turn
                            // shortens the transverse span most at the lower chest.
                            double level = (upper.y - p.y) / scale;
                            if (!back)
                                nominal *= 1 + routing * .864 * std::clamp((level - 102.3) / 53, 0., 1.) * belly;
                            if (group == "latissimus")
                                nominal *= 1 + routing * (1.01 - .11 * std::clamp((level - 172) / 70, 0., 1.)) *
                                                   std::clamp((level - 112) / 54, 0., 1.) * belly;
                            // Restore transverse area across the muscle belly
                            // while preserving the tendon and attachment rows.
                            if (!back)
                                nominal *= 1 + .076 * belly;
                            if (group == "latissimus")
                                nominal *= 1 + (.125 - .034 * std::clamp((level - 172) / 70, 0., 1.)) * belly;
                            double height = scale * (nominal + (nominal - 1.) * (gain - 1) * local * local);
                            double base = p.z;
                            double boneFloor = 0;
                            if (back && i > 0 && i + 1 < rows)
                            {
                                double wall = 1e6;
                                for (auto q : support)
                                {
                                    auto d = sub(p, q);
                                    wall = std::min(wall, q.z + (d.x * d.x + d.y * d.y) / (58 * scale) - 4 * scale);
                                }
                                // Do not force the sheet inside the inferior scapular angle.
                                // Soft supports such as teres major are allowed to yield.
                                for (auto q : blades)
                                {
                                    auto d = sub(p, q);
                                    boneFloor = std::max(boneFloor, -q.z - (d.x * d.x + d.y * d.y) / (35 * scale));
                                }
                                double gap = (wall - base) / scale;
                                if (gap < 6)
                                    base = wall - 6 * scale / (1 + (6 - gap) / 6);
                            }
                            if (i > 0 && i + 1 < rows)
                            {
                                // Rolling depth envelope across the neutral cage. Keep the
                                // attachment rows fixed and allow local growth off the bed.
                                double limit = -1e6;
                                for (auto q : guide)
                                {
                                    auto d = sub(p, q);
                                    limit = std::max(limit, face * q.z - (d.x * d.x + d.y * d.y) / (52 * scale));
                                }
                                double lateral = std::clamp(
                                    (std::abs(p.x) - recipe.dimensions.shoulder_mm * .25) / (60 * scale), 0., 1.);
                                double clearance = (7 + 13 * lateral + nominal) * scale;
                                double target = std::max(3 * scale, limit - clearance);
                                base = face * std::max(boneFloor, std::min(face * base, target));
                            }
                            if (group == "trapezius" && !((i == 0 || i + 1 == rows) && (j == 0 || j + 1 == cols)))
                            {
                                // Rolling paraboloid support in the posterior direction.
                                // Translate both layers equally, retaining the attachment corners.
                                for (auto q : bed)
                                {
                                    auto d = sub(p, q);
                                    double lower = std::clamp((across - .66) * 6, 0., 1.);
                                    base = std::min(base, q.z + (d.x * d.x + d.y * d.y) / ((36 + 16 * lower) * scale) -
                                                              (2 + 3 * lower) * scale);
                                }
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
        auto pecTop = hum(.07, 2, 22), pecEnd = hum(.29, 2, 25);
        fan("pectoralis", {"clavicular", "sternal", "costal"},
            {{{clav(.46), pecTop, 23, 2},
              {surface("manubrium", offset(chestPoint, 15, 113, 88)), insertion(pecTop, pecEnd, .34), 34, -4},
              {surface("sternum", offset(chestPoint, 13, 28, 108)), insertion(pecTop, pecEnd, .7), 36, -3},
              {local("cartilage6", offset(chestPoint, 35, -12, 112)), pecEnd, 29, 9}}},
            false);
        auto root = local("scapular_spine", offset(g.medial, 22, -6, -5));
        auto distal = local("scapular_spine", offset(g.medial, 42, -15, 3));
        fan("trapezius", {"upper", "middle", "lower"},
            {{{surface("skull", offset(pos("head"), 9, 8, -70)), local("clavicle", offset(clav(.96), 0, 16, -14)), 12,
               58, 12},
              {spine(1), local("scapular_spine", offset(ridge(.83), 4, 2, -18)), 12, -6, 2},
              {spine(5), root, 11, -(root.y - spine(5).y) / scale * .25, 3},
              {spine(12), distal, 13, 1, -22}}},
            true);
        // The inferior edge follows the iliac crest and ascends beside rib 10.
        auto latTop = hum(.07, -18, 10), latEnd = hum(.32, -22, 12);
        auto crest = [&](double x, double z) { return local("hip_bone", offset(at("hip"), x - 90, 117, z)); };
        // Back-sheet controls lie on the thoracolumbar fascia, not the bone itself.
        parts.push_back(detail::crest_guide(s, left ? Side::left : Side::right, recipe.shape.pelvic_flare));
        auto lateral = local("iliac_crest", offset(pelvis, 89, 73, -24));
        auto posterior = local("iliac_crest", offset(pelvis, 42, 73, -80));
        parts.pop_back();
        auto lowerRib = local("rib10", offset(pos("lumbar"), 134, 73, -10));
        double pull = (left ? 1 : -1) * (.5 * (lateral.x + latEnd.x) - lowerRib.x) / scale;
        // Use only the posterior part of the new layer as a bed for the lat.
        for (const auto &m : parts)
            if (m.group == "teres_major" + suffix || m.group == "serratus_anterior" + suffix)
                for (size_t j = 0; j < m.xyz.size(); j += 3)
                    if (m.xyz[j + 2] < 0)
                        support.push_back({1000. * m.xyz[j], 1000. * m.xyz[j + 1], 1000. * m.xyz[j + 2]});
        fan("latissimus", {"thoracic", "iliac", "costal"},
            {{{spine(7), latTop, 30, -25, 6},
              {spine(12), insertion(latTop, latEnd, .34), 30, -14, 11},
              {posterior, insertion(latTop, latEnd, .71), 25, 4, .42 * pull},
              {lateral, latEnd, 26, 9, .72 * pull}}},
            true);
        auto tuberosity = hum(.45, 22, 0);
        bundle("deltoid", "_anterior", clav(.82), tuberosity, offset(arm.shoulder, 28, -53, 47), 29, 18);
        bundle("deltoid", "_lateral", local("acromion", offset(g.acromion, 13, 0, 6)), tuberosity,
               offset(arm.shoulder, 63, -57, 0), 23, 34);
        bundle("deltoid", "_posterior", ridge(.7), tuberosity, offset(arm.shoulder, 28, -60, -49), 32, 19);
        detail::resolve_axilla(parts, suffix, scale);
        // Transverse clearance landmarks in template mm, mirrored with
        // the limb. Project into the section plane so axial order is unchanged.
        auto shiftSection = [&](AnatomyPart &part, int ring, PointMm shift, PointMm axis) {
            shift = add(shift, axis, -(shift.x * axis.x + shift.y * axis.y + shift.z * axis.z));
            for (int i = 3 + 72 * ring; i < 75 + 72 * ring; i += 3)
            {
                part.xyz[i] += float(.001 * shift.x);
                part.xyz[i + 1] += float(.001 * shift.y);
                part.xyz[i + 2] += float(.001 * shift.z);
            }
        };
        // Keep the cuff outside the axillary sheet projection: its rings must stay planar.
        // Rotator cuff: narrow the distal tendon and route each belly on
        // the corresponding face of the blade. Coordinates are bind hints.
        auto cuff = [&](std::string name, PointMm origin, PointMm target, PointMm bulge, double width) {
            auto a = local("scapula", origin);
            auto b = local("humeral_head", target);
            auto direction = unit(sub(b, a));
            auto bend = add(bulge, direction, -(direction.x * bulge.x + direction.y * bulge.y + direction.z * bulge.z));
            auto it = recipe.muscles.find(name + suffix);
            double gain = scale * (it == recipe.muscles.end() ? 1 : it->second);
            parts.push_back(
                loft(name + suffix, Tissue::muscle, a, b, width * gain, 5 * gain,
                     {{.06, .54, .48}, {.23, .98, .96}, {.45, 1, 1}, {.66, .68, .65}, {.84, .38, .32}, {.96, .22, .2}},
                     bend));
            auto clear = [&](int ring, double x, double y, double z) {
                shiftSection(parts.back(), ring, offset({}, x, y, z), direction);
            };
            if (name == "supraspinatus")
            {
                clear(3, 0, 6., 1.);
                clear(4, -.4, 9., 5.);
                clear(5, .9, 9., 5.);
            }
            else if (name == "infraspinatus")
            {
                clear(0, .65, -.3, -1.2);
                clear(1, .4, -.3, -.6);
                clear(2, .75, -.3, -1.3);
                clear(5, .3, .1, -.7);
            }
            else if (name == "teres_minor")
            {
                // Seat the posterior belly inside the narrow axillary fold.
                // Translate complete sections to preserve their planar caps.
                clear(1, 0, 0, .65);
                clear(2, 0, 0, 1.5);
                clear(3, 0, 0, .65);
                clear(5, .5, 1.6, -2.5);
            }
            else
                clear(5, -.9, -.6, 1.4);
        };
        cuff("supraspinatus", offset(g.medial, 19, 26, 0), offset(g.glenoid, 13.5, 6.2, 13.5), {0, 22 * scale, 0}, 9);
        cuff("infraspinatus", offset(g.medial, 22, -34, -22), offset(g.glenoid, 17, 0, -13), {0, 0, -23 * scale}, 15);
        cuff("teres_minor", offset(g.inferior, 30, 56, -15), offset(g.glenoid, 12, -4, -18), {0, 0, -20 * scale}, 7);
        cuff("subscapularis", offset(g.medial, 20,-44,30), offset(g.glenoid, 2,0,21), {0,0,19*scale}, 16);


        // Abdominal inscriptions narrow the same continuous sheath.
        const auto rectusTop = local("cartilage6", mid(.61, 37, 104));
        const auto pubis = local("hip_bone", offset(at("hip"), -68, -9, 61));
        auto sizeFor = [&](const std::string &name) {
            auto it = recipe.muscles.find(name + suffix);
            return scale * (it == recipe.muscles.end() ? 1. : it->second);
        };
        double rectus = sizeFor("rectus");
        parts.push_back(loft("rectus" + suffix, Tissue::muscle, rectusTop, pubis, 27 * rectus, 13 * rectus,
                             {{.035, .65, .45},
                              {.13, 1, 1},
                              {.23, .91, .58},
                              {.33, .98, 1},
                              {.43, .88, .56},
                              {.54, .94, 1},
                              {.65, .82, .55},
                              {.76, .86, .94},
                              {.9, .65, .63},
                              {.98, .4, .25}},
                             {0, 0, 14 * scale}));
        for (int i = 0; i < 3; ++i)
        {
            double t = std::array{.23, .43, .65}[i];
            auto c = offset(insertion(rectusTop, pubis, t), 0, 0, 56 * t * (1 - t) + 7);
            cord("rectus_inscription" + std::to_string(i + 1), offset(c, -19, 1, 0), offset(c, 19, -1, 0), 2);
        }
        muscle("oblique", local("rib8", mid(.56, 114, 48)), mid(.035, 68, 73), 33, 12);
        muscle("internal_oblique", crest(104, 28), mid(.43, 55, 74), 28, 10);
        muscle("transversus_abdominis", mid(.26, 103, -14), mid(.26, 42, 74), 46, 9);
        muscle("quadratus_lumborum", crest(79, -47), local("rib12", mid(.37, 79, -48)), 19, 12);
        muscle("longissimus", crest(35, -75), offset(spine(2), 25, 0, -9), 16, 16);
        muscle("iliocostalis", crest(63, -69), local("rib4", offset(spine(4), 68, -20, 0)), 13, 13);
        muscle("spinalis", offset(pos("lumbar"), 10, 0, -75), offset(spine(3), 10, 0, -10), 7, 10);
        auto mastoid = surface("skull", offset(skull, 65, 36, -19));
        muscle("sternocleidomastoid", clav(.18), mastoid, 12, 9);
        muscle("scalene_anterior", offset(pos("neck"), 17, 48, 5), local("rib1", offset(pos("neck"), 60, -75, 13)), 8,
               6);
        muscle("scalene_middle", offset(pos("neck"), 21, 72, -7), local("rib1", offset(pos("neck"), 65, -70, -18)), 9,
               7);
        muscle("scalene_posterior", offset(pos("neck"), 19, 29, -12), local("rib2", offset(pos("neck"), 72, -84, -22)),
               8, 5);
        muscle("splenius_capitis", offset(spine(3), 8, 0, -3), mastoid, 13, 10);
        muscle("longus_colli", offset(upper, 10, 0, 13), offset(skull, 9, -23, 12), 7, 6);

        const auto join = s.attachment("elbow" + suffix, .86, 0, 27 * scale);
        const auto extensor = offset(arm.elbow, 0, 37, -24);
        const auto flexor = offset(arm.elbow, -6, 21, 13);
        const auto axis = unit(sub(arm.elbow, g.glenoid));
        const auto outward = unit(cross({0, 0, left ? 1. : -1.}, axis));
        const auto anterior = cross(axis, left ? outward : sub({}, outward));
        for (auto h : detail::arm_profiles(g.glenoid, arm.elbow, g.coracoid, offset(g.glenoid, 0, -18, 0), outward,
                                           anterior, scale))
        {
            std::string key = h.name;
            // The proximal long-head tendon starts on the superior glenoid rim.
            if (key == "biceps_long")
                h.origin = local("glenoid", offset(g.glenoid, -16, 24, 5));
            bool back = key.starts_with("triceps");
            bool shortHead = key == "biceps_short";
            std::string group = back ? "triceps" + suffix : shortHead ? "arm_flexor" + suffix : "";
            auto gain = recipe.muscles.find(key + suffix);
            if (gain == recipe.muscles.end() && !group.empty())
                gain = recipe.muscles.find(group);
            double size = scale * (gain == recipe.muscles.end() ? 1. : gain->second);
            if (shortHead)
                size *= 1 + .65 * control.muscle_mm / (16 * scale);
            auto end = back                        ? extensor
                       : key == "brachialis"       ? flexor
                       : key == "coracobrachialis" ? hum(h.to, -12, 4)
                                                   : join;
            double angle = h.angle * std::numbers::pi / 180;
            auto radial = add({}, outward, std::cos(angle));
            radial = add(radial, anterior, std::sin(angle));
            auto centre = add(add(g.glenoid, sub(arm.elbow, g.glenoid), std::lerp(h.from, h.to, h.peak)), radial,
                              h.radius * scale);
            auto bend = sub(centre, add(h.origin, sub(end, h.origin), h.peak));
            bend = add({}, bend, 1 / (4 * h.peak * (1 - h.peak)));
            parts.push_back(loft(key + suffix, Tissue::muscle, h.origin, end, h.span * size, h.depth * size,
                                 {{.04, .16, .14},
                                  {.35 * h.peak, .64, .6},
                                  {.76 * h.peak, .92, .9},
                                  {h.peak, 1, 1},
                                  {std::lerp(h.peak, 1., .56), .68, .62},
                                  {.97, .16, .14}},
                                 bend));
            if (key == "biceps_long")
            {
                // Route the proximal tendon anterior to the head before it
                // enters the groove. Translate whole rings, never the poles.
                auto &v = parts.back().xyz;
                for (int ring = 0; ring < 2; ++ring)
                {
                    auto target = ring ? offset(ab(.16, 0), 5, 0, 32) : offset(g.glenoid, -9, 8, 25);
                    PointMm centre{};
                    for (int i = 3 + 72 * ring; i < 75 + 72 * ring; i += 3)
                        centre = add(centre, {v[i], v[i + 1], v[i + 2]}, 1000. / 24);
                    shiftSection(parts.back(), ring, sub(target, centre), unit(sub(end, h.origin)));
                }
                shiftSection(parts.back(), 2, offset({}, .35, .2, .9), unit(sub(end, h.origin)));
            }
            parts.back().group = group;
        }
        cord("triceps_tendon", extensor, local("ulna", offset(arm.elbow, -10, 5, -12)), 6);
        cord("brachialis_tendon", flexor, local("ulna", offset(arm.elbow, -9, -21, 6)), 4);
        muscle("forearm_flexor", fa(.04, 16), fa(.94, 15), 26, 17);
        muscle("forearm_extensor", fa(.08, -17), fa(.91, -12), 25, 17);
        // Hip rotators, thigh compartments and lower-leg insertions.
        const auto &femur = detail::femur_table();
        auto onFemur = [&](std::string_view name) {
            const auto &anchor = femur.anchor(name);
            const auto &xyz = parts[femurIndex].xyz;
            PointMm p{};
            // Use template order even on the right, where triangle winding is reversed.
            for (int i = 0; i < 3; ++i)
            {
                int k = 3 * femur.mesh.faces[anchor.face][i];
                p = add(p, {xyz[k], xyz[k + 1], xyz[k + 2]}, 1000 * anchor.weight[i]);
            }
            return p;
        };
        muscle("gluteus", crest(45, -77), onFemur("gluteus"), 57, 37);
        muscle("gluteus_medius", crest(109, -24), onFemur("gluteus_medius"), 34, 23);
        muscle("gluteus_minimus", crest(106, 13), onFemur("gluteus_minimus"), 22, 14);
        muscle("piriformis", offset(pelvis, 22, -26, -57), onFemur("piriformis"), 13, 10);
        muscle("obturator_internus", offset(pelvis, 42, -65, -14), onFemur("obturator_internus"), 11, 9);
        muscle("quadratus_femoris", offset(pelvis, 53, -85, -43), onFemur("quadratus_femoris"), 12, 8);
        muscle("psoas_major", offset(pos("lumbar"), 25, 21, 2), onFemur("psoas_major"), 17, 14);
        muscle("iliacus", crest(102, 33), onFemur("iliacus"), 23, 13);
        auto tract = offset(thigh(.27, 8), 49, 0, 0);
        muscle("tensor_fasciae_latae", crest(119, 37), tract, 16, 14);
        cord("iliotibial_tract", tract, offset(knee, 34, -17, 3), 9);
        muscle("sartorius", crest(109, 48), offset(knee, -33, -38, 13), 10, 8);
        muscle("quadriceps", offset(pelvis, 109, 25, 48), path.front(), 25, 21);
        muscle("vastus_intermedius", onFemur("vastus_intermedius"), offset(path.front(), 0, 0, -12), 24, 13);
        muscle("vastus_lateralis", onFemur("vastus_lateralis"), offset(cap, 12, 19, 0), 31, 30);
        muscle("vastus_medialis", onFemur("vastus_medialis"), offset(cap, -13, 16, 0), 24, 26);
        auto ischium = local("hip_bone", offset(at("hip"), -31, -52, -32));
        auto fibHead = local("fibula", offset(knee, 32, -23, -14));
        muscle("hamstrings", ischium, fibHead, 26, 24);
        muscle("biceps_femoris_short", onFemur("biceps_femoris_short"), fibHead, 16, 15);
        muscle("semitendinosus", ischium, offset(knee, -27, -43, 5), 15, 15);
        muscle("semimembranosus", offset(ischium, 5, 0, 6), offset(knee, -22, -15, -19), 20, 18);
        muscle("adductors", ischium, onFemur("adductors"), 25, 23);
        muscle("adductor_longus", pubis, onFemur("adductor_longus"), 19, 15);
        muscle("adductor_brevis", offset(pubis, 4, -12, -10), onFemur("adductor_brevis"), 15, 11);
        muscle("gracilis", offset(pubis, -5, -11, -20), offset(knee, -36, -34, 9), 10, 9);
        auto achilles = s.attachment("ankle" + suffix, .79, 0, -32 * scale);
        muscle("gastrocnemius", onFemur("gastrocnemius"), achilles, 21, 23);
        muscle("gastrocnemius_lateral", onFemur("gastrocnemius_lateral"), achilles, 18, 21);
        muscle("tibialis", calf(.06, 30), calf(.95, 19), 18, 14);
        muscle("tibialis_posterior", calf(.16, -15), offset(ankle, -15, 28, -9), 12, 10);
        muscle("soleus", calf(.16, -19), achilles, 27, 12);
        muscle("fibularis_longus", fibHead, offset(ankle, 24, 40, -8), 12, 11);
        muscle("fibularis_brevis", offset(calf(.45, 0), 20, 0, 0), offset(ankle, 23, 13, -4), 9, 9);
        muscle("flexor_hallucis_longus", offset(calf(.28, -14), 12, 0, 0), offset(ankle, -5, 32, -19), 10, 9);
        muscle("flexor_digitorum_longus", offset(calf(.22, -13), -11, 0, 0), offset(ankle, -18, 27, -11), 9, 8);
        muscle("extensor_digitorum_longus", offset(calf(.09, 12), 20, 0, 0), offset(ankle, 12, 31, 16), 10, 9);

        // Separate pronation and wrist support from the two forearm envelopes.
        muscle("pronator_teres", offset(arm.elbow, -17, 6, 12), offset(fa(.52, 6), 12, 0, 0), 11, 8);
        muscle("supinator", offset(arm.elbow, 18, 0, -12), offset(fa(.3, 3), 10, 0, 0), 12, 8);
        muscle("brachioradialis", offset(ab(.82, 0), 17, 0, 1), offset(arm.wrist, 13, 13, 5), 13, 10);
        muscle("pronator_quadratus", offset(arm.wrist, -12, 29, 8), offset(arm.wrist, 12, 23, 9), 10, 4);
        // These small structures sit under the authored hand, sole and facial
        // contours. Their neutral thickness is already in the exterior cage.
        size_t fineStart = parts.size();
        int side = left ? 1 : -1;
        detail::HandFrame hand{arm.wrist, at("hand"), side, scale, recipe.hand};
        auto palm = [&](double t, double depth, double width) { return hand.place(t, -side * depth, width); };
        // Two carpal rows. The pisiform sits on the palmar side of the triquetrum.
        auto compact = [&](std::string key, PointMm a, PointMm b, double r, double depth) {
            parts.push_back(loft(key + suffix, Tissue::bone, a, b, r * scale, depth * scale,
                                 {{.055, .68, .65}, {.24, 1, 1}, {.62, .96, .93}, {.92, .76, .75}}));
        };
        auto carpal = [&](const char *key, double t, double depth, double width, double r) {
            compact(key, palm(t - .055, depth, width), palm(t + .055, depth, width), r, r);
        };
        carpal("scaphoid", .058, 0, 17, 9);
        carpal("lunate", .058, 0, 0, 9);
        carpal("triquetrum", .058, 0, -16, 8);
        carpal("pisiform", .07, 10, -17, 5);
        compact("trapezium", palm(.11, 1, 24), hand.digit(4, 0), 8, 9);
        carpal("trapezoid", .16, 0, 11, 7);
        carpal("capitate", .16, 0, -3, 8);
        carpal("hamate", .16, 0, -19, 9);
        for (int k = 0; k < 5; ++k)
        {
            std::string id = std::string(hand.names[k]) + suffix;
            auto joint = [&](double t) { return hand.digit(k, t); };
            // Thumb CMC, MCP and IP coincide with the three rig pivots.
            double r = (k == 4 ? 6. : k == 0 ? 4.5 : 5.3) * recipe.hand.thickness;
            bone("metacarpal_" + id, k == 4 ? joint(0) : palm(.21, 0, (k - 1.5) * 13),
                 joint(k == 4 ? .46 : 0), r * 1.12);
            bone("finger_proximal_" + id, joint(k == 4 ? .46 : 0), joint(k == 4 ? .73 : .46), r);
            if (k != 4)
                bone("finger_middle_" + id, joint(.46), joint(.73), r * .86);
            bone("finger_distal_" + id, joint(.73), joint(.96), r * .76);
        }
        muscle("abductor_pollicis_brevis", palm(.10, 7, 16), hand.digit(4, .36), 10, 7);
        muscle("opponens_pollicis", palm(.11, 4, 11), hand.digit(4, .18), 8, 6);
        muscle("adductor_pollicis", palm(.37, 6, 1), hand.digit(4, .39), 9, 6);
        muscle("abductor_digiti_minimi_hand", palm(.08, 7, -19), hand.digit(0, .03), 7, 6);
        muscle("opponens_digiti_minimi", palm(.12, 3, -12), palm(.51, 5, -28), 6, 5);
        for (int k = 0; k < 5; ++k)
        {
            std::string digit = hand.names[k];
            auto root = hand.digit(k, 0);
            auto base = palm(.04, 4, k == 4 ? 19 : (k - 1.5) * 11);
            cord("flexor_" + digit, base, hand.digit(k, .04, -side * 3), 1.6);
            cord("flexor_distal_" + digit, hand.digit(k, .04, -side * 3), hand.digit(k, .88, -side * 3), 1.35);
            cord("extensor_" + digit, palm(.04, -6, k == 4 ? 18 : (k - 1.5) * 11), hand.digit(k, .04, side * 4), 1.45);
            cord("extensor_distal_" + digit, hand.digit(k, .04, side * 4), hand.digit(k, .88, side * 4), 1.15);
            if (k < 4)
            {
                muscle("lumbrical_" + digit, palm(.21, 8, (k - 1.5) * 15), hand.digit(k, .09, -side * 4, 4), 3.7, 3.1);
                muscle("dorsal_interosseous_" + digit, palm(.14, -3, (k - 1.5) * 14), offset(root, 3, 2, 6), 4.5, 5);
            }
        }
        const detail::FootFrame foot(recipe.foot);
        auto sole = [&](double x, double y, double z) {
            return PointMm{ankle.x + side * x * scale * foot.breadth(z), scale * y, scale * foot.forward(z)};
        };
        auto toe = [&](int k, double t, double lift = 0) {
            double x = .5 * (foot.bounds[k] + foot.bounds[k + 1]);
            return sole(x * (1 + .012 * t), foot.heights[k] + 1 + t * t + lift, foot.base(x) + foot.lengths[k] * t);
        };
        compact("talus", ankle, sole(-3, 53, 30), 21, 23);
        compact("calcaneus", sole(0, 32, -45), sole(6, 40, 35), 18, 23);
        bone("navicular" + suffix, sole(-4, 56, 30), sole(-15, 47, 60), 16, .81);
        bone("cuboid" + suffix, sole(17, 37, 31), sole(25, 26, 77), 15);
        constexpr const char *wedge[] = {"medial", "intermediate", "lateral"};
        for (int k = 0; k < 5; ++k)
        {
            double x = (foot.bounds[k] + foot.bounds[k + 1]) * .5;
            auto base = sole(x * .78, 40 - 4 * k, 84 - 4 * k);
            if (k < 3)
                bone("cuneiform_" + std::string(wedge[k]) + suffix, sole(-22 + 13 * k, 46 - 4 * k, 55),
                     base, k == 0 ? 11 : 8);
            auto id = std::to_string(k + 1) + suffix;
            bone("metatarsal_" + id, base, toe(k, 0), k == 0 ? 9 : 6);
            constexpr const char *segment[] = {"proximal", "middle", "distal"};
            for (int j = 0; j < foot.segments(k); ++j)
            {
                bool last = j + 1 == foot.segments(k);
                bone("toe_" + std::string(segment[last ? 2 : j]) + "_" + id, toe(k, foot.pivot(k, j)),
                     toe(k, last ? .94 : foot.pivot(k, j + 1)), foot.heights[k] * (.49 - .06 * j));
            }
        }
        muscle("abductor_hallucis", heel, toe(0, 0, -3), 10, 9);
        muscle("flexor_digitorum_brevis", heel, sole(5, 14, 126), 9, 15);
        muscle("quadratus_plantae", offset(heel, 6, 5, 6), sole(8, 23, 91), 9, 12);
        muscle("abductor_digiti_minimi_foot", offset(heel, 10, 0, 4), toe(4, 0, -2), 7, 6);
        muscle("flexor_hallucis_brevis", sole(-12, 32, 76), toe(0, .08, -2), 8, 8);
        muscle("adductor_hallucis", sole(22, 26, 93), toe(0, .06, 0), 7, 6);
        muscle("extensor_digitorum_brevis", sole(14, 48, 16), sole(7, 31, 135), 7, 17);
        for (int k = 0; k < 5; k++)
        {
            std::string id = std::to_string(k + 1);
            cord("toe_flexor" + id, sole((k - 2) * 5, 18, 60), toe(k, .86, -4), 1.7);
            cord("toe_extensor" + id, sole((k - 2) * 6, 49, 54), toe(k, .82, 4), 1.4);
            if (k)
                muscle("plantar_lumbrical" + id, sole((k - 2) * 11, 19, 84), toe(k, .06, -2), 4, 4);
        }
        // Paired facial arcs share endpoints at the canthi and lip corners.
        auto face = [&](double x, double y, double z) { return offset(skull, x, y, z); };
        auto jaw = surface("mandible", face(48, 18 - 10 * recipe.face.jaw_open, 22));
        auto corner = face(25 * recipe.face.mouth_width, 43 - 6 * recipe.face.jaw_open, 81);
        muscle("masseter", surface("zygomatic" + suffix, face(65, 81, 42)), jaw, 14, 10);
        muscle("temporalis", face(68, 145, 13), face(55, 49, 41), 19, 9);
        muscle("buccinator", face(52, 63, 38), corner, 9, 4);
        muscle("zygomaticus_major", face(53, 83, 64), corner, 5, 4);
        muscle("zygomaticus_minor", face(45, 88, 75), face(15, 53, 85), 4, 3);
        muscle("levator_labii", face(20, 84, 90), face(14, 54, 87), 4, 3);
        muscle("depressor_anguli_oris", face(30, 15, 61), corner, 6, 4);
        muscle("mentalis", face(9, 28, 77), face(10, 12, 65), 6, 5);
        muscle("frontalis", face(30, 125, 84), face(33, 166, 64), 19, 4);
        muscle("corrugator", face(9, 118, 92), face(33, 126, 81), 4, 3);
        auto arc = [&](std::string name, PointMm a, PointMm b, double rise, double forward, double radius) {
            double r = sizeFor(name) * radius;
            parts.push_back(loft(name + suffix, Tissue::muscle, a, b, r, .76 * r,
                                 {{.025, .42, .42},
                                  {.17, .88, .88},
                                  {.36, 1, 1},
                                  {.5, 1, 1},
                                  {.64, 1, 1},
                                  {.83, .88, .88},
                                  {.975, .42, .42}},
                                 {0, rise * scale, forward * scale}));
        };
        double eye = 31 * recipe.face.eye_spacing, span = 19 * recipe.face.eye_width;
        auto innerEye = face(eye - span, 105, 91), outerEye = face(eye + span, 105, 68);
        arc("orbicularis_oculi_upper", innerEye, outerEye, 12, 7, 4);
        arc("orbicularis_oculi_lower", innerEye, outerEye, -11, 7, 4);
        arc("orbicularis_oris_upper", face(0, 51, 88), corner, 2, 3, 4);
        arc("orbicularis_oris_lower", face(0, 39 - 10 * recipe.face.jaw_open, 88), corner, -3, 3, 4);
        for (size_t i = fineStart; i < parts.size(); ++i)
            parts[i].embedded = true;
        double thickness = 3 * scale + control.tendon_mm;
        // Intersect the anterior radius at the authored insertion height.
        // A fixed depth placed the distal pole inside the shaft.
        auto insertionSite = offset(arm.insertion, 11, 0, 3);
        for (const auto &part : parts)
            if (part.name == "radius" + suffix)
            {
                auto vertex = [&](unsigned i) {
                    return PointMm{1000. * part.xyz[3 * i], 1000. * part.xyz[3 * i + 1], 1000. * part.xyz[3 * i + 2]};
                };
                for (auto tri : part.triangles)
                {
                    auto a = vertex(tri[0]);
                    auto u = sub(vertex(tri[1]), a), v = sub(vertex(tri[2]), a), q = sub(insertionSite, a);
                    double det = cross(u, v).z;
                    if (std::abs(det) < 1e-10)
                        continue;
                    double s0 = cross(q, v).z / det, s1 = cross(u, q).z / det;
                    if (s0 >= 0 && s1 >= 0 && s0 + s1 <= 1)
                        insertionSite.z = std::max(insertionSite.z, a.z + s0 * u.z + s1 * v.z);
                }
            }
        parts.push_back(
            loft("elbow_tendon" + suffix, Tissue::tendon, join, insertionSite, thickness, thickness * .75,
                 {{.03, 1, 1}, {.32, .86, .86, -6 * scale}, {.6, .8, .8, -8 * scale}, {.92, .95, .85, -4 * scale}}));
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
