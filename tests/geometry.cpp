#include "avatelier/body/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <source_location>
#include <map>
#include <set>
#include <stdexcept>
#include <string_view>
#include <tuple>
using namespace avatelier;
void check(bool ok, std::source_location where = std::source_location::current())
{
    if (!ok)
    {
        std::fprintf(stderr, "geometry invariant failed at line %u\n", unsigned(where.line()));
        throw std::runtime_error("geometry invariant failed");
    }
}
void verify(const AnatomyPart &p, double minAreaSquared = 1e-22)
{
    std::map<std::pair<unsigned, unsigned>, int> edges;
    double volume = 0;
    for (auto t : p.triangles)
    {
        for (int i = 0; i < 3; i++)
        {
            auto a = t[i], b = t[(i + 1) % 3];
            check(a < p.xyz.size() / 3 && a != b);
            ++edges[{a, b}];
        }
        auto at = [&](int i, int j) { return double(p.xyz[3 * t[i] + j]); };
        double area2 = 0;
        for (int j = 0; j < 3; j++)
        {
            int k = (j + 1) % 3, l = (j + 2) % 3;
            double cross =
                (at(1, k) - at(0, k)) * (at(2, l) - at(0, l)) - (at(1, l) - at(0, l)) * (at(2, k) - at(0, k));
            area2 += cross * cross;
            volume += at(0, j) * cross;
        }
        check(area2 > minAreaSquared);
    }
    check(volume > 0 && std::isfinite(volume));
    for (auto [edge, count] : edges)
        check(count == 1 && edges.at({edge.second, edge.first}) == 1);
}
int main() try
{
    for (double length : {1., .85, 1.15})
    {
        BodyRecipe recipe;
        recipe.legs = {length, 2 - length};
        recipe.hand.length = recipe.foot.length = std::clamp(length, .9, 1.1);
        auto contact = anatomy_geometry(recipe);
        std::map<std::string, const AnatomyPart *> proxies;
        for (const auto &p : contact)
            proxies.emplace(p.name, &p);
        std::set<std::string> bones;
        for (const auto &p : display_anatomy_geometry(recipe))
        {
            if (p.tissue == Tissue::bone)
            {
                check(bones.insert(p.name).second);
                verify(p, 0); // Ossicles include sub-millimetre triangles.
            }
            else
            {
                const auto &original = *proxies.at(p.name);
                check(p.xyz == original.xyz && p.triangles == original.triangles);
            }
        }
        check(bones.size() == 228 && bones.contains("stapes.R") && bones.contains("malleus.L"));
        check(!bones.contains("acromion.L") && proxies.contains("acromion.L"));
        check(!proxies.contains("stapes.R") && bones.contains("T12") && bones.contains("coccyx"));
    }
    auto neutral = anatomy_geometry({});
    // Regression windows for the four reference exports (mm), not biological limits.
    auto dimensions = [](double height, double shoulder, double chest, double waist, double hip,
                         double width, double depth, double length, double pelvis) {
        BodyRecipe recipe;
        auto &d = recipe.dimensions;
        d.height_mm = height;
        d.shoulder_mm = shoulder;
        d.chest_mm = chest;
        d.waist_mm = waist;
        d.hip_mm = hip;
        auto parts = anatomy_geometry(recipe);
        auto extent = [&](std::string_view prefix, size_t axis) {
            double lo = 10, hi = -10;
            for (const auto &part : parts)
                if (part.tissue == Tissue::bone && part.name.starts_with(prefix))
                    for (size_t i = axis; i < part.xyz.size(); i += 3)
                    {
                        lo = std::min(lo, double(part.xyz[i]));
                        hi = std::max(hi, double(part.xyz[i]));
                    }
            return (hi - lo) * 1000;
        };
        check(std::abs(extent("rib", 0) - width) < 1);
        check(std::abs(extent("rib", 2) - depth) < 1);
        check(std::abs(extent("rib", 1) - length) < 1);
        check(std::abs(extent("hip_bone.", 0) - pelvis) < 1);
        for (auto &part : parts)
            if (part.name.starts_with("scapular_spine"))
                verify(part);
    };
    dimensions(1550, 360, 810, 635, 855, 238, 161, 308, 228);
    dimensions(1750, 420, 960, 800, 980, 272, 183, 348, 259);
    dimensions(1880, 500, 1130, 860, 1020, 308, 202, 373, 285);
    dimensions(1660, 440, 1090, 1030, 1180, 272, 178, 330, 251);
    BodyRecipe broad;
    broad.dimensions.hip_mm = 1100;
    broad.dimensions.chest_mm = 1060;
    auto other = anatomy_geometry(broad);
    for (size_t i = 0; i < neutral.size(); i++)
        if (neutral[i].tissue == Tissue::bone)
            check(neutral[i].xyz == other[i].xyz);
    auto rig = evaluate_body({}).skeleton;
    for (auto side : {Side::left, Side::right})
    {
        for (double bend : {0., 45., 90., 120.})
        {
            auto path = knee_path(rig, side, bend);
            auto knee = rig.at(side == Side::left ? "knee.L" : "knee.R").world_mm;
            for (size_t j = 1; j + 1 < path.size(); j++)
                check(std::hypot(path[j].y - knee.y - 20, path[j].z - knee.z + 6) >= 44.999 - 12 * std::pow(bend / 120., 2));
            check(path.back().y < knee.y || bend > 90);
        }
        auto rest = shoulder_frame(rig, side);
        auto length = [](PointMm a, PointMm b) { return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z); };
        for (double angle : {30., 90., 150.})
        {
            auto g = shoulder_frame(rig, side, angle);
            check(g.glenoid.y > rest.glenoid.y);
            check(std::abs(length(g.sternum, g.acromion) - length(rest.sternum, rest.acromion)) < 1e-6);
            check(std::abs(length(g.glenoid, g.inferior) - length(rest.glenoid, rest.inferior)) < 1e-6);
        }
    }
    std::set<std::string> names;
    for (auto &p : neutral)
    {
        check(names.insert(p.name).second);
        verify(p);
    }
    check(names.contains("skull") && names.contains("sacrum") && names.contains("sternum"));
    auto part = [&](std::string key) -> const AnatomyPart & {
        for (auto &p : neutral)
            if (p.name == key)
                return p;
        throw std::runtime_error("missing " + key);
    };
    for (auto name : {"mandible", "hyoid", "coccyx", "frontal", "sphenoid", "ethmoid", "parietal.L",
                      "parietal.R", "maxilla.L", "maxilla.R", "upper_teeth", "lower_teeth"})
        check(part(name).tissue == Tissue::bone);
    {
        BodyRecipe opened;
        opened.face.jaw_open = 1;
        auto posed = anatomy_geometry(opened);
        check(posed.size() == neutral.size());
        for (size_t i = 0; i < neutral.size(); ++i)
        {
            const auto &a = neutral[i], &b = posed[i];
            if (a.tissue != Tissue::bone)
                continue;
            check(a.name == b.name && a.triangles == b.triangles);
            if (a.name != "mandible" && a.name != "lower_teeth")
            {
                check(a.xyz == b.xyz);
                continue;
            }
            verify(b);
            for (size_t j = 0; j < a.xyz.size(); j += 3)
            {
                double y = a.xyz[j + 1] - 1.614, z = a.xyz[j + 2] - .013;
                double angle = 14 * std::acos(-1.) / 180;
                check(a.xyz[j] == b.xyz[j]);
                check(std::abs(b.xyz[j + 1] - (1.614 + y * std::cos(angle) - z * std::sin(angle))) < 1e-6);
                check(std::abs(b.xyz[j + 2] - (.013 + y * std::sin(angle) + z * std::cos(angle))) < 1e-6);
            }
        }
        const auto &base = part("skull").xyz;
        const auto &atlas = part("C1").xyz;
        double gap = 1;
        for (size_t i = 0; i < base.size(); i += 3)
            for (size_t j = 0; j < atlas.size(); j += 3)
                gap = std::min(gap, double(std::hypot(base[i] - atlas[j], base[i+1] - atlas[j+1],
                                                      base[i+2] - atlas[j+2])));
        check(gap < .004);
    }
    for (int i = 1; i <= 7; ++i)
    {
        check(part("C" + std::to_string(i)).tissue == Tissue::bone);
        if (i <= 5)
            check(part("L" + std::to_string(i)).tissue == Tissue::bone);
    }
    BodyRecipe articulated;
    articulated.finger_joints = articulated.toe_joints = true;
    auto joints = evaluate_body(articulated).skeleton;
    for (std::string side : {".L", ".R"})
    {
        auto pivot = [&](std::string key, std::string joint) {
            const auto &b = part(key + side);
            auto p = joints.at(joint + side).world_mm;
            check(b.tissue == Tissue::bone);
            check(std::hypot(1000 * b.xyz[0] - p.x, 1000 * b.xyz[1] - p.y, 1000 * b.xyz[2] - p.z) < .001);
        };
        for (auto key : {"scaphoid", "lunate", "triquetrum", "pisiform", "trapezium", "trapezoid", "capitate",
                         "hamate", "talus", "calcaneus", "navicular", "cuboid", "cuneiform_medial",
                         "cuneiform_intermediate", "cuneiform_lateral"})
            check(part(key + side).tissue == Tissue::bone);
        for (std::string digit : {"little", "ring", "middle", "index", "thumb"})
        {
            bool thumb = digit == "thumb";
            check(part("metacarpal_" + digit + side).tissue == Tissue::bone);
            pivot((thumb ? "metacarpal_" : "finger_proximal_") + digit, digit + "1");
            pivot((thumb ? "finger_proximal_" : "finger_middle_") + digit, digit + "2");
            pivot("finger_distal_" + digit, digit + "3");
            check(names.contains("finger_middle_" + digit + side) == !thumb);
        }
        for (int i = 1; i <= 5; ++i)
        {
            auto id = std::to_string(i);
            check(part("metatarsal_" + id + side).tissue == Tissue::bone);
            pivot("toe_proximal_" + id, "toe" + id + "_1");
            if (i > 1)
                pivot("toe_middle_" + id, "toe" + id + "_2");
            pivot("toe_distal_" + id, "toe" + id + (i == 1 ? "_2" : "_3"));
            check(names.contains("toe_middle_" + id + side) == (i > 1));
        }
    }
    for (int i = 1; i <= 12; ++i)
    {
        auto id = std::to_string(i);
        check(names.contains("T" + id));
        auto &l = part("rib" + id + ".L").xyz;
        auto &r = part("rib" + id + ".R").xyz;
        check(std::abs(l[0] + r[0]) < 1e-6 && l[1] == r[1] && l[2] == r[2]);
        if (i > 1)
            check(l[1] < part("rib" + std::to_string(i - 1) + ".L").xyz[1]);
        for (auto tag : {".L", ".R"})
        {
            auto &rib = part("rib" + id + tag).xyz;
            auto key = "cartilage" + id + tag;
            check(names.contains(key) == (i <= 10));
            if (i <= 10)
            {
                auto &cart = part(key).xyz;
                for (int k = 0; k < 3; k++)
                    check(cart[k] == rib[rib.size() - 3 + k]);
                if (i >= 8)
                {
                    auto &prior = part("cartilage" + std::to_string(i - 1) + tag).xyz;
                    // The middle section is centered at the next attachment.
                    for (int k = 0; k < 3; k++)
                        check(std::abs(cart[cart.size() - 3 + k] - (prior[51 + k] + prior[75 + k]) * .5) < 1e-6);
                }
            }
        }
    }
    for (auto key : {"hip_bone", "tibia", "fibula", "patella", "scapula", "glenoid",
                     "scapular_spine", "acromion", "coracoid"})
        for (auto tag : {".L", ".R"})
            check(names.contains(std::string(key) + tag));
    // Sample the wing above the socket on the connected innominate mesh.
    for (auto tag : {".L", ".R"})
    {
        const auto &wing = part(std::string("hip_bone") + tag).xyz;
        double inner = 1, outer = 0;
        for (size_t j = 0; j < wing.size(); j += 3)
            if (wing[j+1] > .98)
            {
                inner = std::min(inner, std::abs(double(wing[j])));
                outer = std::max(outer, std::abs(double(wing[j])));
            }
        check(outer - inner > .04);
        auto &blade = part(std::string("scapula") + tag).xyz;
        check(blade.back() < -.06);
        auto &rib = part(std::string("rib7") + tag).xyz;
        check(rib[1] - rib[rib.size() - 2] > .06);
    }
    // Integrate directed slice segments of each closed band in the XZ plane.
    // Sum bands on the left only, in mm^2. These guard generated geometry,
    // not population limits or clinical accuracy.
    auto section = [&](std::string group, int level) {
        const auto &bone = part("T" + std::to_string(level)).xyz;
        double y = 0;
        for (size_t i = 1; i < bone.size(); i += 3)
            y += bone[i];
        y /= bone.size() / 3;
        double area = 0;
        for (const auto &m : neutral)
        {
            if (m.group != group + ".L")
                continue;
            double twice = 0;
            for (auto tri : m.triangles)
            {
                double x[2]{}, z[2]{};
                for (int j = 0; j < 3; ++j)
                {
                    auto a = tri[j] * 3, b = tri[(j + 1) % 3] * 3;
                    double u = m.xyz[a + 1], v = m.xyz[b + 1];
                    if ((u > y) == (v > y))
                        continue;
                    double t = (y - u) / (v - u);
                    x[u > y] = (1 - t) * m.xyz[a] + t * m.xyz[b];
                    z[u > y] = (1 - t) * m.xyz[a + 2] + t * m.xyz[b + 2];
                }
                twice += x[0] * z[1] - x[1] * z[0];
            }
            area += std::abs(twice) * 500000;
        }
        return area;
    };
    for (auto [key, level, expected] : {std::tuple{"pectoralis", 5, 1403.}, {"pectoralis", 7, 1127.},
                                        {"latissimus", 8, 1324.}, {"latissimus", 11, 615.},
                                        {"trapezius", 5, 689.}, {"trapezius", 9, 207.}})
        check(std::abs(section(key, level) - expected) < 5);
    // Compare muscle thickness at equal distances from each attachment.
    for (auto side : {".L", ".R"})
    {
        auto thickness = [&](std::string name, unsigned quarter) {
            const auto &m = part(name + side);
            auto w = m.sheetColumns;
            check(w > 0);
            auto count = m.xyz.size() / 6;
            auto index = 3 * (((count / w - 1) * quarter / 4) * w + w / 2) + 2;
            return std::abs(m.xyz.at(index) - m.xyz.at(index + count * 3));
        };
        check(thickness("latissimus_iliac", 3) > 2 * thickness("latissimus_iliac", 1));
        check(thickness("pectoralis_sternal", 1) > thickness("pectoralis_sternal", 3));
        check(thickness("trapezius_upper", 2) > thickness("trapezius_lower", 2));
    }
    // Both ends must land on vertices of their own side's bones.
    for (auto side : {".L", ".R"})
    {
        auto attached = [&](std::string key, std::string origin, std::string insertion) {
            const auto &v = part(key + side).xyz;
            auto matches = [&](std::string bone, size_t index) {
                const auto &b = part(bone + side).xyz;
                for (size_t i = 0; i < b.size(); i += 3)
                    if (v[index] == b[i] && v[index + 1] == b[i + 1] && v[index + 2] == b[i + 2])
                        return true;
                return false;
            };
            check(matches(origin, 0) && matches(insertion, v.size() - 3));
        };
        for (auto cuff : {"supraspinatus", "infraspinatus", "teres_minor", "subscapularis"})
            attached(cuff, "scapula", "humeral_head");
        attached("teres_major", "scapula", "humerus");
        for (int i = 1; i <= 8; ++i)
        {
            auto rib = "rib" + std::to_string(i);
            attached("serratus_anterior_" + rib, rib, "scapula");
        }
    }
    BodyRecipe group;
    group.muscles = {{"pectoralis.L", 1.5}, {"pectoralis_costal.L", 1.}};
    auto expanded = anatomy_geometry(group);
    int bundles = 0;
    for (size_t i = 0; i < neutral.size(); ++i)
    {
        auto &p = neutral[i];
        if (p.group.empty())
            continue;
        ++bundles;
        const auto &v = expanded.at(i).xyz;
        check((p.xyz != v) == (p.group == "pectoralis.L" && p.name != "pectoralis_costal.L"));
        for (int k = 0; k < 3; k++)
        {
            check(p.xyz[k] == v[k]);
            check(p.xyz[p.xyz.size() - 3 + k] == v[v.size() - 3 + k]);
        }
        verify(expanded.at(i));
    }
    check(bundles == 42 + 2 * 4); // Shoulder bands, three triceps heads and the short biceps per side.
    // Each side of a closed band duplicates its neighbour's entire edge.
    // Check both faces under unequal gains and test projected orientation.
    auto verifySheets = [](const std::vector<AnatomyPart> &parts) {
        const AnatomyPart *prev = nullptr;
        int seams = 0, sheets = 0;
        for (auto &m : parts)
        {
            unsigned w = m.sheetColumns;
            if (!w)
                continue;
            sheets++;
            unsigned count = unsigned(m.xyz.size() / 6), rows = count / w;
            check(count % w == 0 && rows > 1);
            if (prev && m.group == prev->group)
            {
                ++seams;
                check(prev->xyz.size() == m.xyz.size());
                for (unsigned i = 0; i < 2 * rows; i++)
                    for (unsigned k = 0; k < 3; k++)
                        check(m.xyz[3 * i * w + k] == prev->xyz[3 * (i * w + w - 1) + k]);
            }
            for (auto tri : m.triangles)
            {
                if (tri[0] >= count || tri[1] >= count || tri[2] >= count)
                    continue;
                auto d = [&](int i, int j) { return m.xyz[3 * tri[i] + j] - m.xyz[3 * tri[0] + j]; };
                double z = d(1, 0) * d(2, 1) - d(2, 0) * d(1, 1);
                check(m.group.starts_with("pectoralis") ? z > 0 : z < 0);
            }
            prev = &m;
        }
        check(sheets == 18 && seams == 12);
    };
    verifySheets(neutral);
    verifySheets(expanded);
    for (double height : {1400., 1750., 2100.})
        for (double width : {320., 420., 540.})
            for (double leg : {.85, 1., 1.15})
            {
                BodyRecipe stress;
                stress.dimensions.height_mm = height;
                stress.dimensions.shoulder_mm = width;
                stress.legs = {leg, leg};
                stress.muscles = {{"trapezius.L", 1.6}, {"trapezius_middle.L", .5}, {"latissimus_iliac.R", 1.6}};
                stress.muscles["serratus_anterior.L"] = 1.6;
                stress.muscles["serratus_anterior_rib7.L"] = .5;
                stress.muscles["teres_major.R"] = 1.6;
                auto stressed = anatomy_geometry(stress);
                verifySheets(stressed);
                for (const auto &m : stressed)
                    if (m.group.starts_with("serratus_anterior") || m.group.starts_with("teres_major"))
                        verify(m);
            }
    BodyRecipe r;
    r.left.muscle_mm = 15;
    auto muscle = anatomy_geometry(r);
    r.left.tendon_mm = 5;
    auto tendon = anatomy_geometry(r);
    r.left.upper_scale = 1.2;
    r.legs = {1.1, 1.05};
    auto shaped = anatomy_geometry(r);
    auto body = evaluate_body(r);
    for (std::size_t i = 0; i < neutral.size(); ++i)
    {
        const auto &p = shaped.at(i);
        check((muscle.at(i).xyz != neutral[i].xyz) == (p.name == "biceps_short.L"));
        check((tendon.at(i).xyz != muscle.at(i).xyz) == (p.name == "elbow_tendon.L"));
        check(p.name == neutral[i].name && p.triangles == neutral[i].triangles);
        verify(p);
        if (p.name == "humerus.L")
            check(std::abs(1000 * p.xyz[p.xyz.size() - 2] - body.left.elbow.y) < .001);
        if (p.name == "elbow_tendon.L")
            check(std::abs(1000 * p.xyz[p.xyz.size() - 2] - body.left.insertion.y) < .001);
    }
    // The indexed femur has no cap vertex at the knee. Check both rigid
    // ends against actual joint displacements, including a moved knee.
    for (double factor : {.85, 1., 1.15})
    {
        BodyRecipe recipe;
        recipe.legs = {factor, 1.};
        auto fitted = anatomy_geometry(recipe);
        auto joints = evaluate_body(recipe).skeleton;
        for (std::string side : {".L", ".R"})
        {
            auto hip = joints.at("hip" + side).world_mm;
            auto knee = joints.at("knee" + side).world_mm;
            check(std::abs(hip.y - knee.y - 416.5 * factor) < .001);
            auto &base = part("femur" + side);
            size_t index = size_t(&base - neutral.data());
            const auto &bone = fitted.at(index);
            check(bone.name == base.name && bone.triangles == base.triangles);
            verify(bone);
            double low = 1e6;
            int upper = 0, lower = 0;
            for (size_t i = 0; i < bone.xyz.size(); i += 3)
            {
                double y = 1000. * base.xyz[i+1], actual = 1000. * bone.xyz[i+1];
                low = std::min(low, actual);
                check(base.xyz[i] == bone.xyz[i] && base.xyz[i+2] == bone.xyz[i+2]);
                if (y > 794)
                {
                    ++upper;
                    check(std::abs(actual - hip.y - (y - 883.75)) < .001);
                }
                if (y <= 883.75 - 327. - 12.33)
                {
                    ++lower;
                    check(std::abs(actual - knee.y - (y - 467.25)) < .001);
                }
            }
            check(upper > 100 && lower > 100 && std::abs(low - knee.y - 1.) < .02);
            double movedLow = 1e6;
            for (size_t i = 1; i < shaped[index].xyz.size(); i += 3)
                movedLow = std::min(movedLow, 1000. * shaped[index].xyz[i]);
            check(std::abs(movedLow - body.skeleton.at("knee" + side).world_mm.y - 1.) < .02);
        }
    }
}
catch (const std::exception &e)
{
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
}
