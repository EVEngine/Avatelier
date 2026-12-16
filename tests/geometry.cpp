#include "avatelier/geometry.hpp"
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
using namespace avatelier;
void check(bool ok)
{
    if (!ok)
        throw std::runtime_error("geometry invariant failed");
}
void verify(const AnatomyPart &p)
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
        check(area2 > 1e-22);
    }
    check(volume > 0 && std::isfinite(volume));
    for (auto [edge, count] : edges)
        check(count == 1 && edges.at({edge.second, edge.first}) == 1);
}
int main()
{
    auto neutral = anatomy_geometry({});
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
                check(std::hypot(path[j].y - knee.y, path[j].z - knee.z) >= 38.999);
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
    for (auto key : {"ilium", "iliac_crest", "ischium", "pubis", "inferior_ramus", "acetabulum", "scapula", "glenoid",
                     "scapular_spine", "acromion", "coracoid"})
        for (auto tag : {".L", ".R"})
            check(names.contains(std::string(key) + tag));
    // The iliac fossa should bow away from a flat plate. Sample opposed
    // points on the broadest 16-vertex section on each side.
    for (auto tag : {".L", ".R"})
    {
        auto &wing = part(std::string("ilium") + tag).xyz;
        auto x = [&](unsigned j) { return wing.at(3 * (1 + 4 * 16 + j)); };
        check(std::abs((x(4) + x(12) - x(0) - x(8)) * .5) > .012);
        auto &blade = part(std::string("scapula") + tag).xyz;
        check(blade.back() < -.06);
        auto &rib = part(std::string("rib7") + tag).xyz;
        check(rib[1] - rib[rib.size() - 2] > .06);
    }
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
    check(bundles == 42);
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
        check((muscle.at(i).xyz != neutral[i].xyz) == (p.name == "arm_flexor.L"));
        check((tendon.at(i).xyz != muscle.at(i).xyz) == (p.name == "elbow_tendon.L"));
        check(p.name == neutral[i].name && p.triangles == neutral[i].triangles);
        verify(p);
        if (p.name == "humerus.L")
            check(std::abs(1000 * p.xyz[p.xyz.size() - 2] - body.left.elbow.y) < .001);
        if (p.name == "elbow_tendon.L")
            check(std::abs(1000 * p.xyz[p.xyz.size() - 2] - body.left.insertion.y) < .001);
        if (p.name == "femur.L")
            check(std::abs(1000 * p.xyz[p.xyz.size() - 2] - body.skeleton.at("knee.L").world_mm.y) < .001);
    }
}
