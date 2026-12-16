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
    check(names.contains("skull") && names.contains("pelvis") && names.contains("ribcage"));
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
