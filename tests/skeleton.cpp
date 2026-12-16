#include "avatelier/anatomy.hpp"
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
using namespace avatelier;
void check(bool ok)
{
    if (!ok)
        throw std::runtime_error("skeleton invariant failed");
}
void close(double a, double b)
{
    check(std::abs(a - b) < .001);
}
int main()
{
    auto base = evaluate_body({});
    for (double thigh : {.85, 1., 1.15})
        for (double shin : {.85, 1., 1.15})
        {
            BodyRecipe r;
            r.legs = {thigh, shin};
            r.left.upper_scale = 1.12;
            auto body = evaluate_body(r);
            const auto &s = body.skeleton;
            check(s.joints.size() == 25);
            std::set<std::string> names;
            for (int i = 0; i < int(s.joints.size()); i++)
            {
                const auto &j = s.joints[i];
                check(names.insert(j.name).second);
                check(i == 0 ? j.parent == -1 : j.parent >= 0 && j.parent < i);
                auto p = i ? s.joints[j.parent].world_mm : PointMm{};
                close(p.x + j.local_mm.x, j.world_mm.x);
                close(p.y + j.local_mm.y, j.world_mm.y);
                close(p.z + j.local_mm.z, j.world_mm.z);
            }
            auto y = [&](const char *name) { return s.at(name).world_mm.y; };
            close(y("crown"), 1750);
            close(y("ankle.L"), 1750 * .075);
            close(y("hip.L") - y("knee.L"), 1750 * .238 * thigh);
            close(y("knee.L") - y("ankle.L"), 1750 * .192 * shin);
            close(y("knee.L"), y("knee.R"));
            close(y("elbow.L"), body.left.elbow.y);
            close(y("wrist.L"), body.left.wrist.y);
            close(y("shoulder.L"), base.left.shoulder.y);
            close(body.mesh.xyz[body.mesh.left_leg.knee.front() * 3 + 1] * 1000, y("knee.L"));
            close(circumference_mm(body.mesh.xyz, body.mesh.waist), 800);
            check(body.mesh.triangles == base.mesh.triangles);
            double bottom = 1e6, top = -1e6;
            for (std::size_t i = 1; i < body.mesh.xyz.size(); i += 3)
            {
                double v = body.mesh.xyz[i] * 1000.;
                top = std::max(v, top);
                bottom = std::min(v, bottom);
            }
            close(bottom, 0);
            close(top, 1750);
            auto offset = s.attachment("elbow.L", .5, 3, 4);
            auto middle = s.attachment("elbow.L", .5);
            close(std::hypot(offset.x - middle.x, offset.y - middle.y, offset.z - middle.z), 5);
        }
    try
    {
        base.skeleton.attachment("pelvis", .5);
        return 1;
    }
    catch (const std::invalid_argument &)
    {
    }
    try
    {
        base.skeleton.at("missing");
        return 1;
    }
    catch (const std::out_of_range &)
    {
    }
    BodyRecipe bad;
    bad.legs.shin_scale = 1.16;
    try
    {
        evaluate_body(bad);
        return 1;
    }
    catch (const std::invalid_argument &)
    {
    }
}
