#include "avatelier/body/anatomy.hpp"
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
    for (auto recipe : {male_recipe(), female_recipe()})
    {
        for (auto age : {Age::toddler, Age::child, Age::teen, Age::adult, Age::senior})
        for (auto style : {Style::natural, Style::anime, Style::heroic, Style::chibi})
        {
            recipe.proportions.age = age;
            recipe.proportions.style = style;
            auto body = evaluate_body(recipe);
            const auto &rig = body.skeleton;
            check(rig.joints.size() == base.skeleton.joints.size());
            double last = 0;
            for (auto name : {"ankle.L", "knee.L", "hip.L", "lumbar", "upper_chest", "neck", "head", "crown"})
            {
                check(rig.at(name).world_mm.y > last);
                last = rig.at(name).world_mm.y;
            }
            close(body.left.wrist.y, rig.at("wrist.L").world_mm.y);
            for (auto side : {std::string(".L"), std::string(".R")})
            {
                auto y = [&](const char *name) { return rig.at(name + side).world_mm.y; };
                const auto &arm = side == ".L" ? recipe.left : recipe.right;
                double scale = (y("wrist") - y("hand")) / .089;
                close(y("shoulder") - y("elbow"), .175 * arm.upper_scale * scale);
                close(y("elbow") - y("wrist"), .136 * arm.forearm_scale * scale);
            }
            close(*std::max_element(body.mesh.xyz.begin(), body.mesh.xyz.end()) * 1000., last);
        }
    }
    BodyRecipe custom;
    custom.proportions = {Age::child, Style::anime, 5, .44, 1200};
    auto rig = evaluate_body(custom).skeleton;
    close(rig.at("hip.L").world_mm.y, 528);
    close(rig.at("head").world_mm.y, 1200 - 240 * .118 / .134);
    custom.proportions.leg_fraction = .75;
    try
    {
        evaluate_body(custom);
        return 1;
    }
    catch (const std::invalid_argument &)
    {
    }
    auto male = male_recipe(), female = female_recipe();
    female.dimensions.height_mm = male.dimensions.height_mm;
    const auto m = evaluate_body(male), f = evaluate_body(female);
    check(m.skeleton.joints.size() == 25 && f.skeleton.joints.size() == 25);
    check(m.skeleton.at("shoulder.L").world_mm.x > f.skeleton.at("shoulder.L").world_mm.x);
    check(m.skeleton.at("hip.L").world_mm.x < f.skeleton.at("hip.L").world_mm.x);
    check(m.left.upper_mm > f.left.upper_mm && m.left.forearm_mm > f.left.forearm_mm);
    check(m.skeleton.at("knee.L").world_mm.y > f.skeleton.at("knee.L").world_mm.y);
    for (const auto *body : {&m, &f})
    {
        close(body->skeleton.at("hip.L").world_mm.x, -body->skeleton.at("hip.R").world_mm.x);
        close(body->left.upper_mm, body->right.upper_mm);
    }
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
