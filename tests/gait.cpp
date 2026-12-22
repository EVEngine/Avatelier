#include "avatelier/body/shoulder.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace avatelier;
#include "../src/garment/live/gait.hpp"

int main()
{
    BodyRecipe recipe;
    recipe.scapula_joints = true;
    auto rest = build_character(recipe);
    auto check = [](bool ok, const char *message) {
        if (!ok)
            throw std::runtime_error(message);
    };
    auto &rig = rest.skeleton;
    // Rigid markers isolate joint travel from the interpolated skin.
    auto marker = [&](const char *name, PointMm p) {
        SkinWeight skin{};
        skin.joints[0] = std::uint16_t(&rig.at(name) - rig.joints.data());
        skin.weights[0] = 1;
        rest.skin.push_back(skin);
        rest.positions.push_back({float(.001 * p.x), float(.001 * p.y), float(.001 * p.z)});
        rest.normals.push_back({0, 0, 1});
        return rest.positions.size() - 1;
    };
    auto left = marker("ankle.L", rig.at("ankle.L").world_mm);
    auto right = marker("ankle.R", rig.at("ankle.R").world_mm);
    auto shoulder = rig.at("shoulder.L").world_mm, elbow = rig.at("elbow.L").world_mm;
    double drop = std::atan2(shoulder.y - elbow.y, elbow.x - shoulder.x);
    auto e = marker("elbow.L", elbow);
    auto w = marker("elbow.L", {elbow.x, elbow.y - 240, elbow.z});
    auto b = marker("scapula.L", shoulder_pose(rig, Side::left, 0).rest.inferior);
    Character body = rest;
    double previous = 0, slide = 0, low = 1, high = -1, bladeMin = 1, bladeMax = -1;
    for (int frame = 0; frame <= 120; frame++)
    {
        body.positions = rest.positions;
        body.normals = rest.normals;
        double travel = Gait::walk(rest, body, drop, 1., frame / 30.);
        check(travel >= previous && travel - previous < .029, "unexpected travel velocity");
        previous = travel;
        for (auto v : body.positions)
            for (float x : v)
                check(std::isfinite(x), "non-finite skin");
        double step = std::clamp((frame / 30. - .2) / .6, 0., 6.);
        int j = std::min(5, int(step));
        auto stance = j % 2 ? left : right;
        double expected = .5 * j;
        slide = std::max(slide, std::abs(body.positions[stance][2] + travel - rest.positions[stance][2] - expected));
        check(std::abs(body.positions[stance][1] - rest.positions[stance][1]) < 1e-5, "support ankle lifted");
        double forearm = body.positions[w][2] - body.positions[e][2];
        low = std::min(low, forearm);
        high = std::max(high, forearm);
        double blade = body.positions[b][2];
        bladeMin = std::min(bladeMin, blade);
        bladeMax = std::max(bladeMax, blade);
    }
    std::cout << "travel_m " << previous << " stance_drift_mm " << 1000 * slide << " forearm_range_mm "
              << 1000 * (high - low) << " blade_range_mm " << 1000 * (bladeMax - bladeMin) << std::endl;
    check(slide < 1e-5 && std::abs(previous - 2.5) < 1e-5, "stance drift");
    check(high - low > .1 && bladeMax - bladeMin > .01, "missing arm or blade motion");
}
