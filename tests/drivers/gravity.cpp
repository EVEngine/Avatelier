#include "avatelier/body/gravity_tissue.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
using namespace avatelier;
int main(int argc, char **argv)
try
{
    auto recipe = female_recipe();
    auto bind = build_character(recipe);
    MotionRig rig(recipe);
    GravityTissue tissue(bind);
    std::cout << "pose,block,vertices,tets,dx_mm,dy_mm,dz_mm,volume_error,min_ratio,max_ratio" << std::endl;
    const bool batch = argc == 3 && std::string_view(argv[1]) == "--simulate";
    const bool models = batch && std::string_view(argv[2]) == "glb";
    if (batch && !models && std::string_view(argv[2]) != "stats")
        throw std::invalid_argument("expected stats or glb");
    std::ofstream trace;
    if (!batch && argc == 2)
    {
        trace.open(std::string(argv[1]) + "-trace.csv");
        trace << "frame,pose,block,dx_mm,dy_mm,dz_mm,volume_error,min_ratio,max_ratio\n";
    }
    if (batch)
    {
        std::cout << std::setprecision(12);
        trace.open("trace.csv");
        if (!trace)
            throw std::runtime_error("cannot create trace.csv");
        trace << "frame,pose,block,dx_mm,dy_mm,dz_mm,volume_error,min_ratio,max_ratio\n";
    }
    int frame = 0;
    auto test = [&](std::string label, Channels pose, PointMm g, int frames = 48) {
        MotionRequest req;
        req.pose = pose;
        req.automatic = AutoContact::off;
        auto m = rig.solve(req);
        Character body;
        for (int i = 0; i < frames; ++i)
        {
            body = tissue.step(rig, m, 1. / 60, g);
            ++frame;
            for (auto &s : tissue.stats())
            {
                auto q = s.surface_mm;
                if (batch || argc == 2)
                    trace << frame << "," << label << "," << s.name << "," << q.x << "," << q.y << "," << q.z << ","
                          << s.volume_error << "," << s.min_ratio << "," << s.max_ratio << "\n";
                if (!(s.min_ratio > .65 && s.max_ratio < 1.35 && s.volume_error < .025))
                    throw std::runtime_error("transient strain");
            }
        }
        if (models || argc == 2)
        {
            std::ofstream out((batch ? label : std::string(argv[1]) + "-" + label) + ".glb", std::ios::binary);
            write_glb(body, out);
            if (!out)
                throw std::runtime_error("gravity export");
        }
        if (label == "neutral" && body.positions != rig.skin(bind, m).positions)
            throw std::runtime_error("zero gravity drift");
        for (auto &s : tissue.stats())
        {
            auto p = s.surface_mm;
            if (!s.vertices || s.cells != 288 || !(s.min_ratio > .7 && s.max_ratio < 1.3 && s.volume_error < .02))
                throw std::runtime_error("gravity block volume");
            if (!batch && label != "neutral" && label != "release" && !(p.y < -.1))
                throw std::runtime_error("gravity direction");
            if (label == "release" && !(std::hypot(p.x, p.y, p.z) < .2))
                throw std::runtime_error("gravity recovery");
            std::cout << label << "," << s.name << "," << s.vertices << "," << s.cells << "," << p.x << "," << p.y
                      << "," << p.z << "," << s.volume_error << "," << s.min_ratio << "," << s.max_ratio << std::endl;
        }
    };
    if (batch)
    {
        int count;
        if (!(std::cin >> count) || count < 1 || count > 12)
            throw std::invalid_argument("expected 1-12 stages");
        for (int k = 1; k <= count; ++k)
        {
            PointMm g;
            int frames, channels;
            if (!(std::cin >> frames >> g.x >> g.y >> g.z >> channels) || frames < 1 || frames > 240 ||
                frame + frames > 720 || channels < 0 || channels > 32)
                throw std::invalid_argument("invalid simulation stage");
            Channels pose;
            for (int j = 0; j < channels; ++j)
            {
                std::string key;
                double value;
                if (!(std::cin >> key >> value) || !rig.axes().contains(key) || value < rig.axes().at(key).min ||
                    value > rig.axes().at(key).max || !pose.emplace(key, value).second)
                    throw std::invalid_argument("invalid pose channel or range: " + key);
            }
            test("stage_" + std::to_string(k), pose, g, frames);
        }
        if (!trace.flush())
            throw std::runtime_error("trace write");
        return 0;
    }
    test("neutral", {}, {});
    test("standing", {}, {0, -9810, 0});
    auto standing = tissue.stats();
    if (std::abs(standing[0].surface_mm.x) > .25 || standing[0].surface_mm.y >= standing[2].surface_mm.y)
        throw std::runtime_error("gravity symmetry or compliance");
    test("bend", {{"spine.pitch", 55}}, {0, -9810, 0});
    if (std::abs(tissue.stats()[2].surface_mm.y - standing[2].surface_mm.y) > .2 ||
        std::abs(tissue.stats()[0].surface_mm.z) < 1)
        throw std::runtime_error("independent chest and pelvis");
    test("supine", {{"pelvis.pitch", -90}}, {0, -9810, 0});
    if (std::abs(tissue.stats()[0].surface_mm.y) >= std::abs(standing[0].surface_mm.y))
        throw std::runtime_error("supine response");
    test("side", {{"pelvis.roll", 90}}, {0, -9810, 0});
    test("release", {}, {});
    if (argc == 2 && !trace.flush())
        throw std::runtime_error("trace write");
    tissue.reset();
    MotionRequest request;
    request.automatic = AutoContact::off;
    auto m = rig.solve(request);
    TissueHistory history;
    auto r = tissue.muscles(rig, m, {{"biceps_short.L", .35}}, .8, &history);
    if (r.inversions || history.base.empty() || r.layers.skin.positions == rig.skin(bind, m).positions ||
        std::abs(tissue.stats()[0].surface_mm.y - standing[0].surface_mm.y) > .001)
        throw std::runtime_error("combined gravity layers");
}
catch (std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 1;
}
