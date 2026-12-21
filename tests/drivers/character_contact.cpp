#include "avatelier/body/character_tissue.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
using namespace avatelier;
int main(int argc, char **argv)
try
{
    if (argc != 2)
        return 1;
    auto model = build_character({});
    std::ofstream out(argv[1], std::ios::binary);
    auto put = [&](auto v) { out.write(reinterpret_cast<const char *>(&v), sizeof(v)); };
    auto point = [&](TissuePoint p) {
        put(float(p.x));
        put(float(p.y));
        put(float(p.z));
    };
    put(int(model.positions.size()));
    put(int(model.triangles.size()));
    for (auto p : model.positions)
        point({100. * p[0], 100. * p[1], 100. * p[2]});
    for (auto f : model.triangles)
        put(f);
    for (int scene = 0; scene < 3; scene++)
    {
        auto land = scene ? model.skeleton.attachment(scene == 1 ? "elbow.L" : "wrist.L", .49)
                          : model.skeleton.at("lumbar").world_mm;
        TissuePoint center{land.x * .1, land.y * .1, -100};
        for (auto p : model.positions)
            if (std::hypot(p[0] * 100 - center.x, p[1] * 100 - center.y) < (scene ? 2. : 3.5))
                center.z = std::max(center.z, 100. * p[2]);
        auto patch = contact_patch(model, center, scene ? 7. : 11., scene ? 2 : 3);
        std::cout << scene << " center " << center.x << " " << center.y << " " << center.z << " verts "
                  << patch.outer.size() << std::endl;
        point(center);
        put(int(patch.outer.size()));
        put(int(patch.faces.size()));
        put(int(patch.sourceFaces.size()));
        for (int i : patch.sourceFaces)
            put(i);
        for (auto p : patch.outer)
            point(p);
        for (auto f : patch.faces)
            put(f);
        CharacterContact old(patch, 0), skin(patch);
        auto baseline = model, deformed = model;
        TissuePoint last{};
        for (int frame = 0; frame < 120; frame++)
        {
            TissueCapsule probe{};

            {
                double t = frame / 120.;
                auto ease = [](double t) { return .5 - .5 * std::cos(3.14159265359 * std::clamp(t, 0., 1.)); };
                double press = ease((t - .04) / .23) - ease((t - .69) / .18);
                double move = ease((t - .30) / .34) - .5;
                probe.radius = scene ? 1.28 : 1.95;
                probe.a =
                    probe.b = {center.x + move * (scene ? 1.35 : 2.7), center.y,
                               center.z + probe.radius + .55 - press * (scene ? (scene == 2 ? 1.07 : 1.21) : 1.51)};
                if (frame == 0)
                    last = probe.a;
                probe.motion = {probe.a.x - last.x, 0, probe.a.z - last.z};
                last = probe.a;

                probe.friction = scene == 2 ? .14 : .21;
                probe.bulge = 1.15;
                old.step(baseline, 1. / 30, {&probe, 1}, 3);
                skin.step(deformed, 1. / 30, {&probe, 1}, 3);
                if (frame == 63)
                {
                    auto path = std::filesystem::path(argv[1]);
                    path.replace_extension(std::to_string(scene) + ".glb");
                    std::ofstream glb(path, std::ios::binary);
                    write_glb(deformed, glb);
                    glb.close();
                    if (!glb)
                        throw std::runtime_error("cannot save character");
                }
            }
            point(probe.a);
            put(float(probe.radius));
            for (auto s : {&old, &skin})
                for (auto p : s->detail().positions())
                {
                    if (!std::isfinite(p.x + p.y + p.z))
                        throw std::runtime_error("unstable");
                    point(p);
                }
        }
    }
    out.close();
    return out ? 0 : 1;
}
catch (const std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 2;
}
