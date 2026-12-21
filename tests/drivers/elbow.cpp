#include "avatelier/body/body_muscles.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace avatelier;
int main(int argc, char **argv)
try
{
    bool dump = argc == 2 && std::string(argv[1]) == "--mesh";
    auto bind = build_character({});
    auto anatomy = anatomy_geometry({});
    if (dump)
        for (auto f : bind.triangles)
            if (std::all_of(f.begin(), f.end(), [&](unsigned i) {
                    if (bind.positions[i][0] < .175f)
                        return false;
                    for (size_t k = 0; k < 4; k++)
                    {
                        if (!bind.skin[i].weights[k])
                            continue;
                        int j = bind.skin[i].joints[k];
                        while (j >= 0)
                        {
                            auto &bone = bind.skeleton.joints[j];
                            if (bone.name == "shoulder.L")
                                return true;
                            j = bone.parent;
                        }
                    }
                    return false;
                }))
                std::cout << "f " << f[0] << " " << f[1] << " " << f[2] << "\n";
    for (int angle = 0; angle <= 110; angle += (dump ? 10 : 55))
    {
        auto s = flex_elbow(bind, anatomy, Side::left, angle);
        auto &layers = s.layers;
        double peak = *std::max_element(layers.outer_mm.begin(), layers.outer_mm.end());
        std::cerr << angle << " deg  " << s.inversions << " flips  volume " << s.max_volume_error << " penetration "
                  << s.peak_contact_mm << " mm  peak " << peak << " mm\n";
        if (s.inversions || (angle > 0 && !(peak > .05 && s.max_volume_error < .02)))
            throw std::runtime_error("elbow response");
        auto check = [&](std::string name, std::string tendon) {
            auto find = [](const auto &list, std::string key) -> const AnatomyPart & {
                for (auto &part : list)
                    if (part.name == key + ".L")
                        return part;
                throw std::runtime_error("missing attachment");
            };
            auto &m = find(s.muscles, name), &t = find(s.tendons, tendon);
            for (int k = 0; k < 3; k++)
                if (std::abs(m.xyz[m.xyz.size() - 3 + k] - t.xyz[k]) > 1e-6)
                    throw std::runtime_error("detached " + name);
        };
        for (auto key : {"biceps_short", "biceps_long"})
            check(key, "elbow_tendon");
        for (auto key : {"triceps_medial", "triceps_lateral", "triceps_long"})
            check(key, "triceps_tendon");
        check("brachialis", "brachialis_tendon");
        if (!dump)
            continue;
        for (size_t i = 0; i < bind.positions.size(); ++i)
        {
            auto p = layers.skin.positions[i];
            std::cout << "v " << angle << " " << p[0] << " " << p[1] << " " << p[2] << " " << layers.outer_mm[i]
                      << "\n";
        }
        for (auto list : {&s.muscles, &s.bones, &s.tendons})
            for (auto &m : *list)
            {
                if (!m.name.ends_with(".L"))
                    continue;
                bool arm =
                    m.name == "biceps_long.L" || m.name == "biceps_short.L" || m.name.starts_with("triceps_") ||
                    m.name.starts_with("forearm_") || m.name == "brachialis.L" || m.name == "coracobrachialis.L" ||
                    m.name == "brachioradialis.L" || m.name == "elbow_tendon.L" || m.name == "brachialis_tendon.L" ||
                    m.name == "ulna.L" || m.name == "radius.L" || m.name == "humerus.L" || m.name == "hand.L" ||
                    m.name.starts_with("pronator_") || m.name == "supinator.L" || (m.embedded && m.xyz.front() > .22f);
                if (!arm)
                    continue;
                for (auto f : m.triangles)
                {
                    std::cout << "a " << angle << " " << int(m.tissue);
                    for (auto id : f)
                        for (int k = 0; k < 3; k++)
                            std::cout << " " << m.xyz[3 * id + k];
                    std::cout << "\n";
                }
            }
    }
}
catch (const std::exception &e)
{
    std::cerr << e.what() << "\n";
    return 1;
}
