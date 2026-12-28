// Research adapter. Read one set of bind-to-world transforms per sample.
#include "avatelier/pose/motion.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace avatelier;

static void mesh(const std::string &name, const std::vector<float> &xyz,
                 const std::vector<std::array<uint32_t, 3>> &faces)
{
    for (float x : xyz)
        if (!std::isfinite(x)) throw std::runtime_error("nonfinite " + name);
    std::cout << name << ' ' << xyz.size()/3 << ' ' << faces.size() << '\n';
    std::cout.write(reinterpret_cast<const char *>(xyz.data()), xyz.size()*sizeof(float));
    std::cout.write(reinterpret_cast<const char *>(faces.data()), faces.size()*sizeof(faces.front()));
}

int main()
try
{
    MotionRig rig({});
    auto skin = build_character({});
    MotionRequest request;
    request.automatic = AutoContact::off;
    const auto rest = rig.solve(request);
    TissueHistory history;
    int count;
    double drive;
    while (std::cin >> count >> drive)
    {
        auto pose = rest;
        std::map<std::string, RigidMotion> frames;
        for (int i = 0; i < count; ++i)
        {
            std::string name;
            std::cin >> name;
            auto &m = frames[name];
            for (auto p : {&m.x, &m.y, &m.z, &m.translation})
                if (!(std::cin >> p->x >> p->y >> p->z)) throw std::runtime_error("invalid frame");
        }
        for (auto &[name, frame] : pose.frames)
        {
            if (name.starts_with("biceps_join."))
                frame = frames.at("shoulder" + name.substr(name.size()-2));
            else if (frames.contains(name))
                frame = frames.at(name);
            else throw std::runtime_error("missing " + name);
        }
        for (auto &j : pose.skeleton.joints)
        {
            auto key = j.name.starts_with("elbow.") ? "shoulder" + j.name.substr(5) : j.name;
            j.world_mm = pose.frames.at(key).apply(j.world_mm);
            j.local_mm = j.world_mm;
            if (j.parent >= 0)
            {
                auto p = pose.skeleton.joints[j.parent].world_mm;
                j.local_mm = {j.world_mm.x-p.x, j.world_mm.y-p.y, j.world_mm.z-p.z};
            }
        }
        Channels active;
        for (std::string tag : {".L", ".R"})
        {
            active["supraspinatus"+tag] = .65*drive;
            active["infraspinatus"+tag] = .4*drive;
        }
        auto solved = rig.muscles(skin, pose, active, &history);
        std::cout << solved.muscles.size() << ' ' << solved.tendons.size() << ' '
                  << solved.fascia_contacts << ' ' << solved.peak_fascia_slip_mm << ' '
                  << solved.inversions << ' ' << solved.fascia_slide_mm.size() << '\n';
        for (auto &part : solved.muscles) mesh(part.name, part.xyz, part.triangles);
        for (auto &part : solved.tendons) mesh(part.name, part.xyz, part.triangles);
        for (const auto &v : solved.fascia_slide_mm)
            std::cout.write(reinterpret_cast<const char *>(v.data()), 3*sizeof(float));
        std::cout.flush();
    }
}
catch (const std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}
