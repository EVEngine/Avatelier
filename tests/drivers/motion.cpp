#include "avatelier/pose/motion.hpp"
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace avatelier;
int main(int argc, char **argv)
try
{
    MotionRig rig({});
    MotionRequest r;
    const bool bind = argc == 2 && std::string(argv[1]) == "--bind-bones";
    if (bind)
        r.automatic = AutoContact::off;
    bool display = true, anatomy = false;
    for (int i = 1; !bind && i < argc; i++)
    {
        std::string arg = argv[i];
        auto eq = arg.find('=');
        if (arg == "--anatomy")
            anatomy = true;
        else if (arg == "--collision")
            display = false;
        else if (arg == "--audit")
            r.automatic = AutoContact::audit;
        else if (arg == "--contact")
        {
            for (std::string part : {"femur", "tibia", "ulna", "radius"})
                r.contacts.emplace_back(part + ".L", part + ".R");
        }
        else if (arg == "--stand")
        {
            r.planted = {Side::left, Side::right};
            r.balance = true;
            r.free_axes = {"root.x", "root.y", "root.z", "ankle.L", "ankle.R", "invert.L", "invert.R"};
        }
        else if (eq != std::string::npos)
        {
            size_t n;
            double x = std::stod(arg.substr(eq + 1), &n);
            if (n + eq + 1 != arg.size())
                throw std::invalid_argument(arg);
            r.pose[arg.substr(0, eq)] = x;
        }
        else
            throw std::invalid_argument(
                "usage: avatelier_motion --bind-bones | avatelier_motion [--collision] [--anatomy] [--stand] [--contact] [--audit] [axis=value ...]");
    }
    auto o = rig.solve(r);
    std::cerr << "support error mm " << o.floor_error_mm << " balance error mm " << o.imbalance_mm
              << " contact correction " << o.contact_correction << "\n";
    for (auto &h : o.contacts_after)
        if (h.depth_mm > h.bind_mm + .1)
            std::cerr << (h.joint ? "joint " : "overlap ") << h.first << " / " << h.second << " added mm "
                      << h.depth_mm - h.bind_mm << "\n";
    std::cout << std::setprecision(9)
              << "# Avatelier posed skeleton, metres. See docs/design/studies/display-bones.md\n"
                 "# BodyParts3D, (C) The Database Center for Life Science, CC BY-SA 2.1 Japan (skull, pelvis, long leg "
                 "bones), CC BY 4.0 (additional models)\n"
                 "# https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html\n"
                 "# OpenEar ZETA, Sieber et al. CC BY 4.0 https://doi.org/10.5281/zenodo.1473724 ; Mint coccyx CC0\n";
    if (bind)
        for (const auto &j : o.skeleton.joints)
            std::cout << "# joint " << j.name << ' ' << .001 * j.world_mm.x << ' ' << .001 * j.world_mm.y
                      << ' ' << .001 * j.world_mm.z << '\n';
    unsigned base = 1;
    for (auto &m : rig.geometry(o, display))
        if (anatomy || m.tissue == Tissue::bone)
        {
            if (bind)
                std::cout << "# frame " << MotionRig::bone_frame(m.name) << '\n';
            std::cout << "o " << m.name << '\n';
            for (size_t i = 0; i < m.xyz.size(); i += 3)
                std::cout << "v " << m.xyz[i] << " " << m.xyz[i + 1] << " " << m.xyz[i + 2] << '\n';
            for (auto f : m.triangles)
                std::cout << "f " << base + f[0] << " " << base + f[1] << " " << base + f[2] << '\n';
            base += unsigned(m.xyz.size() / 3);
        }
}
catch (std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}
