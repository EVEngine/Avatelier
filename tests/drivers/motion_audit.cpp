#include "avatelier/pose/motion.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
using namespace avatelier;
#include "fascia_audit.inl"
int main(int argc, char **argv)
try
{
    MotionRig rig({});
    auto skin = build_character({});
    std::map<std::string, Channels> poses{
        {"overhead", {{"lift.L", 150}, {"elbow.L", 100}, {"pronation.L", 75}}},
        {"squat",
         {{"hip.L", 105},
          {"hip.R", 105},
          {"knee.L", 120},
          {"knee.R", 120},
          {"ankle.L", 15},
          {"ankle.R", 15},
          {"spine.pitch", 30}}},
        {"cross", {{"abduct.L", -12}, {"lift.R", 75}}},
        {"twist", {{"spine.yaw", 55}, {"spine.roll", 30}, {"neck.yaw", -70}, {"grip.L", 1}, {"elbow.L", 110}}},
        {"reach", {{"reach.L", 95}, {"elbow.L", 100}, {"twist.L", 65}, {"wrist.L", 65}}},
        {"kick", {{"hip.L", 115}, {"abduct.L", 40}, {"turn.L", 35}, {"knee.L", 45}}}};
    bool faces = argc == 2 && std::string_view(argv[1]) == "--shoulder-faces";
    bool cycle = argc==2 && std::string_view(argv[1])=="--fascia-cycle";
    bool layers = cycle || ( (argc == 2 || argc == 3) && std::string_view(argv[1]) == "--fascia");
    if (layers || faces || (argc == 2 && std::string_view(argv[1]) == "--shoulder-sweep"))
    {
        for (int angle = 0; angle <= 150; angle += (cycle?5:10))
        {
            double t = angle / 150.;
            poses["sweep_" + std::to_string(angle)] = {
                {"lift.L", double(angle)}, {"elbow.L", 110 * t}, {"pronation.L", 75 * t}, {"reach.R", 95 * t},
                {"twist.R", 65 * t},       {"elbow.R", 100 * t}, {"spine.yaw", 35 * t},   {"neck.yaw", -55 * t}};
        }
    }
    else if (argc != 1)
        throw std::invalid_argument(
            "usage: avatelier_motion_audit [--shoulder-sweep|--shoulder-faces|--fascia [snapshot]|--fascia-cycle]");
    if (layers)
        return fasciaAudit(rig, skin, poses, argc == 3 ? argv[2] : nullptr,cycle);
    std::cout << "pose,kind,first,second,depth_mm,bind_mm,added_mm,rollback,crossing_faces,bind_crossing_faces\n";
    auto bind = anatomy_geometry({});
    int status = 0;
    for (auto &[name, q] : poses)
    {
        MotionRequest r;
        r.pose = q;
        auto o = rig.solve(r);
        auto body = rig.muscles(skin, o, {});
        std::cerr << name << " solids " << body.solids << " inversions " << body.inversions << " rollback "
                  << o.contact_correction << std::endl;
        if (faces)
        {
            // Independently reconstruct the volume from the exported surfaces.
            size_t cells = 0, flips = 0;
            double worstBand = 0, localError = 0, minRatio = 1;
            for (auto &m : body.muscles)
                if (m.name.starts_with("trapezius_"))
                {
                    auto it = std::find_if(bind.begin(), bind.end(), [&](auto &r) { return r.name == m.name; });
                    if (it == bind.end() || it->xyz.size() != m.xyz.size())
                        return 8;
                    size_t h = m.xyz.size() / 6;
                    double ref = 0, posed = 0;
                    auto tet = [&](size_t a, size_t b, size_t c, size_t d) {
                        auto det = [&](const auto &part) {
                            auto diff = [&](size_t i, int k) {
                                return double(part.xyz[3 * i + k]) - part.xyz[3 * a + k];
                            };
                            double total = 0;
                            for (int k = 0; k < 3; k++)
                            {
                                int u = (k + 1) % 3, v = (k + 2) % 3;
                                total += diff(b, k) * (diff(c, u) * diff(d, v) - diff(d, u) * diff(c, v));
                            }
                            return total;
                        };
                        double initial = det(*it), ratio = det(m) / initial;
                        if (!(ratio > 0 && std::isfinite(ratio)))
                            ++flips;
                        ref += std::abs(initial);
                        posed += std::abs(initial) * ratio;
                        minRatio = std::min(minRatio, ratio);
                        localError += std::abs(ratio - 1);
                        ++cells;
                    };
                    for (auto face : m.triangles)
                    {
                        std::sort(face.begin(), face.end());
                        auto [a, b, c] = face;
                        if (c >= h)
                            continue;
                        tet(a, b, c, c + h);
                        tet(a, b, b + h, c + h);
                        tet(a, a + h, b + h, c + h);
                    }
                    worstBand = std::max(worstBand, std::abs(posed / ref - 1));
                }
            if (!cells)
                return 8;
            std::cerr << name << " trap cells " << cells << " flips " << flips << " min " << minRatio << " mean "
                      << localError / cells << " band " << worstBand << std::endl;
            if (flips || cells != 4608)
                status = 8;
            double drift = 0;
            size_t count = 0;
            for (const auto &m : body.muscles)
            {
                if (!m.name.starts_with("supraspinatus."))
                    continue;
                auto rest =
                    std::find_if(bind.begin(), bind.end(), [&](const AnatomyPart &p) { return p.name == m.name; });
                if (rest == bind.end() || rest->xyz.size() != m.xyz.size() || m.xyz.size() < 78 ||
                    (m.xyz.size() - 6) % 72)
                    return 5;
                ++count;
                // Compare all twelve opposing diameters of every 24-point ring in mm.
                auto diameter = [](const auto &v, size_t j) {
                    return 1000.0 * std::hypot(v[j] - v[j + 36], v[j + 1] - v[j + 37], v[j + 2] - v[j + 38]);
                };
                for (size_t i = 3; i < m.xyz.size() - 3; i += 72)
                    for (size_t j = i; j < i + 36; j += 3)
                        drift = std::max(drift, std::abs(diameter(m.xyz, j) - diameter(rest->xyz, j)));
            }
            std::cerr << name << " supraspinatus diameter drift mm " << drift << " muscles " << count << std::endl;
            if (count != 2 || drift > .002)
                return 5;
        }
        if (body.inversions)
            return 2;
        for (auto &h : o.contacts_after)
            if (!h.joint && h.depth_mm > h.bind_mm + .10001)
                return 3;
        auto dump = [&](const char *kind, const std::vector<ContactHit> &hits) {
            for (auto &h : hits)
                std::cout << name << "," << (h.first.starts_with("elbow_tendon.") ? "tendon" : kind)
                          << (h.joint ? "_joint" : "") << "," << h.first << "," << h.second << "," << h.depth_mm << ","
                          << h.bind_mm << "," << h.depth_mm - h.bind_mm << "," << o.contact_correction << ","
                          << h.crossing_faces << "," << h.bind_crossing_faces << "\n";
        };
        dump("before", o.contacts_before);
        dump("after", o.contacts_after);
        auto soft = rig.muscle_contacts(o, faces);
        dump("muscle", soft);
        double worst = 0;
        for (auto &h : soft)
        {
            auto key = h.first.substr(0, h.first.size() - 2);
            if (faces && key == "supraspinatus" && h.crossing_faces &&
                (h.second.starts_with("coracoid.") || h.second.starts_with("glenoid.") ||
                 h.second.starts_with("acromion.")))
                status = 7;
            if (faces && (key.starts_with("trapezius_") || key == "supraspinatus") && h.depth_mm - h.bind_mm > .1)
                status = 6;
            if (key.starts_with("trapezius_") || key == "biceps_long" || key == "biceps_short" ||
                key == "elbow_tendon" || key == "supraspinatus" || key == "infraspinatus" || key == "teres_minor" ||
                key == "subscapularis")
                worst = std::max(worst, h.depth_mm - h.bind_mm);
        }
        if (!faces && worst > .1)
            return 4;
        std::cerr << name << " shoulder added mm " << worst << std::endl;
    }
    return status;
}

catch (const std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 1;
}
