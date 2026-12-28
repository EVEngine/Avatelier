#include "avatelier/pose/motion.hpp"
#include "field_math.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
using namespace avatelier;
using namespace avatelier::field;

int main(int argc, char **argv)
{
    MotionRig rig({});
    const auto bind = evaluate_body({}).skeleton;
    const auto rest = shoulder_pose(bind, Side::left, 0).rest;

    bool display = argc > 1 && std::string_view(argv[1]) == "--display";
    std::cout << "lift,blade_deg,collar_deg,gh_deg,center_error_mm,ac_error_mm,elbow_step_mm,";
    if (display) std::cout << "scapula_arm,clavicle_arm\n";
    else std::cout << "roof_head,roof_shaft,socket_head,socket_shaft,blade_ribs,coracoid_arm,clavicle_arm,blade_arm,spine_arm\n";
    auto components = rig.geometry(rig.solve(), display);
    std::erase_if(components, [](const auto &m) {
        return m.tissue != Tissue::bone || !(m.name == "sternum" || m.name == "manubrium" ||
               (m.name.ends_with(".L") && (m.name.starts_with("rib") || m.name.starts_with("scapul") ||
               m.name == "acromion.L" || m.name == "clavicle.L" || m.name == "glenoid.L" ||
               m.name == "coracoid.L" || m.name == "humerus.L" || m.name == "humeral_head.L")));
    });
    int output = display ? 2 : 1;
    if (argc > output) std::filesystem::create_directories(argv[output]);
    bool failed = false;
    P prev = bind.at("elbow.L").world_mm;
    for (int angle = 0; angle <= 150; ++angle)
    {
        MotionRequest req;
        req.automatic = AutoContact::off;
        req.pose["lift.L"] = angle;
        auto o = rig.solve(req);
        auto &blade = o.frames.at("scapula.L"), &arm = o.frames.at("shoulder.L"), &collar = o.frames.at("clavicle.L");
        auto e = arm.apply(bind.at("elbow.L").world_mm);
        auto p = shoulder_pose(bind, Side::left, angle);
        double deg = 180 / std::acos(-1.);
        std::cout << angle << ',' << p.blade_rad*deg << ',' << p.collar_rad*deg << ',' << (p.lift_rad-p.blade_rad)*deg
                  << ',' << len(arm.apply(rest.glenoid)-blade.apply(rest.glenoid))
                  << ',' << len(collar.apply(rest.acromion)-blade.apply(rest.acromion)) << ',' << len(e-prev);
        failed |= len(arm.apply(rest.glenoid)-blade.apply(rest.glenoid)) > 1e-5 ||
                  len(collar.apply(rest.acromion)-blade.apply(rest.acromion)) > 1e-5 || len(e-prev)>12;
        prev = e;
        std::map<std::string, AnatomyPart> bones;
        std::vector<AnatomyPart> ribs;
        for (auto m : components)
        {
            const auto &frame = m.name.starts_with("humer") ? arm : m.name=="clavicle.L" ? collar :
                 (m.name.starts_with("rib") || m.name=="sternum" || m.name=="manubrium") ? o.frames.at("upper_chest") : blade;
            for (size_t i=0; i<m.xyz.size()/3; ++i) write(m,i,frame.apply(read(m,i)));
            if (m.name.starts_with("rib") && m.name.ends_with(".L")) ribs.push_back(m);
            bones.emplace(m.name, std::move(m));
        }
        auto field = [&](std::string name) { return TissueField({&bones.at(name+".L"),1}); };
        auto hits = [&](const TissueField &f, std::string name) {
            auto &m = bones.at(name+".L");
            int n = 0;
            for (auto [a,b,c] : m.triangles)
                n += f.crosses(read(m,a),read(m,b),read(m,c));
            failed |= n != 0;
            return n;
        };
        if (display)
            std::cout << ',' << hits(field("scapula"), "humerus") << ',' << hits(field("clavicle"), "humerus");
        else
        {
            auto roof = field("acromion"), socket = field("glenoid"), beak = field("coracoid");
            for (auto &f : {roof, socket})
                std::cout << ',' << hits(f,"humeral_head") << ',' << hits(f,"humerus");
            std::cout << ',' << hits(TissueField(ribs),"scapula") << ',' << hits(beak,"humeral_head")+hits(beak,"humerus");
            for (auto name : {"clavicle","scapula","scapular_spine"})
            {
                auto obstacle = field(name);
                std::cout << ',' << hits(obstacle,"humeral_head")+hits(obstacle,"humerus");
            }
        }
        std::cout << '\n';
        if (argc <= output || angle%3) continue;
        std::ofstream out(std::filesystem::path(argv[output])/(std::to_string(angle)+".obj"));
        out.exceptions(std::ios::failbit | std::ios::badbit);
        size_t base=1;
        for (auto &[name,m] : bones)
        {
            out << "o " << name << '\n';
            for (size_t i=0;i<m.xyz.size();i+=3) out<<"v "<<m.xyz[i]<<' '<<m.xyz[i+1]<<' '<<m.xyz[i+2]<<'\n';
            for (auto [a,b,c]:m.triangles) out<<"f "<<base+a<<' '<<base+b<<' '<<base+c<<'\n';
            base+=m.xyz.size()/3;
        }
    }
    return failed ? 1 : 0;
}
