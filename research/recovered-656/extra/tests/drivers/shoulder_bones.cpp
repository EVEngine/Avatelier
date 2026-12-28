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
    if (argc > 1) std::filesystem::create_directories(argv[1]);
    std::cout << "lift,blade_deg,collar_deg,gh_deg,center_error_mm,ac_error_mm,elbow_step_mm,roof_head,roof_shaft,socket_head,socket_shaft,blade_ribs,coracoid_arm\n";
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
        prev = e;
        std::map<std::string, AnatomyPart> bones;
        std::vector<AnatomyPart> ribs;
        for (auto &m : rig.geometry(o, false))
        {
            if (m.tissue != Tissue::bone) continue;
            if (m.name.starts_with("rib") && m.name.ends_with(".L")) ribs.push_back(m);
            bones.emplace(m.name, std::move(m));
        }
        auto field = [&](std::string name) { return TissueField({&bones.at(name+".L"),1}); };
        auto hits = [&](const TissueField &f, std::string name) {
            auto &m = bones.at(name+".L");
            int n = 0;
            for (auto [a,b,c] : m.triangles)
                n += f.crosses(read(m,a),read(m,b),read(m,c));
            return n;
        };
        auto roof = field("acromion"), socket = field("glenoid"), beak = field("coracoid");
        for (auto &f : {roof, socket})
            std::cout << ',' << hits(f,"humeral_head") << ',' << hits(f,"humerus");
        std::cout << ',' << hits(TissueField(ribs),"scapula") << ',' << hits(beak,"humeral_head")+hits(beak,"humerus") << std::endl;
        if (argc < 2 || angle%3) continue;
        std::ofstream out(std::filesystem::path(argv[1])/(std::to_string(angle)+".obj"));
        out.exceptions(std::ios::failbit | std::ios::badbit);
        size_t base=1;
        for (auto &[name,m] : bones)
        {
            if (!name.ends_with(".L") && name!="manubrium" && name!="sternum") continue;
            if (!name.starts_with("rib") && name!="manubrium" && name!="sternum" && name!="clavicle.L" &&
                name!="acromion.L" && name!="coracoid.L" && name!="glenoid.L" && name!="humerus.L" &&
                name!="humeral_head.L" && !name.starts_with("scapul")) continue;
            out << "o " << name << '\n';
            for (size_t i=0;i<m.xyz.size();i+=3) out<<"v "<<m.xyz[i]<<' '<<m.xyz[i+1]<<' '<<m.xyz[i+2]<<'\n';
            for (auto [a,b,c]:m.triangles) out<<"f "<<base+a<<' '<<base+b<<' '<<base+c<<'\n';
            base+=m.xyz.size()/3;
        }
    }
}
