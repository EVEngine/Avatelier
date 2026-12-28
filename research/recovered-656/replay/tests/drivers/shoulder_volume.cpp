#include "avatelier/body/shoulder_volume.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <map>
#include <set>
using namespace avatelier;
using namespace std::filesystem;
using S=SpatialShoulder;
void save(path file,const std::vector<AnatomyPart> &bones,const std::vector<AnatomyPart> &parts) {
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    unsigned base=1;
    for (auto list:{&bones,&parts}) for(auto &m:*list) {
        out<<"o "<<m.name<<"\n";
        for(size_t i=0;i<m.xyz.size();i+=3) out<<"v "<<m.xyz[i]<<" "<<m.xyz[i+1]<<" "<<m.xyz[i+2]<<"\n";
        for(auto [a,b,c]:m.triangles) out<<"f "<<base+a<<" "<<base+b<<" "<<base+c<<"\n";
        base+=m.xyz.size()/3;
    }
}
// A rectangular open sheet has one exterior boundary and opposing
// orientations on every shared edge, including both inter-head seams.
bool validFan(const AnatomyPart &m) {
    if (m.xyz.size()!=275*3 || m.triangles.size()!=480) return false;
    for (auto v:m.xyz) if (!std::isfinite(v)) return false;
    std::map<std::pair<unsigned,unsigned>,int> edges;
    for (auto f:m.triangles) for (int k=0;k<3;++k) {
        unsigned i=f[k],j=f[(k+1)%3];
        if (i==j || i>=275 || j>=275 || ++edges[{i,j}]>1) return false;
    }
    int boundary=0;
    for (auto &[e,count]:edges)
        if (!edges.contains({e.second,e.first})) ++boundary;
    return boundary==68;
}
// The two tissue partitions must share the same 16 triangles with
// opposite orientations. Contact-free poses are valid.
bool validSepta(const ShoulderVolume::Frame &frame) {
    using Point=std::array<float,3>;
    using Face=std::array<Point,3>;
    std::set<Face> middle;
    for (unsigned h:{0u,4u,5u}) {
        auto &part=frame.muscles[h];
        unsigned shared=0;
        for (auto f:part.triangles) {
            Face face;
            for (unsigned k=0;k<3;++k)
                std::copy_n(part.xyz.begin()+3*f[k],3,face[k].begin());
            std::rotate(face.begin(),std::min_element(face.begin(),face.end()),face.end());
            if (h==0) middle.insert(face);
            else {
                std::swap(face[1],face[2]);
                shared+=middle.contains(face);
            }
        }
        if (h && shared!=16) return false;
    }
    return true;
}
// Both ends of each rotator cuff muscle must stay on their routed
// attachments, including when temporal regularization is active.
bool validCuff(const ShoulderVolume::Frame &frame) {
    if (frame.muscles.size()!=9 || frame.fascia.size()!=9 || frame.routed.size()!=9) return false;
    for (std::string name:{"supraspinatus.R","infraspinatus.R","teres_minor.R","subscapularis.R"}) {
        auto it=std::find_if(frame.muscles.begin(),frame.muscles.end(),
                             [&](const AnatomyPart &part){return part.name==name;});
        if (it==frame.muscles.end()) return false;
        auto index=it-frame.muscles.begin();
        auto &xyz=it->xyz;
        auto &raw=frame.routed[index].xyz;
        if (xyz.size()!=146*3 || raw.size()!=xyz.size() ||
            frame.fascia[index].name!="fascia_"+name ||
            !std::equal(xyz.begin(),xyz.begin()+(index>=6?75:3),raw.begin()) ||
            !std::equal(xyz.end()-3,xyz.end(),raw.end()-3)) return false;
    }
    return true;
}
void saveFascia(const path &file,const ShoulderVolume::Frame &frame) {
    std::vector<AnatomyPart> layers{frame.deltoid_fan};
    for (auto &part:frame.fascia)
        if (!part.name.starts_with("fascia_deltoid_")) layers.push_back(part);
    save(file,{},layers);
}
// Measure the relative rotation caused by the same 100 ms hand load,
// subtracting a simultaneous unperturbed run for each activation.
bool cuffPulse(ShoulderVolume &system,const path &folder,bool fixed=false) {
    const double rad=std::acos(-1.)/180, dt=1./120;
    std::array<double,3> peak{};
    if (!folder.empty()) {
        create_directories(folder);
        std::cout<<"trial,frame,relative_change_deg,infra_N,minor_N,subscap_N,lateral_mm,superior_mm,anterior_mm,gap_mm,contact_N,capsule_N,load_delta_mm\n";
    }
    for (int trial=0;trial<3;++trial) {
        S::Input u;
        u.fixed_head=fixed;
        u.arm_rad=55*rad;
        u.collar_rad=5.5*rad;
        if (trial) u.cuff_drive.fill(.35);
        u.cuff_damping=trial==1?0:1;
        S::State s;
        s.q[S::arm]=system.model.neutralArm;
        for (int i=0;i<360;++i) s=system.model.step(s,u,dt);
        auto baseline=s;
        for (int i=0;i<120;++i) {
            baseline=system.model.step(baseline,u,dt);
            auto load=u;
            if (i<12) load.hand_kg=2;
            s=system.model.step(s,load,dt);
            double change=((s.q[S::arm]-s.q[S::blade])-
                           (baseline.q[S::arm]-baseline.q[S::blade]))/rad;
            peak[trial]=std::max(peak[trial],std::abs(change));
            for (double f:s.cuff_force) if (!(trial ? f>0 : f==0)) return false;
            if (!(s.head_gap_mm>0 && s.capsule_N>=0 && s.contact_N>=0)) return false;
            if (folder.empty()) continue;
            std::cout<<trial<<','<<i<<','<<change;
            for (double f:s.cuff_force) std::cout<<','<<f;
            double delta=0;
            for (int j=S::lateral;j<=S::anterior;++j) {
                std::cout<<','<<1000*s.q[j];
                delta+=std::pow(s.q[j]-baseline.q[j],2);
            }
            std::cout<<','<<s.head_gap_mm<<','<<s.contact_N<<','<<s.capsule_N<<','<<1000*std::sqrt(delta);
            std::cout<<'\n';
            if (i==11) {
                auto frame=system.solve(s);
                if (!validCuff(frame) || !(frame.volume_error<.001)) return false;
                save(folder/(std::to_string(trial)+".obj"),frame.bones,frame.muscles);
            }
        }
    }
    return peak[2]<peak[1] && peak[0]>0;
}
// Release the reference spring at 60 degrees, with the other passive
// constraints intact. The two runs start at exactly the same pose.
bool releaseArm(ShoulderVolume &system,const path &folder) {
    const double rad=std::acos(-1.)/180;
    create_directories(folder);
    std::cout<<"legacy,time_s,arm_deg,arm_world_deg,limb_kg,gravity_Nm,inertia_kgm2,head_mm,gap_mm,capsule_N\n";
    for (int legacy:{1,0}) {
        S::Input u;
        u.free_arm=true;
        u.legacy_inertia=legacy;
        S::State s;
        s.q[S::arm]=60*rad;
        s.q[S::blade]=15*rad;
        for (int i=1;i<=600;++i) {
            s=system.model.step(s,u,1./120);
            auto &q=s.q;
            std::cout<<legacy<<','<<i/120.<<','<<q[S::arm]/rad<<','<<(q[S::arm]+q[S::thorax])/rad
                     <<','<<s.limb_kg<<','<<s.gravity_Nm<<','<<s.inertia_kgm2
                     <<','<<1000*std::hypot(q[S::lateral],q[S::superior],q[S::anterior])
                     <<','<<s.head_gap_mm<<','<<s.capsule_N<<std::endl;
            if (!(s.head_gap_mm>0)) return false;
            if (i==60 || i==600) {
                auto frame=system.solve(s);
                save(folder/(std::to_string(legacy)+"_"+std::to_string(i)+".obj"),frame.bones,frame.muscles);
            }
        }
    }
    return true;
}

// Post-process the new state at the seven legacy rotations. This is a
// geometry comparison only, not another equilibrium or control strategy.
void matchedAngles(ShoulderVolume &system,const path &folder) {
    create_directories(folder);
    std::cout<<"trial,frame,angle_deg,old_bone,old_muscle,matched_bone,matched_muscle\n";
    for (int trial=0;trial<3;++trial) {
        S::State a,b;
        a.q[S::arm]=b.q[S::arm]=system.model.neutralArm;
        S::Input u;
        if (trial==1) u.hand_kg=2;
        if (trial==2) u.drive[0]=.35;
        double pi=std::acos(-1.);
        for (int i=-360;i<=300;++i) {
            double t=std::sin(std::max(0,i)*pi/600);
            u.arm_rad=100*t*t*pi/180;
            u.collar_rad=.1*u.arm_rad;
            auto old=u;
            old.legacy_inertia=true;
            if (i!=86 && i!=151 && i!=300) {
                a=system.model.step(a,old,1./120);
                b=system.model.step(b,u,1./120);
                continue;
            }
            auto ref=system.step(a,old,1./120);
            system.step(b,u,1./120);
            auto pose=b;
            std::copy_n(a.q.begin(),S::lateral,pose.q.begin());
            auto frame=system.solve(pose);
            std::cout<<trial<<','<<i<<','<<pose.q[S::arm]*180/pi<<','<<ref.bone_crossings
                     <<','<<ref.muscle_crossings<<','<<frame.bone_crossings<<','<<frame.muscle_crossings<<std::endl;
            save(folder/(std::to_string(trial)+"_"+std::to_string(i)+".obj"),frame.bones,frame.muscles);
        }
    }
}
int main(int argc,char **argv) {
    ShoulderVolume system({},Side::right);
    if(argc>1) create_directories(argv[1]);
    std::cout<<"frame,arm_deg,volume_error,bone_mm,muscle_mm,bone_faces,muscle_faces,slip_mm,contacts,fascia_reaction_N,feedback_arm_deg,before_bone_faces,before_muscle_faces,max_correction_mm\n";
    for (int trial=0;trial<(argc>1?3:1);++trial) {
        S::State state;
        state.q[S::arm]=system.model.neutralArm;
        S::Input u;
        if(trial==1) u.hand_kg=2;
        if(trial==2) u.drive[0]=.35;
        double pi=std::acos(-1.);
        for(int i=-360;i<=300;++i) {
            double a=std::sin(std::max(i,0)*pi/600);
            u.arm_rad=100*a*a*pi/180;
            u.collar_rad=.1*u.arm_rad;
            auto predicted=system.model.step(state,u,1./120);
            if(i!=86 && i!=151 && i!=300) {
                state=predicted;
                continue;
            }
            auto frame=system.step(state,u,1./120);
            std::string key=std::to_string(trial)+"_"+std::to_string(i);
            std::cout<<key<<','<<state.q[S::arm]*180/pi<<','<<frame.volume_error<<','<<frame.bone_depth_mm
                     <<','<<frame.muscle_depth_mm<<','<<frame.bone_crossings<<','<<frame.muscle_crossings
                     <<','<<frame.slip_mm<<','<<frame.contacts<<','<<frame.reaction[S::fascia]
                     <<','<<(state.q[S::arm]-predicted.q[S::arm])*180/pi
                     <<','<<frame.routed_bone_crossings<<','<<frame.routed_muscle_crossings
                     <<','<<frame.max_correction_mm<<std::endl;
            if (!validFan(frame.deltoid_fan) || !validCuff(frame) || !validSepta(frame) ||
                !(frame.volume_error<.001 && frame.max_correction_mm<20) ||
                frame.bone_crossings>=frame.routed_bone_crossings ||
                frame.muscle_crossings>=frame.routed_muscle_crossings ||
                !std::isfinite(state.q[S::arm]) || state.q[S::arm]==predicted.q[S::arm]) {
                std::cerr<<"Shoulder volume regression at "<<key<<std::endl;
                return 1;
            }
            for (double force:frame.reaction) if (!std::isfinite(force)) return 1;
            if (argc==1 && i==151) {
                auto next=state;
                auto follow=system.step(next,u,1./120,&frame);
                if (!(follow.volume_error<.001 && follow.bone_crossings<frame.routed_bone_crossings))
                    return 1;
            }
            if(argc>1) {
                auto prefix=(path(argv[1])/key).string();
                save(prefix+"_before.obj",frame.bones,frame.routed);
                save(prefix+".obj",frame.bones,frame.muscles);
                saveFascia(prefix+"_fascia.obj",frame);
            }
        }
    }
}
