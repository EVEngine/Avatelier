#include "avatelier/body/shoulder_volume.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cmath>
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
int main(int argc,char **argv) {
    ShoulderVolume system({},Side::right);
    if(argc>1) create_directories(argv[1]);
    std::cout<<"frame,arm_deg,volume_error,bone_mm,muscle_mm,bone_faces,muscle_faces,slip_mm,contacts\n";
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
            state=system.model.step(state,u,1./120);
            if(i!=86 && i!=151 && i!=300) continue;
            auto frame=system.solve(state);
            std::string key=std::to_string(trial)+"_"+std::to_string(i);
            std::cout<<key<<','<<state.q[S::arm]*180/pi<<','<<frame.volume_error<<','<<frame.bone_depth_mm
                     <<','<<frame.muscle_depth_mm<<','<<frame.bone_crossings<<','<<frame.muscle_crossings
                     <<','<<frame.slip_mm<<','<<frame.contacts<<std::endl;
            if(argc>1) {
                auto prefix=(path(argv[1])/key).string();
                save(prefix+"_before.obj",frame.bones,frame.routed);
                save(prefix+".obj",frame.bones,frame.muscles);
                save(prefix+"_fascia.obj",{},frame.fascia);
            }
        }
    }
}
