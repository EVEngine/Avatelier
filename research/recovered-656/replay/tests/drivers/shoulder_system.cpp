#include <fstream>
#include "avatelier/body/spatial_shoulder.hpp"
#include "avatelier/body/shoulder_system.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace avatelier;
using S = ShoulderSystem;
using State = S::State;
constexpr double rad = std::acos(-1.)/180;

void check(bool ok) {
    if (!ok) throw std::runtime_error("coupled shoulder regression");
}

State settle(const S &system, S::Input u, int fps) {
    State s;
    for (int i=0; i<fps*3; ++i) s = system.step(s,u,1./fps);
    return s;
}

// Export independent rigid bone meshes plus the three-point muscle paths in metres.
int snapshot(const std::string &path) {
    using M=SpatialShoulder;
    M model({},Side::right);
    M::Vector q{};
    for (int i=0;i<M::lateral;++i) {
        if (!(std::cin>>q[i])) return 2;
        q[i]*=rad;
    }
    std::ofstream out(path);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    size_t first=1;
    auto vertex=[&](PointMm p){out<<"v "<<p.x*.001<<' '<<p.y*.001<<' '<<p.z*.001<<'\n';};
    for (const auto &p:anatomy_geometry({})) {
        if (p.tissue!=Tissue::bone || !p.name.ends_with(".R")) continue;
        M::Segment segment;
        if (p.name.starts_with("rib")) segment=M::chest;
        else if (p.name=="clavicle.R") segment=M::clavicle;
        else if (p.name.starts_with("humer")) segment=M::humerus;
        else if (p.name.starts_with("scapul") || p.name=="acromion.R" || p.name=="glenoid.R" ||
                 p.name=="coracoid.R") segment=M::scapula;
        else continue;
        out<<"o "<<p.name<<'\n';
        for (size_t i=0;i<p.xyz.size();i+=3)
            vertex(model.transform(q,segment,{1000.*p.xyz[i],1000.*p.xyz[i+1],1000.*p.xyz[i+2]}));
        for (auto [a,b,c]:p.triangles) out<<"f "<<first+a<<' '<<first+b<<' '<<first+c<<'\n';
        first+=p.xyz.size()/3;
    }
    auto g=model.geometry(q);
    const char *names[]={"deltoid","supraspinatus","trapezius","serratus"};
    for(int m=0;m<4;++m) {
        out<<"o "<<names[m]<<".R\n";
        for(auto point:g.path[m]) vertex(point);
        out<<"l "<<first<<' '<<first+1<<' '<<first+2<<'\n';
        first+=3;
    }
    return 0;
}

int spatialStream() {
    using M=SpatialShoulder;
    M system({},Side::right);
    M::State s;
    s.q[M::arm]=system.neutralArm;
    double dt;
    S::Input u;
    std::cout<<"thorax_deg,collar_deg,blade_deg,arm_deg,protraction_deg,yaw_deg,tilt_deg,"
                "deltoid_mm,cuff_mm,trapezius_mm,serratus_mm,fascia_mm,"
                "deltoid_N,cuff_N,trapezius_N,serratus_N,tip_clearance_mm,deltoid_arm_mm,head_lateral_mm,head_superior_mm,head_anterior_mm,head_gap_mm,contact_N,capsule_N\n";
    while (std::cin>>dt) {
        if (!(std::cin>>u.arm_rad>>u.collar_rad>>u.hand_kg>>u.fascia_scale)) return 2;
        for (auto &a:u.drive) if (!(std::cin>>a)) return 2;
        if (plane && !(std::cin>>u.frontal_share)) return 2;
        s=system.step(s,u,dt);
        for(int i=0;i<M::size;++i) if (i<M::lateral || i>=M::fibre)
            std::cout<<(i?",":"")<<s.q[i]*(i<M::lateral?1/rad:1000.);
        for(auto t:s.tension) std::cout<<','<<t;
        auto q=s.q;
        q[M::arm]+=1e-5;
        auto hi=system.geometry(q);
        q[M::arm]-=2e-5;
        auto lo=system.geometry(q);
        std::cout<<','<<system.geometry(s.q).clearance*1000<<','<<(lo.length[0]-hi.length[0])*5e7;
        for (int i=M::lateral;i<=M::anterior;++i) std::cout<<','<<1000*s.q[i];
        std::cout<<','<<s.head_gap_mm<<','<<s.contact_N<<','<<s.capsule_N<<'\n';
    }
    return std::cin.eof()?0:2;
}

void testJoint() {
    using M=SpatialShoulder;
    auto sweep=[](Side side,int fps,bool fixed) {
        M model({},side);
        M::State state;
        state.q[M::arm]=model.neutralArm;
        M::Input input;
        input.fixed_head=fixed;
        input.cuff_drive.fill(.35);
        double maximum=0,force=0;
        for (int i=0;i<4*fps;++i) {
            input.arm_rad=.9-.85*std::cos(i*1.57/fps);
            input.collar_rad=.1*input.arm_rad;
            input.hand_kg=i>fps && i<3*fps?2:0;
            state=model.step(state,input,1./fps);
            auto &q=state.q;
            double offset=std::hypot(q[M::lateral],q[M::superior],q[M::anterior]);
            check(state.head_gap_mm>0 && offset<.005);
            maximum=std::max(maximum,offset);
            force=std::max(force,state.contact_N);
        }
        check(fixed ? maximum==0 && force==0 : maximum>.001 && force>0);
        return maximum;
    };
    sweep(Side::right,120,true);
    auto normal=sweep(Side::right,120,false);
    check(std::abs(normal-sweep(Side::left,120,false))<.0001);
    for (int fps:{60,240}) check(std::abs(normal-sweep(Side::right,fps,false))<.0001);
}

void testSpatial() {
    using M=SpatialShoulder;
    M model({},Side::right);
    M::State start;
    start.q[M::arm]=model.neutralArm;
    auto g=model.geometry(start.q);
    auto raised=start.q;
    raised[M::arm]=80*rad;
    auto lever=[&](M::Vector q) {
        q[M::arm]+=1e-5;
        double hi=model.geometry(q).length[0];
        q[M::arm]-=2e-5;
        return (model.geometry(q).length[0]-hi)/2e-5;
    };
    check(std::abs(lever(raised)-lever(start.q))>1e-4);
    raised[M::protraction]=.15;
    check(std::abs(model.geometry(raised).path[0][0].z-g.path[0][0].z)>1);
    check(M::activeGain(1,0)>M::activeGain(.7,0));
    check(M::activeGain(1,-1)>1 && M::activeGain(1,1)<1);
    auto run=[&](S::Input u,int fps) {
        auto s=start;
        for (int i=0;i<fps*2;++i) {
            s=model.step(s,u,1./fps);
            for (auto tension:s.tension) check(tension>=0 && std::isfinite(tension));
        }
        return s;
    };
    S::Input u{55*rad,5*rad};
    auto base=run(u,120);
    auto gravity=u;
    gravity.body_kg=70;
    auto normal=model.step(start,gravity,1./120);
    gravity.body_kg=35;
    auto half=model.step(start,gravity,1./120);
    check(std::abs(normal.limb_kg-3.5)<1e-8 && normal.inertia_kgm2>0);
    check(std::abs(half.inertia_kgm2*2-normal.inertia_kgm2)<1e-9);
    check(std::abs(half.gravity_Nm*2-normal.gravity_Nm)<1e-9);
    gravity.body_kg=70;
    gravity.free_arm=true;
    auto release=start;
    release.q[M::arm]=60*rad;
    release.q[M::blade]=15*rad;
    check(model.step(release,gravity,1./120).gravity_Nm<0);
    for (int i=0;i<600;++i) release=model.step(release,gravity,1./120);
    check(std::abs(release.q[M::arm]+release.q[M::thorax])<3*rad);
    check(std::abs(release.velocity[M::arm])<.01);

    u.hand_kg=2;
    auto heavy=run(u,120);
    check(heavy.q[M::arm]<base.q[M::arm] && std::abs(heavy.q[M::fascia]-base.q[M::fascia])>1e-6);
    u.hand_kg=0;
    u.drive[0]=.35;
    auto active=run(u,120), fine=run(u,240);
    check(active.tension[0]>1 && std::abs(active.tension[0]-fine.tension[0])<.5);
    check(active.q[M::arm]>base.q[M::arm]);
    u.fascia_scale=4;
    check(std::abs(run(u,120).q[M::blade]-active.q[M::blade])>1e-5);
}

int main(int argc, char **argv) {
    if (argc==3 && std::string(argv[1])=="--snapshot") return snapshot(argv[2]);
    if (argc==2 && std::string(argv[1])=="--spatial") return spatialStream();
    auto rig = evaluate_body({}).skeleton;
    S system(rig, Side::right);
    if (argc==1) {
        testSpatial();
        testJoint();
        check(settle(system,{},120).q == S::Vector{});
        S::Input u{65*rad,6*rad};
        auto base = settle(system,u,120);
        auto fine = settle(system,u,240);
        for (int i=0;i<S::size;++i) check(std::abs(fine.q[i]-base.q[i])<1e-4);
        auto mirror = settle(S(rig,Side::left),u,120);
        check(std::abs(base.q[S::arm]-mirror.q[S::arm])<1e-6);
        u.hand_kg=2;
        auto load=settle(system,u,120);
        check(load.q[S::arm]<base.q[S::arm] && std::abs(load.q[S::fascia]-base.q[S::fascia])>1e-6);
        u.hand_kg=0;
        u.drive[S::deltoid]=.35;
        check(settle(system,u,120).q[S::arm]>base.q[S::arm]);
        u.drive={};
        u.fascia_scale=4;
        check(std::abs(settle(system,u,120).q[S::blade]-base.q[S::blade])>1e-5);
        u.fascia_scale=0;
        check(settle(system,u,120).q[S::fascia]==0);
        return 0;
    }
    if (argc!=2 || std::string(argv[1])!="--stream") return 2;
    State s;
    double dt;
    S::Input u;
    std::cout<<"thorax_deg,collar_deg,blade_deg,arm_deg,deltoid_mm,cuff_mm,trapezius_mm,serratus_mm,fascia_mm\n";
    while (std::cin>>dt) {
        if (!(std::cin>>u.arm_rad>>u.collar_rad>>u.hand_kg>>u.fascia_scale)) return 2;
        for (auto &a:u.drive) if (!(std::cin>>a)) return 2;
        s=system.step(s,u,dt);
        for(int i=0;i<S::size;++i) std::cout<<(i?",":"")<<s.q[i]*(i<S::fibre?1/rad:1000.);
        std::cout<<'\n';
    }
    return std::cin.eof()?0:2;
}
