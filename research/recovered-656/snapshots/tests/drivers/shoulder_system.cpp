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

int main(int argc, char **argv) {
    auto rig = evaluate_body({}).skeleton;
    S system(rig, Side::right);
    if (argc==1) {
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
