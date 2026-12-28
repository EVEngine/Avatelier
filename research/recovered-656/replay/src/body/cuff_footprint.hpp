#pragma once
#include "field_math.hpp"

namespace avatelier::field {
// Bias the inferior belly away from the infraspinatus as both converge
// on the greater tubercle. Preserve width at the origin, taper distally.
inline double cuffSpread(int index,unsigned row,double radius,double phase) {
    double width=row==1?.45:row==2?.18:.04;
    if (index==1) return radius*(width*std::cos(phase)-(row==1?.24:row==2?.48:.32));
    if (index==0) width*=.66;
    return radius*width*std::cos(phase);
}
// First ring and cap centre form a material footprint on the scapular
// cortex. Choose the near or far face in the bind frame, before any rotation.
inline void cuffFootprint(AnatomyPart &m,const AnatomyPart &blade,int index) {
    if (m.xyz.size()!=146*3) throw std::logic_error("unexpected cuff topology");
    const double side=m.name.ends_with(".R")?-1.:1.;
    const double depth=index==2?1.:-1.;
    const double scale=len(read(m,145)-read(m,0))/(index==1?140.:150.);
    auto seat=[&](P p) {
        double outer=-1e6;
        for (auto [a,b,c]:blade.triangles) {
            P o=read(blade,a),u=read(blade,b)-o,v=read(blade,c)-o;
            double det=cross(u,v).z;
            if (std::abs(det)<1e-8) continue;
            double s=cross(p-o,v).z/det,t=cross(u,p-o).z/det;
            if (s>=0 && t>=0 && s+t<=1)
                outer=std::max(outer,depth*(o+u*s+v*t).z);
        }
        if (outer>-1e5) p.z=depth*(outer+.85*scale);
        return p;
    };
    P origin=read(m,0);
    double radius=(index==1?10.:index==0?20.:24.)*scale;
    P center=origin+P{side*5*scale,0,0};
    write(m,0,seat(center));
    for (unsigned j=0;j<24;++j) {
        double theta=j*std::acos(-1.)/12;
        P p=center+P{side*3*scale*std::sin(theta),radius*std::cos(theta),0};
        write(m,1+j,seat(p));
        for (unsigned row=1;row<=3;++row) {
            unsigned i=1+24*row+j;
            auto q=read(m,i);
            q.y+=cuffSpread(index,row,radius,theta);
            write(m,i,q);
        }
    }
}
}
