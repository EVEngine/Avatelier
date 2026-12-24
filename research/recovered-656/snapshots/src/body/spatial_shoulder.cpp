#include "avatelier/body/spatial_shoulder.hpp"
#include "field_math.hpp"
#include <stdexcept>
#include <numeric>

namespace avatelier {
using namespace field;
namespace {
P rz(P p,double a) { return {p.x*cos(a)-p.y*sin(a),p.y*cos(a)+p.x*sin(a),p.z}; }
P ry(P p,double a) { return {p.x*cos(a)+p.z*sin(a),p.y,p.z*cos(a)-p.x*sin(a)}; }
P rx(P p,double a) { return {p.x,p.y*cos(a)-p.z*sin(a),p.z*cos(a)+p.y*sin(a)}; }
}
SpatialShoulder::SpatialShoulder(const BodyRecipe &recipe, Side side) {
    auto rig=evaluate_body(recipe).skeleton;
    rest=shoulder_pose(rig,side,0).rest;
    sign=side==Side::left?1:-1;
    scale=rig.at("crown").world_mm.y/1750.;
    std::string suffix=sign>0?".L":".R";
    root=rig.at("upper_chest").world_mm;
    wrist=rig.at("wrist"+suffix).world_mm;
    auto axis=rig.at("elbow"+suffix).world_mm-rest.glenoid;
    neutralArm=atan2(sign*axis.x,-axis.y);
    auto parts=anatomy_geometry(recipe);
    const char *names[]={"deltoid_lateral","supraspinatus","trapezius_upper","serratus_anterior_rib7"};
    for (int m=0;m<4;++m) {
        auto it=std::find_if(parts.begin(),parts.end(),[&](auto &p){return p.name==names[m]+suffix;});
        if (it==parts.end()) throw std::runtime_error("missing muscle path");
        auto &p=*it;
        size_t n=p.xyz.size()/3;
        if (p.sheetColumns) {
            // Central longitudinal fibre on the mid-surface of the upper sheet.
            size_t w=p.sheetColumns, row=(n/2/w)/2;
            for (size_t i=0;i<3;++i) {
                size_t k=row*w+i*(w-1)/2;
                anchors[m][i]=(read(p,k)+read(p,k+n/2))*.5;
            }
        } else {
            if (n<26 || (n-2)%24) throw std::runtime_error("unexpected muscle loft");
            P via{};
            size_t start=1+24*((n-2)/24/2);
            for (size_t j=0;j<24;++j) via=via+read(p,start+j)*(1./24);
            anchors[m]={read(p,0),via,read(p,n-1)};
        }
    }
    for (auto &p:parts)
        if (p.name.starts_with("rib") && p.name.ends_with(suffix))
            for (size_t j=0;j<p.xyz.size()/3;++j)
                if (auto r=read(p,j);r.z<0) ribs.push_back(r);
    if (ribs.empty()) throw std::runtime_error("missing rib wall");
    Vector q{};
    q[arm]=neutralArm;
    neutral=geometry(q);
}

PointMm SpatialShoulder::transform(const Vector &q,Segment bone,P point) const {
    auto trunk=[&](P p){return root+rz(p-root,sign*q[thorax]);};
    auto cl=[&](P p){return rest.sternum+ry(rz(p-rest.sternum,sign*q[collar]),-sign*q[protraction]);};
    auto sc=[&](P p){return cl(rest.acromion)+ry(rx(rz(p-rest.acromion,sign*q[blade]),q[tilt]),sign*q[yaw]);};
    if (bone==chest) return trunk(point);
    if (bone==clavicle) return trunk(cl(point));
    if (bone==scapula) return trunk(sc(point));
    return trunk(sc(rest.glenoid)+rz(point-rest.glenoid,sign*(q[arm]-neutralArm)));
}

SpatialShoulder::Geometry SpatialShoulder::geometry(const Vector &q) const {
    Geometry out{};
    out.wrist=transform(q,humerus,wrist);
    for (int m=0;m<4;++m) {
        Segment a=m<2?scapula:chest, b=m<2?humerus:scapula;
        const auto &[origin,via,insertion]=anchors[m];
        auto &p=out.path[m];
        p={transform(q,a,origin),(transform(q,a,via)+transform(q,b,via))*.5,transform(q,b,insertion)};
        if (m<2) {
            // Radial guide around the head; preserve the bind belly offset
            // instead of allowing two rotating frames to collapse the guide.
            auto center=transform(q,scapula,rest.glenoid);
            p[1]=center+unit(p[1]-center)*std::max(22*scale,len(via-rest.glenoid));
        }
        out.length[m]=.001*(len(p[1]-p[0])+len(p[2]-p[1]));
    }
    auto tip=root+rz(transform(q,scapula,rest.inferior)-root,-sign*q[thorax]);
    out.clearance=1e6;
    for (auto r:ribs) {
        auto d=r-tip;
        out.clearance=std::min(out.clearance,.001*(d.z+(d.x*d.x+d.y*d.y)/(36*scale)));
    }
    return out;
}

double SpatialShoulder::activeGain(double ratio,double rate) {
    // Bell-shaped active length curve, bounded concentric/eccentric gain.
    double x=(ratio-1)/.45, v=std::clamp(rate/8.,-1.,1.);
    return exp(-x*x)*(v>=0?(1-v)/(1+3*v):1-.5*v/(.2-v));
}

SpatialShoulder::State SpatialShoulder::step(const State &prev,const Input &u,double dt) const {
    if (!(dt>0 && dt<=.04 && u.hand_kg>=0 && u.fascia_scale>=0 &&
          std::isfinite(u.arm_rad+u.collar_rad+u.hand_kg+u.fascia_scale)))
        throw std::invalid_argument("spatial shoulder input");
    State next=prev;
    auto g=geometry(prev.q);
    std::array<Vector,4> extension{};
    Vector gap{};
    std::array<P,size> hand{};
    constexpr double h=1e-5;
    for (int i=0;i<fibre;++i) {
        auto q=prev.q;
        q[i]+=h;
        auto hi=geometry(q);
        q[i]-=2*h;
        auto lo=geometry(q);
        for (int m=0;m<4;++m) extension[m][i]=(hi.length[m]-lo.length[m])/(2*h);
        gap[i]=(hi.clearance-lo.clearance)/(2*h);
        hand[i]=(hi.wrist-lo.wrist)*(.001/(2*h));
    }
    auto inner=[](const Vector &a,const Vector &b){return std::inner_product(a.begin(),a.end(),b.begin(),0.);};
    constexpr Vector mass{2,.04,.09,.24,.045,.045,.045,.12,.07,.13,.11,.06};
    constexpr Vector drag{9,.9,1.1,3.5,.8,.8,.8,22,16,22,20,14};
    std::array<Vector,size> base{};
    Vector load{};
    for (int i=0;i<size;++i) {
        base[i][i]=mass[i]/(dt*dt)+drag[i]/dt;
        load[i]=base[i][i]*prev.q[i]+mass[i]*prev.velocity[i]/dt-u.hand_kg*9.81*hand[i].y;
        for (int j=0;j<size;++j) {
            double k=u.hand_kg*dot(hand[i],hand[j])/(dt*dt);
            base[i][j]+=k;
            load[i]+=k*(prev.q[j]+dt*prev.velocity[j]);
        }
    }
    Fibres slack{};
    constexpr Fibres peak{230,95,140,160};
    for (int m=0;m<4;++m) {
        if (!(u.drive[m]>=0 && u.drive[m]<=1)) throw std::invalid_argument("drive");
        next.activation[m]+=(u.drive[m]-prev.activation[m])*(-std::expm1(-dt/.045));
        double opt=.75*neutral.length[m];
        load[fibre+m]+=peak[m]*next.activation[m]*activeGain(1-prev.q[fibre+m]/opt,prev.velocity[fibre+m]/opt);
        slack[m]=neutral.length[m]-g.length[m]+inner(extension[m],prev.q);
        extension[m][fibre+m]=1;
    }
    // Local active set for tension-only tendons and unilateral rib support.
    double floor=std::min(.002*scale,neutral.clearance);
    double bound=floor-g.clearance+inner(gap,prev.q);
    auto active=[&](const Vector &q) {
        int mask=inner(gap,q)<bound?16:0;
        for (int m=0;m<4;++m) if (inner(extension[m],q)>slack[m]) mask|=1<<m;
        return mask;
    };
    for (int pass=0;pass<12;++pass) {
        auto matrix=base;
        auto rhs=load;
        auto spring=[&](Vector j,double k,double target=0.) {
            for (int i=0;i<size;++i) {
                rhs[i]+=k*j[i]*target;
                for (int r=0;r<size;++r) matrix[i][r]+=k*j[i]*j[r];
            }
        };
        spring({1},180);
        spring({0,1},28,u.collar_rad);
        spring({0,0,0,1},95,u.arm_rad);
        spring({0,-1,1},12);
        spring({0,0,1,-.32},21,-.32*neutralArm);
        spring({0,0,-.12,0,1},12);
        spring({0,0,.15,0,0,1},9);
        spring({0,0,.24,0,0,0,1},9);
        int mask=active(next.q);
        if (mask&16) spring(gap,30000,bound);
        spring(gap,750,bound+neutral.clearance-floor);
        for (int m=0;m<4;++m) {
            if (mask&(1<<m)) spring(extension[m],12000,slack[m]);
            Vector j{};
            j[fibre+m]=1;
            spring(j,2400);
            j[fascia]=-1;
            spring(j,1100*u.fascia_scale);
        }
        Vector bed{};
        bed[fascia]=1;
        bed[blade]=-.016;
        spring(bed,1800*u.fascia_scale);
        if (active(next.q)==mask) {
            for (int m=0;m<4;++m)
                next.tension[m]=12000*std::max(0.,inner(extension[m],next.q)-slack[m]);
            return next;
        }
    }
    throw std::runtime_error("shoulder active set failed to converge");
}
}
