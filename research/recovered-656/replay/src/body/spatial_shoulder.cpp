#include "avatelier/body/spatial_shoulder.hpp"
#include "field_math.hpp"
#include "cuff_footprint.hpp"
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
    // Approximate adult segment fractions, proximal COM fractions and
    // radii of gyration. The arm is articulated at the shoulder only.
    P elbow=rig.at("elbow"+suffix).world_mm;
    P fore=wrist-elbow, palm=unit(fore)*(189*scale);
    limb={{{rest.glenoid+axis*.436,.028,.322*len(axis)*.001},
           {elbow+fore*.430,.016,.303*len(fore)*.001},
           {wrist+palm*.506,.006,.297*len(palm)*.001}}};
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
    auto bladeMesh=std::find_if(parts.begin(),parts.end(),[&](auto &p){return p.name=="scapula"+suffix;});
    if (bladeMesh==parts.end()) throw std::runtime_error("missing scapula");
    const char *extra[]={"infraspinatus","teres_minor","subscapularis"};
    for (int i=0;i<3;++i) {
        auto it=std::find_if(parts.begin(),parts.end(),[&](auto &p){return p.name==extra[i]+suffix;});
        if (it==parts.end()) throw std::runtime_error("missing cuff");
        auto m=*it;
        cuffFootprint(m,*bladeMesh,i);
        for (int j=0;j<3;++j) {
            P a=read(m,j==1?0:1+6*j), b=read(m,145);
            cuff[i][j]={a,b,.001*len(b-a)};
        }
    }
    for (auto &p:parts)
        if (p.name.starts_with("rib") && p.name.ends_with(suffix))
            for (size_t j=0;j<p.xyz.size()/3;++j)
                if (auto r=read(p,j);r.z<0) ribs.push_back(r);
    if (ribs.empty()) throw std::runtime_error("missing rib wall");
    // For each glenoid triangle, the plane through its closest point
    // to the neutral centre supports the whole triangle. Offset by the
    // head radius to obtain conservative, unilateral clearance constraints.
    for (auto &part:parts) if (part.name=="glenoid"+suffix) {
        for (auto face:part.triangles) {
            P v[3];
            for (int i=0;i<3;++i) v[i]=read(part,face[i])-rest.glenoid;
            P n=unit(cross(v[1]-v[0],v[2]-v[0]));
            P projection=n*dot(n,v[0]), closest=v[0];
            bool inside=len(n)>.9;
            for (int i=0;i<3;++i) {
                P a=v[i], e=v[(i+1)%3]-a;
                if (dot(cross(e,projection-a),n)<0) inside=false;
                P p=a+e*std::clamp(-dot(a,e)/std::max(1e-12,dot(e,e)),0.,1.);
                if (len(p)<len(closest)) closest=p;
            }
            if (inside) closest=projection;
            P dir=unit(closest);
            Vector j{};
            j[lateral]=sign*dir.x; j[superior]=dir.y; j[anterior]=dir.z;
            double distance=.001*(len(closest)-20*scale);
            if (distance<.012*scale) cup.push_back({j,distance});
        }
    }
    if (cup.empty()) throw std::runtime_error("missing glenoid contact");
    // A symmetric set of slack capsule fibres around the joint.
    for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) for (int z=-1;z<=1;++z) {
        if (!x && !y && !z) continue;
        double d=std::sqrt(x*x+y*y+z*z);
        Vector j{};
        j[lateral]=x/d; j[superior]=y/d; j[anterior]=z/d;
        capsule.push_back({j,.0015*scale});
    }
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
    return trunk(sc(rest.glenoid+P{sign*q[lateral],q[superior],q[anterior]}*1000)+rz(point-rest.glenoid,sign*(q[arm]-neutralArm)));
}

SpatialShoulder::Geometry SpatialShoulder::geometry(const Vector &q) const {
    Geometry out{};
    out.wrist=transform(q,humerus,wrist);
    for (int m=0;m<4;++m) {
        Segment a=m<2?scapula:chest, b=m<2?humerus:scapula;
        const auto &[origin,via,insertion]=anchors[m];
        auto &p=out.path[m];
        p={transform(q,a,origin),(transform(q,a,via)+transform(q,b,via))*.5,transform(q,b,insertion)};
        if (m==0) {
            // The lateral belly rides on the shaft. Keep its measured
            // transverse offset as the humerus rotates beneath the roof.
            p[1]=transform(q,humerus,via);
        } else if (m==1) {
            // Radial guide around the head; preserve the bind belly offset
            // instead of allowing two rotating frames to collapse the guide.
            auto center=transform(q,humerus,rest.glenoid);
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

SpatialShoulder::State SpatialShoulder::step(const State &prev,const Input &u,double dt,const Vector &surfaceLoad) const {
    if (!(dt>0 && dt<=.04 && u.hand_kg>=0 && u.fascia_scale>=0 &&
          std::isfinite(u.arm_rad+u.collar_rad+u.hand_kg+u.fascia_scale)))
        throw std::invalid_argument("spatial shoulder input");
    if (!(u.body_kg>=0 && std::isfinite(u.body_kg))) throw std::invalid_argument("body mass");
    State next=prev;
    next.limb_kg=next.gravity_Nm=next.inertia_kgm2=0;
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
    Vector mass{2,.04,.09,.24,.045,.045,.045,1.2,1.2,1.2,.12,.07,.13,.11,.06};
    if (!u.legacy_inertia) mass[arm]=mass[lateral]=mass[superior]=mass[anterior]=0;
    constexpr Vector drag{9,.9,1.1,3.5,.8,.8,.8,105,105,105,22,16,22,20,14};
    std::array<Vector,size> base{};
    Vector load{};
    for (int i=0;i<size;++i) {
        base[i][i]=mass[i]/(dt*dt)+drag[i]/dt;
        load[i]=surfaceLoad[i]+base[i][i]*prev.q[i]+mass[i]*prev.velocity[i]/dt-u.hand_kg*9.81*hand[i].y;
        for (int j=0;j<size;++j) {
            double k=u.hand_kg*dot(hand[i],hand[j])/(dt*dt);
            base[i][j]+=k;
            load[i]+=k*(prev.q[j]+dt*prev.velocity[j]);
        }
    }
    // Each centre contributes JᵀmJ and Jᵀm(g - Jdot*v). The arm rotates
    // about world Z by thorax + arm, including the segment spin inertia.
    if (!u.legacy_inertia) {
        const double body=u.body_kg>0 ? u.body_kg : 70*scale*scale*scale;
        Vector plus=prev.q, minus=prev.q;
        constexpr double eps=1e-4;
        for (int i=0;i<fibre;++i) {
            plus[i]+=eps*prev.velocity[i];
            minus[i]-=eps*prev.velocity[i];
        }
        auto convective=[&](P p) {
            auto at=[&](const Vector &q){return transform(q,humerus,p);};
            return (at(plus)+at(minus)-at(prev.q)*2)*(.001/(eps*eps));
        };
        P wristAcc=convective(wrist);
        for (int i=0;i<fibre;++i) load[i]-=u.hand_kg*dot(hand[i],wristAcc);
        for (auto &segment:limb) {
            double kg=body*segment.fraction;
            next.limb_kg+=kg;
            P centre=segment.centre;
            P acc=P{0,-9.81,0}-convective(centre);
            std::array<P,fibre> jac{};
            for (int i=0;i<fibre;++i) {
                auto q=prev.q;
                q[i]+=h;
                auto p=transform(q,humerus,centre);
                q[i]-=2*h;
                jac[i]=(p-transform(q,humerus,centre))*(.001/(2*h));
            }
            next.gravity_Nm-=9.81*kg*jac[arm].y;
            for (int i=0;i<fibre;++i) {
                load[i]+=kg*dot(jac[i],acc);
                for (int j=0;j<fibre;++j) {
                    double inertia=kg*dot(jac[i],jac[j]);
                    if ((i==thorax || i==arm) && (j==thorax || j==arm))
                        inertia+=kg*segment.gyration_m*segment.gyration_m;
                    if (i==arm && j==arm) next.inertia_kgm2+=inertia;
                    base[i][j]+=inertia/(dt*dt);
                    load[i]+=inertia*(prev.q[j]+dt*prev.velocity[j])/(dt*dt);
                }
            }
        }
    }
    // Effective peak forces (N), experimental. Three lines of action per
    // footprint apply equal/opposite loads by virtual work on both bones.
    constexpr double cuffPeak[]={85,40,110};
    if (!(u.cuff_damping>=0 && std::isfinite(u.cuff_damping)))
        throw std::invalid_argument("cuff damping");
    for (int m=0;m<3;++m) {
        if (!(u.cuff_drive[m]>=0 && u.cuff_drive[m]<=1)) throw std::invalid_argument("cuff drive");
        double &a=next.cuff_activation[m];
        a+=(u.cuff_drive[m]-a)*(-std::expm1(-dt/.045));
        next.cuff_force[m]=0;
        if (!a) continue;
        for (auto &line:cuff[m]) {
            auto length=[&](const Vector &q) {
                return .001*len(transform(q,humerus,line.insertion)-transform(q,scapula,line.origin));
            };
            Vector jac{};
            for (int j=blade;j<fibre;++j) {
                auto q=prev.q;
                q[j]+=h;
                double high=length(q);
                q[j]-=2*h;
                jac[j]=(high-length(q))/(2*h);
            }
            double force=a*cuffPeak[m]/3*activeGain(length(prev.q)/line.rest,-inner(jac,prev.velocity)/line.rest);
            next.cuff_force[m]+=force;
            for (int j=blade;j<fibre;++j) load[j]-=force*jac[j];
        }
    }
    // Opposing cuff recruitment resists relative angular velocity. The
    // translational response also receives the line-of-action loads.
    double co=std::min(next.cuff_activation[2],.5*(next.cuff_activation[0]+next.cuff_activation[1]));
    double viscosity=4.*co*u.cuff_damping/dt;
    for (auto i:{arm,blade}) {
        auto j=i==arm?blade:arm;
        base[i][i]+=viscosity;
        base[i][j]-=viscosity;
        load[i]+=viscosity*(prev.q[i]-prev.q[j]);
    }
    Fibres slack{};
    constexpr Fibres peak{230,95,140,160};
    for (int m=0;m<4;++m) {
        if (!(u.drive[m]>=0 && u.drive[m]<=1)) throw std::invalid_argument("drive");
        next.activation[m]+=(u.drive[m]-prev.activation[m])*(-std::expm1(-dt/.045));

        slack[m]=neutral.length[m]-g.length[m]+inner(extension[m],prev.q);
        extension[m][fibre+m]=1;
    }
    // Recruit different capsule directions with glenohumeral elevation.
    // Linearize the slack length and include the reciprocal angular torque.
    auto bands=capsule;
    if (!u.legacy_inertia) {
        double theta=prev.q[arm]-prev.q[blade];
        for (auto &band:bands) {
            double k=.00045*scale*band.normal[superior];
            double slope=-k*std::sin(theta);
            band.limit+=k*std::cos(theta)-slope*theta;
            band.normal[arm]=-slope;
            band.normal[blade]=slope;
        }
    }
    // Local active set for tension-only tendons and unilateral rib support.
    double floor=std::min(.002*scale,neutral.clearance);
    double bound=floor-g.clearance+inner(gap,prev.q);
    auto active=[&](const Vector &q) {
        int mask=inner(gap,q)<bound?16:0;
        for (int m=0;m<4;++m) if (inner(extension[m],q)>slack[m]) mask|=1<<m;
        return mask;
    };
    for (int pass=0;pass<64;++pass) {
        auto guess=next.velocity;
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
        if (!u.free_arm) spring({0,0,0,1},95,u.arm_rad);
        if (next.tracking) {
            // Residual torque from unmodelled girdle fibres. Keep the
            // blade coupled to the solved arm, including reciprocal load.
            spring({0,1},210,u.collar_rad);
            spring({0,0,1,-activeRhythm},110,-activeRhythm*neutralArm);
        }
        spring({0,-1,1},12);
        spring({0,0,1,-.32},21,-.32*neutralArm);
        spring({0,0,-.12,0,1},12);
        spring({0,0,.15,0,0,1},9);
        spring({0,0,.24,0,0,0,1},9);
        int mask=active(next.q);
        if (mask&16) spring(gap,30000,bound);
        spring(gap,750,bound+neutral.clearance-floor);
        for (int m=0;m<4;++m) {
            // Secant through zero speed gives non-negative implicit damping.
            // Iterate until force at the solved velocity matches that secant.
            int i=fibre+m;
            double opt=.75*neutral.length[m], ratio=1-prev.q[i]/opt;
            double strength=peak[m]*next.activation[m];
            double v=std::abs(guess[i])<1e-8 ? 1e-8 : guess[i];
            double iso=strength*activeGain(ratio,0);
            double damping=(iso-strength*activeGain(ratio,v/opt))/v;
            matrix[i][i]+=damping/dt;
            rhs[i]+=iso+damping*prev.q[i]/dt;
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
        bool converged=active(next.q)==mask;
        for (int m=0;m<4;++m)
            if (next.activation[m]>0 && std::abs(next.velocity[fibre+m]-guess[fibre+m])>1e-7)
                converged=false;
        next.head_gap_mm=1e6;
        Vector contact{}, envelope{};
        for (int i=lateral;i<=anterior;++i) envelope[i]=-bedK*next.q[i];
        auto accumulate=[&](const Support &s,double limit,double k,Vector &force) {
            double x=inner(s.normal,next.q)-limit;
            if (!u.fixed_head && (x>0)!=(inner(s.normal,estimate)>limit) && std::abs(x)>1e-10)
                converged=false;
            if (x>0 && !u.fixed_head) for (int i=lateral;i<=anterior;++i)
                force[i]-=k*x*s.normal[i];
        };
        for (auto &s:cup) {
            next.head_gap_mm=std::min(next.head_gap_mm,1000*(s.limit-inner(s.normal,next.q)));
            accumulate(s,s.limit-cartilage,contactK,contact);
        }
        for (auto &s:bands) accumulate(s,s.limit,capsuleK,envelope);
        next.contact_N=std::sqrt(inner(contact,contact));
        next.capsule_N=std::sqrt(inner(envelope,envelope));
        if (converged) {
            for (int m=0;m<4;++m)
                next.tension[m]=12000*std::max(0.,inner(extension[m],next.q)-slack[m]);
            return next;
        }
    }
    throw std::runtime_error("shoulder active set failed to converge");
}
}
