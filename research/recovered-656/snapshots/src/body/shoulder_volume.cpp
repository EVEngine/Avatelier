#include "avatelier/body/shoulder_volume.hpp"
#include "field_math.hpp"
#include <set>
#include <stdexcept>

namespace avatelier {
using namespace field;
namespace {
using S=SpatialShoulder;
using Nodes=std::vector<P>;
using Part=AnatomyPart;
using Edge=std::pair<unsigned,unsigned>;
const char *groups[]={"deltoid_lateral","supraspinatus","trapezius_upper","serratus_anterior_rib7",
                      "deltoid_anterior","deltoid_posterior"};

Nodes points(const Part &m) {
    Nodes v(m.xyz.size()/3);
    for (size_t i=0;i<v.size();++i) v[i]=read(m,i);
    return v;
}
void publish(Part &m,const Nodes &v) {
    for (size_t i=0;i<v.size();++i) write(m,i,v[i]);
}
// Signed volume and its gradients for an oriented closed surface.
double volume(const Part &m,const Nodes &x,Nodes *grad=nullptr) {
    double sum=0;
    for (auto [a,b,c]:m.triangles) {
        P normal=cross(x[b]-x[a],x[c]-x[a]);
        sum+=dot(x[a]-x.front(),normal);
        if (grad) for (auto i:{a,b,c}) (*grad)[i]=(*grad)[i]+normal*(1./6);
    }
    return sum/6;
}
struct Belly {
    Nodes x, shell, goal, normal, offset;
    std::vector<double> free;
    struct Link { unsigned i,j; double fibre, membrane; };
    std::vector<Link> edges;
    double target;
    int channel;

    Belly(const Part &rest,const Part &routed,int id,const S::State &state) :
        x(points(routed)), shell(x), goal(x), normal(x.size()), offset(x.size()), free(x.size(),1),
        channel(id<4?id:0) {
        auto ref=points(rest);
        target=volume(rest,ref);
        if (ref.size()!=x.size() || std::abs(target)<1e-6 || target*volume(routed,x)<=0)
            throw std::runtime_error("invalid routed shoulder volume");
        const unsigned w=rest.sheetColumns;
        if (w) {
            for (size_t i=0;i<x.size();++i)
                if (i%w==0 || i%w==w-1) free[i]=0;
        } else free.front()=free.back()=0;
        std::set<Edge> unique;
        for (auto f:rest.triangles) {
            auto [a,b,c]=f;
            P n=cross(x[b]-x[a],x[c]-x[a]);
            for (auto i:f) normal[i]=normal[i]+n;
            for (int k=0;k<3;++k) unique.emplace(std::minmax(f[k],f[(k+1)%3]));
        }
        for (size_t i=0;i<x.size();++i) {
            normal[i]=unit(normal[i])*(target>0?1.:-1.);
            offset[i]=normal[i]*.7;
            shell[i]=x[i]+offset[i];
        }
        for (auto [i,j]:unique) {
            // Neighbours on consecutive loft rings or along sheet rows
            // represent longitudinal fibres. Keep transverse links passive.
            bool along=w ? j==i+1 && i/w==j/w : j-i==24;
            double restLength=len(ref[j]-ref[i]);
            double shorten=along ? .16*state.activation[channel] : 0;
            edges.push_back({i,j,restLength*(1-shorten),restLength});
        }
    }

    void restore(const Part &m) {
        Nodes g(x.size());
        double error=target-volume(m,x,&g), d=0;
        for (size_t i=0;i<x.size();++i) d+=free[i]*dot(g[i],g[i]);
        if (!(d>0)) throw std::runtime_error("collapsed shoulder mesh");
        for (size_t i=0;i<x.size();++i) x[i]=x[i]+g[i]*(free[i]*error/d);
    }
    void relax(double k,double travel) {
        auto stretch=[&](Nodes &v,unsigned i,unsigned j,double l,double weight) {
            auto delta=v[j]-v[i];
            auto shift=unit(delta)*((len(delta)-l)*weight*.5);
            v[i]=v[i]+shift*free[i];
            v[j]=v[j]-shift*free[j];
        };
        for (auto e:edges) {
            stretch(x,e.i,e.j,e.fibre,.08);
            stretch(shell,e.i,e.j,e.membrane,.2*k);
        }
        for (size_t i=0;i<x.size();++i) {
            if (!free[i]) continue;
            P n=normal[i], d=shell[i]-x[i]-offset[i];
            P shear=d-n*dot(n,d);
            // Normal coupling and bounded tangential slip. Equal and opposite updates.
            P impulse=(n*(.4*dot(d,n))+shear*.07+unit(shear)*(.35*std::max(0.,len(shear)-3.)))*k;
            x[i]=x[i]+impulse+(goal[i]-x[i])*.035;
            P axis=unit(goal.back()-goal.front());
            P tangent=unit(axis-n*dot(axis,n));
            shell[i]=shell[i]-impulse+(goal[i]+offset[i]+tangent*travel-shell[i])*.045;
        }
    }
};
}
ShoulderVolume::ShoulderVolume(const BodyRecipe &r,Side side):
    model(r,side),rig(r),tag(side==Side::left?".L":".R") {
    auto parts=anatomy_geometry(r);
    for (auto name:groups) {
        auto it=std::find_if(parts.begin(),parts.end(),[&](auto &p){return p.name==name+tag;});
        if (it==parts.end()) throw std::runtime_error("missing shoulder component");
        bind.push_back(*it);
    }
}

ShoulderVolume::Frame ShoulderVolume::solve(const S::State &state,double scale) const {
    if (!(scale>=0 && std::isfinite(scale))) throw std::invalid_argument("fascia scale");
    Frame out;
    auto pose=rig.solve();
    // Reuse the anatomical routing solver with the actual coupled segment
    // transforms. All other segments retain their rigid bind relationships.
    for (auto &[name,frame]:pose.frames) {
        auto segment=S::chest;
        if (name=="clavicle"+tag) segment=S::clavicle;
        if (name=="scapula"+tag) segment=S::scapula;
        if (name=="shoulder"+tag || name=="elbow"+tag || name=="ulna"+tag ||
            name=="radius"+tag || name=="wrist"+tag || name=="biceps_join"+tag) segment=S::humerus;
        auto move=[&](P p){return model.transform(state.q,segment,p);};
        P o=move({});
        frame={move({1,0,0})-o,move({0,1,0})-o,move({0,0,1})-o,o};
    }
    auto parts=rig.geometry(pose,false);
    std::vector<Belly> bellies;
    for (size_t i=0;i<bind.size();++i) {
        auto it=std::find_if(parts.begin(),parts.end(),[&](auto &p){return p.name==bind[i].name;});
        if (it==parts.end()) throw std::runtime_error("missing routed muscle");
        out.routed.push_back(*it);
        bellies.emplace_back(bind[i],*it,int(i),state);
    }
    for (auto &m:parts) {
        auto &n=m.name;
        if (m.tissue==Tissue::bone && ((n.ends_with(tag) && (n.starts_with("rib") || n.starts_with("scapul") ||
            n.starts_with("humer") || n.starts_with("acromion") || n.starts_with("glenoid") ||
            n.starts_with("clavicle") || n.starts_with("coracoid"))) || n.starts_with("T") || n=="skull"))
            out.bones.push_back(std::move(m));
    }
    TissueField bones(out.bones);
    out.muscles=out.fascia=out.routed;
    double k=scale/(1+scale);
    for (int pass=0;pass<32;++pass) {
        bool finish=pass==31;
        for (size_t m=0;m<bellies.size();++m) {
            auto &b=bellies[m];
            if (pass<22) b.relax(k,1000*state.q[S::fascia]);
            if (!finish) b.restore(out.muscles[m]);
            publish(out.muscles[m],b.x);
        }
        for (size_t m=0;m<bellies.size();++m) {
            auto &b=bellies[m];
            for (size_t i=0;i<b.x.size();++i) {
                if (!b.free[i]) continue;
                auto hit=bones.sample(b.x[i],.3);
                if (finish) out.bone_depth_mm=std::max(out.bone_depth_mm,-hit.distance_mm);
                else if (hit.distance_mm<.12)
                    b.x[i]=b.x[i]+hit.normal*std::min(2.,.12-hit.distance_mm);
            }
            TissueField surface({&out.muscles[m],1});
            for (size_t n=0;n<bellies.size();++n) if (n!=m) {
                auto &other=bellies[n];
                for (size_t j=0;j<other.x.size();++j) {
                    if (!other.free[j]) continue;
                    auto hit=surface.sample(other.x[j],.2);
                    if (finish) {
                        out.muscle_depth_mm=std::max(out.muscle_depth_mm,-hit.distance_mm);
                        continue;
                    }
                    if (hit.distance_mm>=.08) continue;
                    ++out.contacts;
                    auto goal=other.x[j]-hit.normal*hit.distance_mm;
                    size_t closest=0;
                    double best=1e20;
                    for (size_t i=0;i<b.x.size();++i) {
                        auto d=b.x[i]-goal;
                        if (dot(d,d)<best) { best=dot(d,d); closest=i; }
                    }
                    P move=hit.normal*(std::min(1.,.08-hit.distance_mm)/(1+b.free[closest]));
                    other.x[j]=other.x[j]+move;
                    b.x[closest]=b.x[closest]-move*b.free[closest];
                }
            }
        }
    }
    for (size_t m=0;m<bellies.size();++m) {
        auto &b=bellies[m];
        auto &mesh=out.muscles[m];
        out.volume_error=std::max(out.volume_error,std::abs(volume(mesh,b.x)/b.target-1));
        auto &membrane=out.fascia[m];
        membrane.name="fascia_"+mesh.name;
        publish(membrane,b.shell);
        for (size_t i=0;i<b.x.size();++i) {
            P d=b.shell[i]-b.x[i]-b.offset[i];
            auto shear=d-b.normal[i]*dot(d,b.normal[i]);
            out.slip_mm=std::max(out.slip_mm,len(shear));
        }
        for (auto [a,c,d]:mesh.triangles)
            out.bone_crossings+=bones.crosses(b.x[a],b.x[c],b.x[d]);
        for (size_t n=0;n<m;++n) {
            TissueField obstacle({&out.muscles[n],1});
            for (auto [a,c,d]:mesh.triangles)
                out.muscle_crossings+=obstacle.crosses(b.x[a],b.x[c],b.x[d]);
        }
    }
    return out;
}
}
