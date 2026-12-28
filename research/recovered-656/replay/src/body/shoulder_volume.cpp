#include "avatelier/body/shoulder_volume.hpp"
#include "field_math.hpp"
#include "cuff_footprint.hpp"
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
                      "deltoid_anterior","deltoid_posterior",
                      "infraspinatus","teres_minor","subscapularis"};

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
    struct Link { unsigned i,j; double fibre, membrane, derivative; };
    std::vector<Link> edges;
    double target;
    int channel;

    Belly(const Part &rest,const Part &routed,int id,const S::State &state) :
        x(points(routed)), shell(x), goal(x), normal(x.size()), offset(x.size()), free(x.size(),1),
        channel(id<4?id:(id<6?0:-1)) {
        auto ref=points(rest);
        target=volume(rest,ref);
        if (ref.size()!=x.size() || std::abs(target)<1e-6 || target*volume(routed,x)<=0)
            throw std::runtime_error("invalid routed shoulder volume");
        const unsigned w=rest.sheetColumns;
        if (w) {
            for (size_t i=0;i<x.size();++i)
                // Each layer runs from origin to insertion along rows.
                if (i%(x.size()/2)<w || i%(x.size()/2)>=x.size()/2-w) free[i]=0;
        } else free.front()=free.back()=0;
        if (id>=6) std::fill_n(free.begin(),25,0.);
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
            bool along=w ? j-i==w && i/(ref.size()/2)==j/(ref.size()/2) : j-i==24;
            double restLength=len(ref[j]-ref[i]);
            double ratio=channel<0 ? .16*state.cuff_activation[id-6] : state.q[S::fibre+channel]/.15;
            double shorten=along ? std::clamp(ratio,-.15,.2) : 0;
            edges.push_back({i,j,restLength*(1-shorten),restLength,channel>=0 && along && ratio==shorten ? restLength/150 : 0});
        }
    }

    // A coarse triangle can intersect a narrow process even with three
    // exterior vertices. Probe the interior of crossing faces and share
    // corrections across the material nodes. The two bellies are sampled
    // in both directions; the skeleton is rigid during this local solve.
    void separate(const Part &m,const TissueField &field,double rate) {
        Nodes move(x.size());
        std::vector<double> weights(x.size());
        for (auto f:m.triangles) {
            auto [a,b,c]=f;
            if (!field.crosses(x[a],x[b],x[c])) continue;
            FieldSample deepest{.2,{},-1};
            std::array<double,3> bary{};
            for (int i=0;i<=6;++i) for(int j=0;j<=6-i;++j) {
                double u=i/6.,v=j/6.,w=1-u-v;
                if (free[a]*u+free[b]*v+free[c]*w<.01) continue;
                auto hit=field.sample(x[a]*u+x[b]*v+x[c]*w,.2);
                if (hit.distance_mm<deepest.distance_mm) {
                    deepest=hit;
                    bary={u,v,w};
                }
            }
            if (deepest.component<0) continue;
            double denom=.02;
            for(int k=0;k<3;++k) denom+=free[f[k]]*bary[k]*bary[k];
            double strength=std::min(2.,(.18-deepest.distance_mm)/denom);
            for(int k=0;k<3;++k) {
                auto i=f[k];
                if (free[i] && bary[k]>0) {
                    move[i]=move[i]+deepest.normal*(bary[k]*strength);
                    weights[i]+=1;
                }
            }
        }
        for (size_t i=0;i<x.size();++i) if(weights[i]) {
            P d=move[i]*(rate/weights[i]);
            x[i]=x[i]+d;
            shell[i]=shell[i]+d;
        }
    }
    // In thin insertion fans two sides may penetrate the same process.
    // The shortest unsigned escape can split the fan across the bone.
    // Use a common anatomical direction and diffuse the shift to neighbours.
    void route(const Part &m,const TissueField &obstacle,P direction) {
        std::vector<double> shifts(x.size());
        bool touched=false;
        for (auto [a,b,c]:m.triangles) {
            if (!obstacle.crosses(x[a],x[b],x[c])) continue;
            double shift=std::min(1.25,.3+30*obstacle.sweep(x[a],x[b],x[c],direction*30));
            for (auto i:{a,b,c}) shifts[i]=std::max(shifts[i],shift);
            touched=true;
        }
        if (!touched) return;
        auto smooth=shifts;
        for (auto e:edges) {
            smooth[e.i]=std::max(smooth[e.i],shifts[e.j]*.5);
            smooth[e.j]=std::max(smooth[e.j],shifts[e.i]*.5);
        }
        for (size_t i=0;i<x.size();++i) {
            double room=std::max(0.,8.-dot(x[i]-goal[i],direction));
            auto d=direction*(free[i]*std::min(room,smooth[i]));
            x[i]=x[i]+d;
            shell[i]=shell[i]+d;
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
// Two shared septa in the middle third of the deltoid. The loft phase
// reverses on the facing head. Each pair is one positional degree of freedom.
struct Septa {
    struct Pair { unsigned head,a,b; };
    std::vector<Pair> pairs;
    static bool member(size_t m) { return m==0 || m==4 || m==5; }
    explicit Septa(std::vector<Part> &parts) {
        for (unsigned h:{4u,5u}) {
            unsigned middle=h==4?20:4, side=h==4?9:15;
            for (unsigned row=2;row<=6;++row) for (int offset=-1;offset<=1;++offset) {
                unsigned a=1+row*24+middle+offset,b=1+(row+1)*24+side-offset;
                pairs.push_back({h,a,b});
                if (row==6 || offset==1) continue;
                // Flip the diagonal of the opposite quad so internal
                // triangles cancel exactly in the combined signed volume.
                unsigned count=0;
                for (auto &f:parts[h].triangles) {
                    auto [lo,hi]=std::minmax_element(f.begin(),f.end());
                    if (*lo!=b-1 || *hi!=b+24) continue;
                    for (auto &v:f) if (v==b-1 || v==b+24) {
                        bool upper=std::find(f.begin(),f.end(),b)!=f.end();
                        if (v==(upper?b+24:b-1)) { v=upper?b+23:b; break; }
                    }
                    ++count;
                }
                if (count!=2) throw std::logic_error("unexpected septum topology");
            }
        }
    }
    bool shared(size_t m,size_t other,size_t vertex) const {
        if (!member(m) || !member(other)) return false;
        for (auto [h,i,j]:pairs)
            if ((m==0 && other==h && vertex==i) || (m==h && other==0 && vertex==j)) return true;
        return false;
    }
    void restore(std::vector<Belly> &b,const std::vector<Part> &parts) const {
        for (auto [h,i,j]:pairs) {
            auto &a=b[0], &c=b[h];
            P p=(a.x[i]+c.x[j])*.5;
            a.shell[i]=a.shell[i]+(p-a.x[i]);
            c.shell[j]=c.shell[j]+(p-c.x[j]);
            a.x[i]=c.x[j]=p;
        }
        // The three heads converge on one insertion. A bisector of the
        // approaching fibre directions separates the last two rings without
        // moving that common endpoint or creating three separate tendons.
        auto direction=[](const Belly &m) {
            P sum{};
            for (size_t i=m.goal.size()-49;i<m.goal.size()-25;++i)
                sum=sum+(m.goal[i]-m.goal.back());
            return unit(sum);
        };
        for (unsigned h:{4u,5u}) {
            P normal=unit(direction(b[h])-direction(b[0]));
            for (unsigned m:{0u,h}) {
                auto &head=b[m];
                P n=m==0?normal*(-1.):normal;
                for (size_t i=head.x.size()-49;i+1<head.x.size();++i) {
                    double gap=dot(head.x[i]-head.x.back(),n);
                    P move=n*std::max(0.,.12-gap);
                    head.x[i]=head.x[i]+move;
                    head.shell[i]=head.shell[i]+move;
                }
            }
        }
        // Project a single pressure using the sum of both gradients at
        // each shared node. Individual longitudinal springs resist redistribution.
        std::array<Nodes,6> g;
        double residual=0,denom=0;
        for (unsigned m:{0u,4u,5u}) {
            g[m].resize(b[m].x.size());
            residual+=b[m].target-volume(parts[m],b[m].x,&g[m]);
        }
        for (auto [h,i,j]:pairs) {
            g[0][i]=g[0][i]+g[h][j];
            g[h][j]={};
        }
        for (unsigned m:{0u,4u,5u}) for (size_t i=0;i<g[m].size();++i)
            denom+=b[m].free[i]*dot(g[m][i],g[m][i]);
        if (!(denom>0)) throw std::runtime_error("collapsed deltoid");
        for (unsigned m:{0u,4u,5u}) for (size_t i=0;i<g[m].size();++i)
            b[m].x[i]=b[m].x[i]+g[m][i]*(b[m].free[i]*residual/denom);
        for (auto [h,i,j]:pairs) b[h].x[j]=b[0].x[i];
    }
};

// Nine longitudinal material lines span the superficial deltoid. The
// transverse links between heads also participate in membrane relaxation.
struct DeltoidFan {
    struct Rail { unsigned head,phase; };
    static constexpr Rail rails[]={{5,6},{5,9},{5,12},{0,9},{0,12},{0,15},
                                   {4,12},{4,15},{4,18}};
    static constexpr unsigned width=25, rows=11;
    static unsigned index(unsigned row,Rail r) {
        return row ? 1+(row-1)*24+r.phase : 0;
    }
    struct Tie { unsigned a,b,i,j; double rest; };
    std::vector<Tie> ties;
    explicit DeltoidFan(const std::vector<Part> &bind) {
        for (auto r:rails) if (bind[r.head].xyz.size()!=3*(2+24*(rows-1)))
            throw std::invalid_argument("unexpected deltoid loft");
        for (unsigned row=1;row<rows;++row) for (unsigned col:{2u,5u}) {
            auto a=rails[col], b=rails[col+1];
            unsigned i=index(row,a), j=index(row,b);
            ties.push_back({a.head,b.head,i,j,len(read(bind[a.head],i)-read(bind[b.head],j))});
        }
    }
    void relax(std::vector<Belly> &muscles,double k) const {
        for (auto t:ties) {
            auto &a=muscles[t.a].shell[t.i], &b=muscles[t.b].shell[t.j];
            P force=unit(b-a)*(.12*k*std::clamp(len(b-a)-t.rest,0.,6.));
            a=a+force;
            b=b-force;
        }
    }
    Part surface(const std::vector<Belly> &muscles,const std::string &tag,const TissueField &bones,
                 const TissueField &tissue,const ShoulderVolume::Frame *previous,double dt) const {
        Part mesh{"fascia_deltoid"+tag,Tissue::muscle,{},{}};
        mesh.xyz.resize(3*rows*width);
        for (unsigned row=0;row<rows;++row) {
            std::array<P,9> line;
            for (unsigned j=0;j<9;++j) {
                auto r=rails[j];
                line[j]=muscles[r.head].shell[index(row,r)];
            }
            if (!row) {
                // Spread the proximal border from spine to acromion to clavicle.
                P back=line[0], mid=line[4], front=line[8];
                for (int j=0;j<=4;++j) {
                    line[j]=back+(mid-back)*(j*.25);
                    line[j+4]=mid+(front-mid)*(j*.25);
                }
            }
            // Equal arc-length samples avoid narrow folds where a short
            // shell edge meets a much longer transverse membrane link.
            std::array<double,9> arc{};
            for (int j=1;j<9;++j) arc[j]=arc[j-1]+len(line[j]-line[j-1]);
            unsigned s=0;
            for (unsigned j=0;j<width;++j) {
                double distance=arc.back()*j/(width-1);
                while (s<7 && arc[s+1]<distance) ++s;
                double t=(distance-arc[s])/std::max(1e-8,arc[s+1]-arc[s]);
                P p=line[s]+(line[s+1]-line[s])*t;
                unsigned i=row*width+j;
                write(mesh,i,p);
                if (row && j) {
                    mesh.triangles.push_back({i-width-1,i-width,i});
                    mesh.triangles.push_back({i-width-1,i,i-1});
                }
            }
        }
        if (tag==".R") for (auto &face:mesh.triangles) std::swap(face[1],face[2]);
        // Smooth the display tessellation without moving the attachment border.
        auto nodes=points(mesh);
        for (int pass=0;pass<5;++pass) {
            auto next=nodes;
            for (unsigned i=width;i<nodes.size()-width;++i) {
                P p=nodes[i];
                if (i%width && i%width!=width-1)
                    p=p+(nodes[i-1]+nodes[i+1]-nodes[i]*2)*.24;
                p=p+(nodes[i-width]+nodes[i+width]-nodes[i]*2)*.085;
                auto hit=bones.sample(p,1.);
                if (hit.distance_mm<.5) p=p+hit.normal*(.5-hit.distance_mm);
                next[i]=p;
            }
            nodes.swap(next);
        }
        // Lift the superficial layer outwards, including its attachment edge.
        // Nearest-point projection alone can send adjacent vertices to
        // opposite sides of the thin acromion.
        Nodes outward(nodes.size());
        for (auto [a,b,c]:mesh.triangles) {
            auto n=cross(nodes[b]-nodes[a],nodes[c]-nodes[a]);
            for (auto i:{a,b,c}) outward[i]=outward[i]+n;
        }
        for (unsigned i=0;i<nodes.size();++i) {
            double u=(i%width)/12.-1;
            P guide{tag==".R"?-.6:.6,i<width?1.:.1,u};
            outward[i]=unit(guide+unit(outward[i])*(i<width?.25:1.));
        }
        std::vector<double> lift(nodes.size());
        for (int pass=0;pass<14;++pass) {
            auto next=lift;
            for (unsigned i=0;i<nodes.size();++i) {
                double d=lift[i];
                if (i%width && i%width!=width-1)
                    d+=.17*(lift[i-1]+lift[i+1]-2*lift[i]);
                if (i>=width && i+width<nodes.size())
                    d+=.08*(lift[i-width]+lift[i+width]-2*lift[i]);
                P p=nodes[i]+outward[i]*d;
                double gap=std::min(bones.sample(p,2.).distance_mm,tissue.sample(p,2.).distance_mm);
                next[i]=std::min(18.,d+std::clamp(1.2-gap,0.,3.));
            }
            lift.swap(next);
        }
        for (unsigned i=0;i<nodes.size();++i) nodes[i]=nodes[i]+outward[i]*lift[i];
        // Test the interiors as well: convex muscle surfaces can reach
        // through a coarse membrane even when all three corners are clear.
        const auto base=nodes;
        for (int pass=0;pass<5;++pass) {
            Nodes correction(nodes.size());
            std::vector<unsigned> hits(nodes.size());
            for (auto face:mesh.triangles) {
                auto [a,b,c]=face;
                if (!bones.crosses(nodes[a],nodes[b],nodes[c]) &&
                    !tissue.crosses(nodes[a],nodes[b],nodes[c])) continue;
                double worst=.35;

                for (int u=0;u<=4;++u) for (int v=0;v<=4-u;++v) {
                    P p=(nodes[a]*u+nodes[b]*v+nodes[c]*(4-u-v))*.25;
                    for (auto hit:{bones.sample(p,.5),tissue.sample(p,.5)})
                        if (hit.distance_mm<worst) {
                            worst=hit.distance_mm;

                        }
                }
                for (auto i:face) {
                    correction[i]=correction[i]+outward[i]*(.45-worst);
                    ++hits[i];
                }
            }
            for (size_t i=0;i<nodes.size();++i) if (hits[i]) {
                P delta=nodes[i]-base[i]+correction[i]*(.7/hits[i]);
                nodes[i]=base[i]+unit(delta)*std::min(3.,len(delta));
            }
        }
        if (previous) {
            const auto &last=previous->deltoid_fan;
            if (last.name!=mesh.name || last.xyz.size()!=mesh.xyz.size())
                throw std::invalid_argument("incompatible deltoid fan history");
            const auto &head=previous->muscles.at(0);
            P start=muscles[0].x.front()-read(head,0);
            P end=muscles[0].x.back()-read(head,head.xyz.size()/3-1);
            for (unsigned i=0;i<nodes.size();++i) {
                double t=double(i/width)/(rows-1);
                P prior=read(last,i)+start*(1-t)+end*t;
                P delta=nodes[i]-prior;
                auto p=prior+unit(delta)*std::min(len(delta),95*dt);
                for (int pass=0;pass<3;++pass) {
                    auto bone=bones.sample(p,1.), muscle=tissue.sample(p,1.);
                    auto hit=bone.distance_mm<muscle.distance_mm?bone:muscle;
                    if (hit.distance_mm>=.75) break;
                    p=p+hit.normal*(.75-hit.distance_mm);
                }
                nodes[i]=p;
            }
        }
        // Give the final membrane vertices local clearance as well as
        // the directional face correction, especially near supraspinatus.
        for (auto &p:nodes) for (int iter=0;iter<4;++iter) {
            auto bone=bones.sample(p,.5), muscle=tissue.sample(p,.5);
            auto hit=bone.distance_mm<muscle.distance_mm?bone:muscle;
            if (hit.distance_mm>=.25) break;
            p=p+hit.normal*(.3-hit.distance_mm);
        }
        publish(mesh,nodes);
        return mesh;
    }
};
}
ShoulderVolume::ShoulderVolume(const BodyRecipe &r,Side side):
    model(r,side),rig(r),tag(side==Side::left?".L":".R") {
    auto parts=anatomy_geometry(r);
    auto blade=std::find_if(parts.begin(),parts.end(),[&](auto &m){return m.name=="scapula"+tag;});
    if (blade==parts.end()) throw std::runtime_error("missing scapula");
    for (auto name:groups) {
        auto it=std::find_if(parts.begin(),parts.end(),[&](auto &p){return p.name==name+tag;});
        if (it==parts.end()) throw std::runtime_error("missing shoulder component");
        bind.push_back(*it);
        if (bind.size()>6) cuffFootprint(bind.back(),*blade,int(bind.size())-7);
    }
}

ShoulderVolume::Frame ShoulderVolume::solve(const S::State &state,double scale,const Frame *previous,double dt) const {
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
        if (i>=6) {
            for (unsigned j=0;j<97;++j) {
                auto point=[&](P p){return model.transform(state.q,S::scapula,p);};
                if (j<=24) write(*it,j,point(read(bind[i],j)));
                else {
                    double theta=(j-1)%24*std::acos(-1.)/12;
                    unsigned row=(j-1)/24;
                    double radius=(read(bind[i],1).y-read(bind[i],13).y)*.5;
                    double dy=cuffSpread(int(i)-6,row,radius,theta);
                    write(*it,j,read(*it,j)+(point({0,dy,0})-point({})));
                }
            }
        }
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
    auto obstacle=[&](std::string name) {
        for (const auto &bone:out.bones)
            if (bone.name==name+tag) return TissueField({&bone,1});
        throw std::runtime_error("missing routing bone");
    };
    auto spine=obstacle("scapular_spine"), beak=obstacle("coracoid");
    // Seat the posterior origin on the outer cortex along the local
    // scapular posterior axis. Keep that material point fixed during contact.
    P posterior=unit(model.transform(state.q,S::scapula,{0,0,-1})-
                     model.transform(state.q,S::scapula,{}));
    auto &back=bellies[5];
    P origin=back.x.front();
    double reach=30;
    for (int i=0;i<40 && reach>0;++i) {
        double gap=spine.sample(origin+posterior*reach).distance_mm;
        if (gap<.05) break;
        reach=std::max(0.,reach-gap);
    }
    if (reach>0 && spine.sample(origin+posterior*reach).distance_mm<.05) {
        for (size_t i=0;i<back.x.size();++i) {
            double ring=i ? 1+(i-1)/24 : 0;
            auto shift=posterior*((reach+.2)*std::max(0.,1-ring/4));
            back.x[i]=back.x[i]+shift;
            back.shell[i]=back.shell[i]+shift;
            back.goal[i]=back.goal[i]+shift;
        }
    }
    // The first ring fans out along the scapular spine. Keep its two
    // margins near the cortex while leaving the deeper rings free to slide.
    DeltoidFan fan(bind);
    P along=unit(model.transform(state.q,S::scapula,{tag==".R"?-1.:1.,.25,.42})-
                 model.transform(state.q,S::scapula,{}));
    for (unsigned j=0;j<24;++j) {
        double angle=j*std::acos(-1.)/12;
        unsigned i=1+j;
        P p=back.x[0]+along*(13*(1-std::cos(angle)))+posterior*(3+2*std::sin(angle));
        for (int iter=0;iter<6;++iter) {
            auto hit=spine.sample(p);
            if (hit.distance_mm>.4) break;
            p=p+hit.normal*(.5-hit.distance_mm);
        }
        P d=(p-back.x[i])*.65;
        back.goal[i]=back.x[i]=back.x[i]+d;
        back.shell[i]=back.shell[i]+d;
    }
    // Widen the middle head across the acromial margin. Measure phase
    // in the moving scapular frame, keeping the centre attachment fixed.
    auto &cap=bellies[0];
    auto acromion=obstacle("acromion");
    for (unsigned i=1;i<=24;++i) {
        double phase=dot(cap.x[i]-cap.x[0],posterior);
        P p=cap.x[i]+along*(.82*phase);
        auto hit=acromion.sample(p);
        if (hit.distance_mm<.6) p=p+hit.normal*(.6-hit.distance_mm);
        cap.shell[i]=cap.shell[i]+(p-cap.x[i]);
        cap.goal[i]=cap.x[i]=p;
    }
    // Choose the posterior side of the cuff before nearest-point contact.
    // A vertex can already be outside on the wrong side of a thin muscle.
    // Share the correction with the deep bellies. Limit inward motion
    // by the space available on the posterior side of the scapula.
    auto unseated=points(out.routed[5]);
    TissueField originalCuff({&out.routed[6],2});
    double overlap=0;
    for (unsigned i=1;i<=72;++i)
        overlap=std::max(overlap,-originalCuff.sample(back.x[i]).distance_mm);
    P superior=unit(model.transform(state.q,S::scapula,{0,1,0})-
                    model.transform(state.q,S::scapula,{}));
    // The coracoid projects forwards. Route the proximal clavicular
    // fibres over it before closest-point contact can split their rings.
    auto &front=bellies[4];
    for (unsigned i=1;i<=48;++i) {
        auto p=front.x[i];
        double rise=0;
        for (double d=12;d>=0;d-=.5) {
            auto hit=beak.sample(p+superior*d,1.);
            if (hit.distance_mm<.65) {
                rise=std::min(11.,d+.65-hit.distance_mm);
                break;
            }
        }
        auto shift=superior*(rise*(i<=24?1.:.6));
        front.goal[i]=front.x[i]=p+shift;
        front.shell[i]=front.shell[i]+shift;
    }
    // Adjacent rings must take the same side of the coracoid. A supporting
    // plane along the lateral rim keeps the descending fibres on the outside.
    const auto outside=unit(cross(superior,posterior))*(tag==".R"?1.:-1.);
    const auto rim=unit(outside+superior*.25);
    double wall=-1e9;
    for (auto &bone:out.bones) if (bone.name=="coracoid"+tag)
        for (auto p:points(bone))
            if (dot(p-front.x[0],posterior)<0) wall=std::max(wall,dot(p,rim));
    auto wrap=[&]() {
        for (unsigned i=1;i<=48;++i) {
            double penetration=wall+.45-dot(front.x[i],rim);
            if (penetration<=0) continue;
            auto shift=rim*penetration;
            auto d=front.x[i]+shift-read(out.routed[4],i);
            if (len(d)>19.) shift=shift-unit(d)*(len(d)-19.);
            front.x[i]=front.x[i]+shift;
            front.shell[i]=front.shell[i]+shift;
        }
    };
    wrap();
    for (unsigned h:{6u,7u}) {
        auto &c=bellies[h];
        for (size_t i=25;i+1<c.x.size();++i) {
            double ring=(i-1)/24;
            double travel=std::min(2.5,overlap*.65)*std::max(0.,1-std::abs(ring-3)/2.5);
            auto p=c.x[i];
            for (int step=0;step<6;++step) {
                // Preserve the superior/inferior ordering of the two
                // tendons as they approach the greater tubercle.
                auto q=p+(superior*(h==6?.45:-.65)-posterior)*(travel/6);
                if (bones.sample(q,1.).distance_mm<.7) break;
                p=q;
            }
            c.shell[i]=c.shell[i]+(p-c.x[i]);
            c.goal[i]=c.x[i]=p;
        }
        publish(out.muscles[h],c.x);
    }
    TissueField deep({&out.muscles[6],2});
    std::vector<double> lift(back.x.size());
    for (unsigned i=1;i<=96;++i) {
        for (double d=18;d>=0;d-=.5) {
            auto hit=deep.sample(back.x[i]+posterior*d,1.);
            if (hit.distance_mm<.8) {
                lift[i]=std::min(14.,d+1.-hit.distance_mm);
                break;
            }
        }
    }
    auto smooth=lift;
    for (auto e:back.edges) {
        smooth[e.i]=std::max(smooth[e.i],.65*lift[e.j]);
        smooth[e.j]=std::max(smooth[e.j],.65*lift[e.i]);
    }
    for (size_t i=1;i+1<back.x.size();++i) {
        auto d=posterior*smooth[i];
        back.goal[i]=back.x[i]=back.x[i]+d;
        back.shell[i]=back.shell[i]+d;
    }
    // Material links between adjacent heads, paired once in the bind pose.
    // Only positive extension loads the membrane, leaving compression free.
    struct Bridge { size_t head,i,j; double slack; };
    std::vector<Bridge> bridges;
    auto middle=points(bind[0]);
    for (size_t head:{4,5}) {
        auto side=points(bind[head]);
        for (size_t i=1;i+1<middle.size();++i) {
            double best=10;
            size_t nearest=0;
            for (size_t j=1;j+1<side.size();++j) {
                double distance=len(middle[i]-side[j]);
                if (distance<best) { best=distance; nearest=j; }
            }
            if (nearest) bridges.push_back({head,i,nearest,std::max(2.,best)});
        }
    }
    // Transport previous material positions by the two endpoint motions.
    // Limit only relative drift. Contact and volume projection still run last.
    std::vector<Nodes> history, sheets;
    if (previous) {
        if (!(dt>0 && std::isfinite(dt))) throw std::invalid_argument("history timestep");
        for (size_t m=0;m<bellies.size();++m) {
            auto &b=bellies[m];
            auto &old=previous->muscles.at(m);
            auto &sheet=previous->fascia.at(m);
            if (old.name!=bind[m].name || old.xyz.size()!=bind[m].xyz.size() ||
                sheet.name!="fascia_"+old.name || sheet.xyz.size()!=old.xyz.size())
                throw std::invalid_argument("incompatible shoulder history");
            auto &h=history.emplace_back(points(old));
            auto &f=sheets.emplace_back(points(sheet));
            P start=h.front(), end=h.back();
            for (size_t i=0;i<h.size();++i) {
                double a=len(h[i]-start), t=a/std::max(1e-6,a+len(h[i]-end));
                P shift=(b.x.front()-start)*(1-t)+(b.x.back()-end)*t;
                h[i]=h[i]+shift;
                f[i]=f[i]+shift;
            }
        }
    }
    Septa septa(out.muscles);
    double k=scale/(1+scale);
    for (int pass=0;pass<44;++pass) {
        bool finish=pass==43;
        if (pass<22) fan.relax(bellies,k);
        if (pass<22) for (auto link:bridges) {
            auto &a=bellies[0].shell[link.i];
            auto &b=bellies[link.head].shell[link.j];
            P shift=unit(b-a)*(.18*k*std::clamp(len(b-a)-link.slack,0.,5.));
            a=a+shift;
            b=b-shift;
        }
        if (pass>=12 && pass<21) {
            bellies[4].route(out.muscles[4],beak,superior);
            bellies[5].route(out.muscles[5],spine,posterior);
            TissueField cuff({&out.muscles[1],1});
            bellies[2].route(out.muscles[2],cuff,{0,0,-1});
        }
        for (size_t m=0;m<bellies.size();++m) {
            auto &b=bellies[m];
            if (pass<22) b.relax(k,1000*state.q[S::fascia]);
            if (previous && pass>=21 && !finish) {
                auto resist=[dt](P &p,P prior) {
                    P delta=p-prior;
                    p=p-unit(delta)*(.8*std::max(0.,len(delta)-65*dt));
                };
                for (size_t i=0;i<b.x.size();++i) if (b.free[i]) {
                    resist(b.x[i],history[m][i]);
                    resist(b.shell[i],sheets[m][i]);
                    // Keep temporal corrections from accumulating unbounded
                    // tangential error between the two material layers.
                    auto diff=b.shell[i]-b.x[i]-b.offset[i];
                    auto shear=diff-b.normal[i]*dot(diff,b.normal[i]);
                    auto impulse=unit(shear)*(.35*k*std::max(0.,len(shear)-3.));
                    b.shell[i]=b.shell[i]-impulse;
                    b.x[i]=b.x[i]+impulse;
                }
            }
            if (!Septa::member(m)) b.restore(out.muscles[m]);
        }
        // Limit accumulated routing near the origin before the joint
        // pressure projection. The subsequent contact pass can move the cuff.
        for (unsigned i=1;i<=48;++i) {
            auto delta=back.x[i]-unseated[i];
            if (len(delta)>19.) {
                auto shift=unit(delta)*(19.-len(delta));
                back.x[i]=back.x[i]+shift;
                back.shell[i]=back.shell[i]+shift;
            }
        }
        wrap();
        septa.restore(bellies,out.muscles);
        for (size_t m=0;m<bellies.size();++m) {
            publish(out.muscles[m],bellies[m].x);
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
            if (!finish && pass>=19) b.separate(out.muscles[m],bones,.9);
            TissueField surface({&out.muscles[m],1});
            for (size_t n=0;n<bellies.size();++n) if (n!=m) {
                auto &other=bellies[n];
                if (!finish && pass>=19) other.separate(out.muscles[n],surface,.55);
                for (size_t j=0;j<other.x.size();++j) {
                    if (!other.free[j] || septa.shared(n,m,j)) continue;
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
        if (!Septa::member(m))
            out.volume_error=std::max(out.volume_error,std::abs(volume(mesh,points(mesh))/b.target-1));
        // Back-project edge forces via d(rest length)/d(shortening).
        // Area-independent effective stiffness per family of fibres.
        double residual=0;
        size_t links=0;
        for (auto e:b.edges) if (e.derivative>0) {
            residual+=(len(b.x[e.j]-b.x[e.i])-e.fibre)*e.derivative;
            ++links;
        }
        if (links) out.reaction[S::fibre+b.channel]-=12*residual/links;
        auto &membrane=out.fascia[m];
        membrane.name="fascia_"+mesh.name;
        publish(membrane,b.shell);
        for (size_t i=0;i<b.x.size();++i) {
            P d=b.shell[i]-b.x[i]-b.offset[i];
            auto shear=d-b.normal[i]*dot(d,b.normal[i]);
            out.slip_mm=std::max(out.slip_mm,len(shear));
            if (b.free[i]) {
                auto axis=unit(b.goal.back()-b.goal.front());
                auto tangent=unit(axis-b.normal[i]*dot(axis,b.normal[i]));
                auto delta=b.shell[i]-b.goal[i]-b.offset[i]-tangent*(1000*state.q[S::fascia]);
                out.reaction[S::fascia]+=k*.32*dot(delta,tangent)/b.x.size();
            }
        }
        auto raw=points(out.routed[m]);
        auto published=points(mesh);
        for (size_t i=0;i<raw.size();++i)
            out.max_correction_mm=std::max(out.max_correction_mm,len(raw[i]-b.x[i]));
        for (auto [a,c,d]:out.routed[m].triangles)
            out.routed_bone_crossings+=bones.crosses(raw[a],raw[c],raw[d]);
        for (auto [a,c,d]:mesh.triangles)
            out.bone_crossings+=bones.crosses(b.x[a],b.x[c],b.x[d]);
        for (size_t n=0;n<m;++n) {
            TissueField before({&out.routed[n],1});
            for (auto [a,c,d]:out.routed[m].triangles)
                out.routed_muscle_crossings+=before.crosses(raw[a],raw[c],raw[d]);
            TissueField obstacle({&out.muscles[n],1});
            for (auto [a,c,d]:mesh.triangles)
                out.muscle_crossings+=obstacle.crosses(published[a],published[c],published[d]);
        }
    }
    double total=0,rest=0;
    for (unsigned m:{0u,4u,5u}) {
        total+=volume(out.muscles[m],points(out.muscles[m]));
        rest+=bellies[m].target;
    }
    out.volume_error=std::max(out.volume_error,std::abs(total/rest-1));
    out.deltoid_fan=fan.surface(bellies,tag,bones,TissueField(out.muscles),previous,dt);
    return out;
}

ShoulderVolume::Frame ShoulderVolume::step(S::State &state,const S::Input &input,double dt,const Frame *previous) const {
    auto predicted=model.step(state,input,dt);
    auto reaction=solve(predicted,input.fascia_scale,previous,dt).reaction;
    auto corrected=model.step(state,input,dt,reaction);
    auto result=solve(corrected,input.fascia_scale,previous,dt);
    state=corrected;
    return result;
}
}
