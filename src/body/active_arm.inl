// Group support samples from mri117.py. The heads share a prior, not a mask.
void active_sections(ShoulderStudy &s,const ShoulderStudy *prev,ShoulderMotion motion,double degrees)
{
    constexpr double support[2][16]={{1.019761,0.968087,0.894181,0.809374,0.863109,1.043336,1.170011,1.192235,1.032952,1.105427,1.169385,1.120636,0.968242,0.834594,0.858951,0.949719},
                                     {1.066704,1.145578,1.148775,1.020495,0.847125,0.874983,0.958103,1.005578,0.985042,0.914694,0.897549,0.896887,0.925022,1.076300,1.139222,1.097944}};
    constexpr double drive[3][11]={{.32,.25,.1,.4,.22,.18,.13,.9,.38,.28,.32},
        {.68,.64,.16,.63,.17,.14,.15,.42,.23,.19,.51},
        {.14,.15,.08,.12,.18,.12,.12,.32,.92,.85,.1}};
    int action=motion==ShoulderMotion::lift?0:motion==ShoulderMotion::reach?1:2;
    double phase=smooth(degrees/(action==2?45.:90.));
    for(int h=0;h<11;++h)
    {
        auto &m=s.arm_heads[h];
        std::array<P,25> c{};
        for(int i=0;i<400;++i)c[i/16]=c[i/16]+read(m,i)*(1./16);
        // Material lines join corresponding wall vertices. Preserve passive
        // length at the initial pose, then use a normalized active force curve.
        for(int j=0;j<16;++j)
        {
            double l=0;
            for(int i=1;i<=24;++i)l+=len(read(m,i*16+j)-read(m,i*16+j-16));
            double rest=prev?prev->fiber_rest.at(h*16+j):l;
            s.fiber_rest.push_back(rest);
            double r=l/std::max(.001,rest);
            double f=r<.4||r>1.6?0:r<.6?9*(r-.4)*(r-.4):r>1.4?9*(r-1.6)*(r-1.6):1-4*(r-1)*(r-1);
            double active=.085*drive[action][h]*phase*f;
            s.peak_activation=std::max(s.peak_activation,active);
            for(int i=1;i<24;++i)
            {
                double t=i/24.,w=std::sin(t*std::numbers::pi);
                int k=16*i+j;
                double shape=h<2||h>=4?support[h>=4][(j+3*h)%16]-1:0;
                auto v=read(m,k)-c[i];
                // Fixed ends, shortened mid-section and reciprocal area gain.
                auto shift=(c[i+1]-c[i-1])*(active*std::sin(2*t*std::numbers::pi)*24/(4*std::numbers::pi));
                write(m,k,c[i]+shift+v*((1+w*(.52*shape+(h<7?.038:0)))/
                       std::sqrt(1+active*std::cos(2*t*std::numbers::pi)*w)));
            }
        }
    }
}

// Moving point / moving triangle. Split the signed-volume cubic at its
// stationary points, then bisect entering roots and check barycentrics.
bool entering_face(P p,P q,std::array<P,3> a,std::array<P,3> b,P &normal,double &time)
{
    auto u=a[1]-a[0],v=a[2]-a[0],w=p-a[0];
    auto du=b[1]-b[0]-u,dv=b[2]-b[0]-v,dw=q-b[0]-w;
    P n=cross(u,v),g=cross(du,v)+cross(u,dv),h=cross(du,dv);
    double A=dot(h,dw),B=dot(g,dw)+dot(h,w),C=dot(n,dw)+dot(g,w),D=dot(n,w);
    auto volume=[&](double t){return ((A*t+B)*t+C)*t+D;};
    double roots[4]={0,1},disc=B*B-3*A*C;
    int count=2;
    auto add=[&](double t){if(t>0&&t<1)roots[count++]=t;};
    if(std::abs(A)<1e-12){if(std::abs(B)>1e-12)add(-C/(2*B));}
    else if(disc>0){add((-B-std::sqrt(disc))/(3*A));add((-B+std::sqrt(disc))/(3*A));}
    std::sort(roots,roots+count);
    for(int i=1;i<count;++i)
    {
        double l=roots[i-1],r=roots[i];
        if(volume(l)<=0||volume(r)>0)continue;
        for(int k=0;k<22;++k){double t=(l+r)*.5;if(volume(t)>0)l=t;else r=t;}
        P x=u+du*r,y=v+dv*r,z=w+dw*r,N=cross(x,y);
        double den=dot(N,N),s=dot(cross(z,y),N),t=dot(cross(x,z),N);
        if(den<1e-14||s<0||t<0||s+t>den||r>=time)continue;
        normal=unit(N);time=r;return true;
    }
    return false;
}
void sweep_heads(ShoulderStudy &s,const ShoulderStudy &prev,double scale)
{
    struct Face{std::array<P,3>a,b;P lo,hi;};
    auto low=[](P a,P b){return P{std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)};};
    auto high=[](P a,P b){return P{std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)};};
    auto apart=[](P a,P b,P c,P d){return a.x>d.x||b.x<c.x||a.y>d.y||b.y<c.y||a.z>d.z||b.z<c.z;};
    std::vector<P> correction(4400);
    std::vector<double> times(4400,1.);
    for(int h=0;h<11;++h)
    {
        std::vector<Face> faces;
        P lo=read(s.arm_heads[h],0),hi=lo;
        for(auto f:s.arm_heads[h].triangles)
        {
            Face e{};
            for(int j=0;j<3;++j)
            {
                auto a=e.a[j]=read(prev.arm_heads[h],f[j]),b=e.b[j]=read(s.arm_heads[h],f[j]);
                e.lo=low(j?e.lo:a,low(a,b));e.hi=high(j?e.hi:a,high(a,b));
            }
            lo=low(lo,e.lo);hi=high(hi,e.hi);faces.push_back(e);
        }
        for(int k=0;k<11;++k)if(k!=h)
            for(int i=16;i<384;++i)
            {
                P p=read(prev.arm_heads[k],i),q=read(s.arm_heads[k],i),x=low(p,q),y=high(p,q);
                if(apart(x,y,lo,hi))continue;
                int id=k*400+i;
                for(auto &e:faces)if(!apart(x,y,e.lo,e.hi))
                {
                    P n{};
                    if(entering_face(p,q,e.a,e.b,n,times[id]))
                        correction[id]=n*std::clamp(.15*scale-dot(q-e.b[0],n),0.,(s.templated?.22:1.25)*scale);
                }
            }
    }
    for(int i=0;i<4400;++i)if(times[i]<1)
    {
        ++s.swept_hits;
        auto &m=s.arm_heads[i/400];
        write(m,i%400,read(m,i%400)+correction[i]);
    }
}

void slide_arm(ShoulderStudy &s,const ShoulderStudy *prev,double scale)
{
    auto &m=s.arm_sheet;
    m.name="arm_fascia";m.xyz.resize(7*1200);
    for(int h=0;h<7;++h)
    {
        auto &a=s.arm_heads[h];
        for(auto f:a.triangles)
        {
            for(auto &i:f)i+=400*h;
            m.triangles.push_back(f);
        }
        for(int i=0;i<400;++i)
        {
            int k=h*400+i,r=i/16*16;
            auto p=read(a,i);
            auto tangent=unit(read(a,r+(i+1)%16)-read(a,r+(i+15)%16));
            auto axis=unit(read(a,std::min(383,i)+16)-read(a,std::max(16,i)-16));
            auto n=unit(cross(tangent,axis));
            auto v=p+n*(.85*scale);
            if(prev && i>=16 && i<384)
            {
                auto d=read(prev->arm_sheet,k)-v;
                d=d-n*dot(d,n);
                auto slip=d*std::min(.33,2.*scale/std::max(.001,len(d)));
                v=v+slip;
                s.sheet_slip=std::max(s.sheet_slip,len(slip));
            }
            write(m,k,v);
        }
    }
}
