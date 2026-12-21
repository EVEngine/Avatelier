// Rest metric in millimetres. Three edge constraints and the normalized
// off-diagonal Gram term decouple extension from in-plane shear.
void membrane_relax(ShoulderStudy &s,double scale,int iterations)
{
    auto &m=s.skin_surface;
    size_t n=m.xyz.size()/3;
    std::vector<P> x(n),rest(n),before(n);
    for(size_t i=0;i<n;++i){x[i]=read(m,i);rest[i]=read(s.skin_bind,i);}
    for(int it=0;it<iterations;++it)
    {
        before=x;
        for(auto f:m.triangles)
        {
            int i=f[0],j=f[1],k=f[2];
            auto edge=[&](int a,int b){
                auto v=x[b]-x[a];
                double l=len(v),r=len(rest[b]-rest[a]);
                if(l<1e-8 || r<1e-8)return;
                double target=std::clamp(l,.86*r,1.16*r);
                auto d=v*((l-target)*.065/l);
                x[a]=x[a]+d;x[b]=x[b]-d;
            };
            edge(i,j);edge(j,k);edge(k,i);
            auto u=x[j]-x[i],v=x[k]-x[i];
            double a=len(u),b=len(v);
            if(std::min(a,b)<.01*scale)continue;
            u=u*(1/a);v=v*(1/b);
            double c=dot(u,v),r=dot(unit(rest[j]-rest[i]),unit(rest[k]-rest[i]));
            auto du=(v-u*c)*(1/a),dv=(u-v*c)*(1/b);
            double lambda=.12*(c-r)/std::max(.001,dot(du,du)+dot(dv,dv)+dot(du+dv,du+dv));
            x[i]=x[i]+(du+dv)*lambda;x[j]=x[j]-du*lambda;x[k]=x[k]-dv*lambda;
        }
        // Project the membrane impulse into a smoothed tangent plane.
        // Normal compression belongs to bending and fat contact.
        std::vector<P> normals(n),avg(n);
        std::vector<int> valence(n);
        for(auto f:m.triangles)
        {
            auto normal=cross(before[f[1]]-before[f[0]],before[f[2]]-before[f[0]]);
            for(auto i:f)
            {
                normals[i]=normals[i]+normal;
                for(auto j:f)if(i!=j){avg[i]=avg[i]+(x[j]-before[j]);++valence[i];}
            }
        }
        for(size_t i=0;i<n;++i)
        {
            auto d=(x[i]-before[i])*.22+avg[i]*(.78/std::max(1,valence[i]));
            auto normal=unit(normals[i]);
            x[i]=before[i]+(d-normal*dot(d,normal))*.52;
        }
        for(auto [a,b,c]:m.triangles)
        {
            auto normal=cross(before[b]-before[a],before[c]-before[a]);
            if(dot(cross(x[b]-x[a],x[c]-x[a]),normal)<.55*dot(normal,normal))
                for(auto i:{a,b,c})x[i]=(before[i]+x[i])*.5;
        }
    }
    for(size_t i=0;i<n;++i)write(m,i,x[i]);
}

// Transport uses an immutable stack of incremental material displacements.
// Contact offsets never enter this stack. Reversing a traversed segment
// subtracts its displacement, then solves fresh constraints on current tissues.
void transport_skin(ShoulderStudy &s,const ShoulderStudy *prev,double scale,ShoulderMotion motion,double angle)
{
    if(prev && prev->skin_motion!=motion)throw std::invalid_argument("mixed skin trajectory");
    s.skin_motion=motion;s.skin_angle=angle;
    if(!prev)
    {
        material_skin(s,nullptr,scale);
        s.material_xyz=s.skin_surface.xyz;
        return;
    }
    auto &m=s.skin_surface;
    auto step=prev->path_step;
    if(angle==prev->skin_angle || (step && step->from==angle))
    {
        s.skin_bind=prev->skin_bind;s.skin_weights=prev->skin_weights;
        s.bind_axis=prev->bind_axis;s.bind_pivot=prev->bind_pivot;
        m=s.skin_bind;
        m.xyz=prev->material_xyz;
        if(angle!=prev->skin_angle)
        {
            for(size_t i=0;i<m.xyz.size();++i)m.xyz[i]-=step->delta[i];
            step=step->parent;
        }
        s.path_step=step;
    }
    else
    {
        material_skin(s,prev,scale);
        // Transport only kinematic material coordinates. Solve the
        // constitutive response separately on both legs of the trajectory.
        auto segment=std::make_shared<SkinStep>();
        segment->parent=step;segment->from=prev->skin_angle;
        segment->delta.resize(m.xyz.size());
        for(size_t i=0;i<m.xyz.size();++i)segment->delta[i]=m.xyz[i]-prev->material_xyz[i];
        s.path_step=segment;
    }
    s.material_xyz=m.xyz;
}

// Uniform grid of particles, queried by expanded triangle boxes. Only
// nonlocal material neighbours participate in vertex-face self contact.
void skin_contact(ShoulderStudy &s,const ShoulderStudy *previous,double scale)
{
    auto &m=s.skin_surface;
    const int count=int(m.xyz.size()/3);
    std::vector<P> x(count),dx(count),offset(count);
    std::vector<int> next(count),head(1<<18,-1);
    const double pitch=6*scale,gap=.85*scale,thickness=1.2*scale;
    auto cell=[&](double x){return int(std::floor(x/pitch));};
    auto hash=[](int x,int y,int z){return (x*73856093u ^ y*19349663u ^ z*83492791u)&262143u;};
    // Bend regularization in material neighbourhoods. Diffuse the
    // weights too, so the transition does not create a secondary crease.
    std::vector<int> degree(count);
    std::vector<double> rate(count);
    for(int i=0;i<count;++i)x[i]=read(m,i);
    for(auto f:m.triangles)
    {
        auto [a,b,c]=f;
        auto n=cross(x[b]-x[a],x[c]-x[a]);
        for(auto i:f){degree[i]+=2;offset[i]=offset[i]+n;}
    }
    for(auto [a,b,c]:m.triangles)
    {
        auto n=unit(cross(x[b]-x[a],x[c]-x[a]));
        for(auto i:{a,b,c})
        {
            double bend=1-dot(n,unit(offset[i]));
            rate[i]=std::max(rate[i],smooth((bend-.003)/.035));
        }
    }
    for(int pass=0;pass<4;++pass)
    {
        auto r=rate;
        for(auto f:m.triangles)for(auto i:f)for(auto j:f)
            rate[i]=std::max(rate[i],r[j]*.78);
    }
    for(int pass=0;pass<14;++pass)
    {
        std::fill(offset.begin(),offset.end(),P{});
        for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
            offset[i]=offset[i]+(x[j]-x[i]);
        for(int i=0;i<count;++i)if(degree[i])x[i]=x[i]+offset[i]*((.065+.54*rate[i])/degree[i]);
    }
    std::fill(offset.begin(),offset.end(),P{});
    TissueField fat(std::span<const AnatomyPart>(&s.adipose_surface,1));
    std::vector<double> clearance(count,4*scale);
    for(int i=0;i<count;++i)
    {
        P p=x[i];
        auto &h=head[hash(cell(p.x),cell(p.y),cell(p.z))];
        next[i]=h;h=i;
        auto hit=fat.sample(p,thickness+4*scale);
        if(hit.component<0)continue;
        double depth=thickness-hit.distance_mm;
        clearance[i]=-depth;
        if(depth<-.8*scale)continue;
        if(depth>0)++s.skin_thin;
        s.skin_deficit=std::max(s.skin_deficit,depth);
        offset[i]=hit.normal*std::clamp(depth,-.10*scale,2.5*scale);
    }
    // A narrow-band signed distance spring is active on both sides of
    // the interface. Spread the reaction before applying its local part.
    auto smooth_offset=offset;
    smooth_motion(m,smooth_offset,8*scale);
    for(int i=0;i<count;++i)dx[i]=offset[i]*.12+smooth_offset[i]*.88;
    for(auto [a,b,c]:m.triangles)
    {
        auto o=x[a],u=x[b]-o,v=x[c]-o,n=cross(u,v);
        double det=dot(n,n);
        if(det<1e-10)continue;
        auto range=[&](double p,double q,double r){
            return std::pair{cell(std::min({p,q,r})-gap),cell(std::max({p,q,r})+gap)};
        };
        auto [x0,x1]=range(o.x,x[b].x,x[c].x);
        auto [y0,y1]=range(o.y,x[b].y,x[c].y);
        auto [z0,z1]=range(o.z,x[b].z,x[c].z);
        for(int z=z0;z<=z1;++z)for(int y=y0;y<=y1;++y)for(int t=x0;t<=x1;++t)
            for(int i=head[hash(t,y,z)];i>=0;i=next[i])
            {
                if(unsigned(i)==a||unsigned(i)==b||unsigned(i)==c)continue;
                auto w=x[i]-o;
                double h=dot(n,w);
                if(h*h>=gap*gap*det)continue;
                double j=dot(cross(w,v),n)/det,k=dot(cross(u,w),n)/det,l=1-j-k;
                if(std::min({j,k,l})<0)continue;
                auto &r=s.skin_bind;
                if(len(read(r,i)-read(r,a)*l-read(r,b)*j-read(r,c)*k)<2*scale)continue;
                auto dir=unit(n)*(h<0?-1.:1.);
                auto d=dir*((gap-std::abs(dot(w,dir)))/(1+j*j+k*k+l*l));
                dx[i]=dx[i]+d*.30;dx[a]=dx[a]-d*(.30*l);dx[b]=dx[b]-d*(.30*j);dx[c]=dx[c]-d*(.30*k);
                ++s.skin_pairs;
            }
    }
    // Track signed distance through normal correction substeps. Refit
    // the active set on each pass, keeping the per-step motion bounded.
    std::vector<int> active;
    for(int i=0;i<count;++i)if(len(offset[i])>0)active.push_back(i);
    std::vector<P> spread(count);
    for(int sweep=0;sweep<9;++sweep)
    {
        if(sweep)
        {
            std::fill(dx.begin(),dx.end(),P{});
            for(int i:active)
            {
                auto hit=fat.sample(x[i],thickness);
                if(hit.component>=0)dx[i]=hit.normal*std::min(1.35*scale,thickness-hit.distance_mm);
            }
            for(int pass=0;pass<3;++pass)
            {
                spread=dx;
                for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                    dx[i]=dx[i]+(spread[j]-spread[i])*(.52/degree[i]);
            }
        }
        // Signed distance is 1-Lipschitz. Bound the entire straight
        // correction segment by its remaining clearance, not just its end.
        // Already infeasible particles take recovery steps separately.
        for(int i=0;i<count;++i)
        {
            double l=len(dx[i]);
            if(l<1e-10 || clearance[i]<0)continue;
            if(l>clearance[i])
            {
                auto hit=fat.sample(x[i],thickness+l);
                clearance[i]=std::max(0.,hit.distance_mm-thickness);
                dx[i]=dx[i]*std::min(1.,clearance[i]/l);
            }
            clearance[i]=std::max(0.,clearance[i]-len(dx[i]));
        }
        for(int pass=0;pass<10;++pass)
        {
            bool valid=true;
            for(auto [a,b,c]:m.triangles)
            {
                auto u=x[b]-x[a],v=x[c]-x[a],n=cross(u,v);
                if(dot(n,cross(u+dx[b]-dx[a],v+dx[c]-dx[a]))>=.6*dot(n,n))continue;
                for(auto i:{a,b,c})dx[i]=dx[i]*.5;
                ++s.skin_limited;valid=false;
            }
            if(valid)break;
        }
        for(int i=0;i<count;++i)x[i]=x[i]+dx[i];
    }
    if(s.sliding)
    {
        // Spread a tightly curved contact patch across the membrane.
        // Limit the displacement toward fat with the local SDF normal.
        std::vector<P> normal(count);
        std::vector<double> bend(count);
        for(auto [a,b,c]:m.triangles)
        {
            auto n=cross(x[b]-x[a],x[c]-x[a]);
            for(auto i:{a,b,c})normal[i]=normal[i]+n;
        }
        for(auto &n:normal)n=unit(n);
        for(auto [a,b,c]:m.triangles)
        {
            auto n=unit(cross(x[b]-x[a],x[c]-x[a]));
            for(auto i:{a,b,c})bend[i]=std::max(bend[i],smooth((1-dot(n,normal[i])-.002)/.018));
        }
        for(int pass=0;pass<5;++pass)
        {
            auto v=bend;
            for(auto f:m.triangles)for(auto i:f)for(auto j:f)
                bend[i]=std::max(bend[i],v[j]*.84);
        }
        auto prior=x;
        for(int pass=0;pass<86;++pass)
        {
            std::fill(spread.begin(),spread.end(),P{});
            for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                spread[i]=spread[i]+(x[j]-x[i]);
            for(int i=0;i<count;++i)if(degree[i])x[i]=x[i]+spread[i]*(.64*bend[i]/degree[i]);
        }
        // A nearest-facet switch must not form a spike. Distribute the
        // correction over adjacent skin using the character pressure kernel.
        std::vector<double> lift(count);
        for(int i=0;i<count;++i)if(len(x[i]-prior[i])>.02*scale)
        {
            auto hit=fat.sample(x[i],thickness);
            if(hit.component>=0)
            {
                lift[i]=std::min(4.*scale,thickness-hit.distance_mm);
                if(lift[i]>0)normal[i]=hit.normal;
            }
        }
        if(*std::max_element(lift.begin(),lift.end())>.01*scale)
        {
            spread_support(m.triangles,x,normal,lift);
            for(int i=0;i<count;++i)x[i]=x[i]+normal[i]*lift[i];
            // Diffusing an axis need not preserve the signed normal
            // component of the force. Restore clearance after diffusion.
            for(int sweep=0;sweep<3;++sweep)
            {
                std::fill(dx.begin(),dx.end(),P{});
                for(int i=0;i<count;++i)if(lift[i]>0 || len(prior[i]-x[i])>.01*scale)
                {
                    auto hit=fat.sample(x[i],thickness);
                    if(hit.component>=0)
                        dx[i]=hit.normal*std::min(thickness-hit.distance_mm,1.25*scale);
                }
                spread=dx;
                for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                    spread[i]=spread[i]+(dx[j]-dx[i])*(.48/degree[i]);
                for(int i=0;i<count;++i)x[i]=x[i]+spread[i];
            }
        }
    }
    // Constrain the local signed area against the previous accepted
    // normal, not just the last projection substep. The area gradients
    // sum to zero, so this cannot pin a translating skin patch in space.
    if(previous)
    {
        const auto &prior=previous->skin_surface;
        std::vector<P> old(count);
        for(int i=0;i<count;++i)old[i]=read(prior,i);
        for(int pass=0;pass<32;++pass)
        {
            bool valid=true;
            for(auto [a,b,c]:m.triangles)
            {
                auto p=cross(old[b]-old[a],old[c]-old[a]);
                auto u=x[b]-x[a],v=x[c]-x[a],q=cross(u,v);
                if(dot(p,q)>.12*len(p)*len(q))continue;
                auto n=unit(p);
                auto gb=cross(v,n),gc=cross(n,u),ga=(gb+gc)*(-1.);
                double target=.19*std::max(len(q),.15*len(p));
                double lambda=(target-dot(n,q))/std::max(1e-10,dot(ga,ga)+dot(gb,gb)+dot(gc,gc));
                x[a]=x[a]+ga*lambda;x[b]=x[b]+gb*lambda;x[c]=x[c]+gc*lambda;
                ++s.skin_limited;
                valid=false;
            }
            if(valid)break;
        }
    }
    for(int i=0;i<count;++i)
    {
        auto p=x[i];
        write(m,i,p);
        auto hit=fat.sample(p,thickness-.05*scale);
        if(hit.component>=0)++s.skin_residual;
    }
}
