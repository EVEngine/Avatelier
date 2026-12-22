// Eulerian velocity estimate from a fresh neighbourhood of outer fat
// columns. No correspondence is stored between skin and deep tissue.
struct FatFlow
{
    struct Sample {P point,move;double thickness;int next;};
    std::vector<Sample> points;
    std::vector<int> head;
    double pitch;
    int cell(double x)const{return int(std::floor(x/pitch));}
    static unsigned key(int x,int y,int z){return (x*73856093u ^ y*19349663u ^ z*83492791u)&32767u;}
    FatFlow(const ShoulderStudy &s,const ShoulderStudy &old,double scale,bool symmetric=false):head(32768,-1),pitch(66*scale)
    {
        if(s.fat_grid.size()!=old.fat_grid.size()||s.fat_grid.empty())
            throw std::invalid_argument("incompatible regional fat flow");
        for(size_t i=2;i<s.fat_grid.size();i+=3)
        {
            auto p=symmetric?(old.fat_grid[i]+s.fat_grid[i])*.5:old.fat_grid[i];
            auto &first=head[key(cell(p.x),cell(p.y),cell(p.z))];
            points.push_back({p,s.fat_grid[i]-old.fat_grid[i],len(s.fat_grid[i]-s.fat_grid[i-2]),first});
            first=int(points.size()-1);
        }
    }
    P sample(P p,double *depth=nullptr)const
    {
        P sum{};double mass=.002,h=.002*pitch*.12;
        int a=cell(p.x),b=cell(p.y),c=cell(p.z);
        for(int x=a-1;x<=a+1;++x)for(int y=b-1;y<=b+1;++y)for(int z=c-1;z<=c+1;++z)
            for(int i=head[key(x,y,z)];i>=0;i=points[i].next)
            {
                auto &v=points[i];auto d=v.point-p;
                double w=1-dot(d,d)/(pitch*pitch);
                if(w<=0 || cell(v.point.x)!=x || cell(v.point.y)!=y || cell(v.point.z)!=z)continue;
                w=w*w*w*w;
                sum=sum+v.move*w;mass+=w;h+=w*v.thickness;
            }
        if(depth)*depth=h/mass;
        return sum*(1/mass);
    }
    // A signed implicit midpoint step. Reversing the sign leaves the
    // evaluation point invariant at convergence. Subdivide stiff patches.
    P advect(P p,double sign,int steps)const
    {
        for(int j=0;j<steps;++j)
        {
            P q=p;
            for(int it=0;it<12;++it)
            {
                auto next=p+sample((p+q)*.5)*(sign/steps);
                if(dot(next-q,next-q)<1e-12){q=next;break;}
                q=next;
            }
            p=q;
        }
        return p;
    }
};

std::vector<P> shell_normals(const AnatomyPart &m)
{
    std::vector<P> normals(m.xyz.size()/3);
    for(auto [i,j,k]:m.triangles)
    {
        auto a=read(m,i),n=cross(read(m,j)-a,read(m,k)-a);
        for(auto v:{i,j,k})normals[v]=normals[v]+n;
    }
    for(auto &n:normals)n=unit(n);
    return normals;
}

// Fixed step for the 5 degree shoulder scan (150 degrees/s).
constexpr double skin_dt=1./30.;
void slide_shell(ShoulderStudy &s,const ShoulderStudy *old,double scale)
{
    auto &m=s.skin_surface;
    if(!old)
    {
        // Fit the neutral template once, in a frame measured from the
        // circumferential fat samples. No pose angle or bone enters the fit.
        if(s.fat_grid.size()<3375)throw std::invalid_argument("missing adipose sleeve");
        auto center=[&](int row){
            P c{};
            for(int j=0;j<24;++j)c=c+s.fat_grid[1575+3*(row*24+j)];
            return c*(1./24.);
        };
        auto a=center(0),axis=unit(center(24)-a);
        for(size_t i=0;i<m.xyz.size()/3;++i)
            write(m,i,arm_fit(read(m,i),a,axis,scale,a.x>=0?1.:-1.,ShoulderMotion::lift,0));
        s.skin_bind=m;
        size_t n=m.xyz.size()/3;
        if(s.dynamic_skin){s.skin_velocity_mm_s.resize(n);s.skin_sticking.assign(n,1);}
        if(s.recovery>=2)s.viscous_slip.resize(n);
        s.slip_mm.resize(n);s.slip_total.resize(n);s.shear_memory.resize(n);
        // Material properties live on the unloaded shell. Smooth transitions
        // from the mobile chest and axilla to sternum and distal sleeve.
        for(size_t i=0;i<n;++i)
        {
            auto p=read(m,i)*(1/scale);
            double medial=1-smooth((std::abs(p.x)-35)/78);
            double collar=smooth((p.y-1360)/85);
            double sleeve=smooth((std::abs(p.x)-176)/68)*smooth((1330-p.y)/128);
            double restraint=std::max({medial,collar,sleeve});
            s.skin_friction.push_back(.13+.46*restraint);
            s.skin_tether.push_back(.042+.22*restraint);
            if(s.recovery==4)
            {
                // Blend the compliant axillary roof with the firmer
                // anterior/posterior lips of the 25 x 17 fascia sheet.
                double weight=1.,soft=.35*(1-restraint);
                for(int r=0;r<=24;r+=2)for(int j=0;j<=16;j+=2)
                {
                    auto offset=p-s.fascia_mm.at(17*r+j)*(1./scale);
                    double w=std::max(0.,1-dot(offset,offset)/6400.);
                    w*=w;
                    double u=j/16.;
                    weight+=w;soft+=w*(.15+.85*4*u*(1-u));
                }
                s.fascia_compliance.push_back(soft/weight);
            }
        }
        return;
    }
    s.skin_bind=old->skin_bind;m=old->skin_surface;
    s.skin_friction=old->skin_friction;s.skin_tether=old->skin_tether;
    auto normals=shell_normals(m);
    bool reversible=s.recovery==4;
    FatFlow flow(s,*old,scale,reversible);
    double excursion=0;
    if(reversible)
    {
        s.material_rest=old->material_rest;
        s.neutral_bed=old->neutral_bed;
        s.fascia_compliance=old->fascia_compliance;
        s.material_flow.resize(normals.size());
        for(size_t i=2;i<s.fat_grid.size();i+=3)
            excursion=std::max(excursion,len(s.fat_grid[i]-s.neutral_bed.at(i))/scale);
    }
    size_t count=normals.size();
    if(s.dynamic_skin){s.skin_velocity_mm_s.resize(count);s.skin_sticking.resize(count);}
    if(s.recovery>=2)s.viscous_slip.resize(count);
    s.shear_memory.resize(count);s.slip_total=old->slip_total;s.slip_mm.resize(count);
    std::vector<P> d(count),carrier(count);
    // Feed the same two-interface membrane as the character slide path.
    // The load comes from local fat flow, not character skinning.
    Character sheet;
    sheet.triangles=m.triangles;
    ShoulderSkin response;
    std::vector<Vec3> inner(count),outer,innerRest;
    std::vector<double> mask(count,1.);
    auto vector=[](P p){return Vec3{float(p.x),float(p.y),float(p.z)};};
    for(size_t i=0;i<count;++i)
    {
        double depth;
        P p=read(m,i),n=normals[i],v=flow.sample(p,&depth);
        if(reversible)
        {
            P q=p;
            for(int sub=1;sub<=32;sub*=2)
            {
                q=flow.advect(p,1,sub);
                double err=len(flow.advect(q,-1,sub)-p);
                if(err<1e-4 || sub==32)
                {
                    s.inverse_error_mm=std::max(s.inverse_error_mm,err);
                    break;
                }
            }
            s.material_flow[i]=v=q-p;
        }
        carrier[i]=v;
        sheet.positions.push_back(vector(p*.001));
        sheet.normals.push_back(vector(n));
        sheet.fat_mm.push_back(float(std::clamp(depth,2.*scale,24.*scale)));
        response.inner_mm.push_back(dot(v,n));
        inner[i]=vector(v-n*dot(v,n));
    }
    // Transport a coherent patch with the soft tissue. Average along
    // the shell rather than blending nearby, disconnected axillary walls.
    std::vector<int> neighbours(count);
    for(auto f:m.triangles)for(auto i:f)neighbours[i]+=2;
    for(int pass=0;pass<55;++pass)
    {
        auto last=carrier;
        for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
            carrier[i]=carrier[i]+(last[j]-last[i])*(.68/neighbours[i]);
    }
    for(size_t i=0;i<count;++i)
    {
        auto n=normals[i],v=carrier[i];
        response.inner_mm[i]-=dot(v,n);
        auto t=v-n*dot(v,n);
        inner[i][0]-=float(t.x);inner[i][1]-=float(t.y);inner[i][2]-=float(t.z);
    }
    detail::diffuse_interface(sheet,response,mask,scale,&inner,&outer,innerRest);
    for(size_t i=0;i<count;++i)
    {
        P p=read(m,i),n=normals[i],move=reversible?s.material_flow[i]:flow.sample(p);
        double normal=.60*dot(n,move-carrier[i])+.40*response.outer_mm[i];
        P tangent{outer[i][0],outer[i][1],outer[i][2]};
        P e=old->shear_memory[i]-n*dot(old->shear_memory[i],n);
        // Compliant shear spring with a finite yield length. Friction
        // opposes relative slip and is bounded by the normal load proxy.
        double mu=s.skin_friction[i],k=s.skin_tether[i];
        auto tether=(tangent-e)*k;
        auto relative=tangent-tether;
        double limit=mu*(1.1*scale+std::abs(normal));
        if(s.dynamic_skin)
        {
            // Damped inertial predictor, followed by a stick/slip impulse.
            // The normal channel remains independent of the friction cone.
            auto bed=carrier[i]-n*dot(n,carrier[i])+tangent;
            auto v=old->skin_velocity_mm_s.at(i);
            // Predict slip in the moving tissue frame. World velocity
            // would carry the arm through the turnaround a second time.
            auto freeStep=carrier[i]-n*dot(carrier[i],n)
                +(v-n*dot(v,n))*(skin_dt*.31)-e*(k*.5);
            if(s.recovery>=2)
            {
                // Standard linear solid. The delayed branch relaxes while
                // the equilibrium spring retains a restoring force.
                auto z=old->viscous_slip.at(i);
                z=z-n*dot(z,n);
                freeStep=carrier[i]-n*dot(carrier[i],n)
                    +(v-n*dot(v,n))*(skin_dt*.08)-e*(k*.58)-(e-z)*.085;
            }
            auto lag=bed-freeStep;
            double speed=len(lag);
            bool stick=speed<=limit*(old->skin_sticking.at(i)?1.4:.91);
            s.skin_sticking[i]=stick;
            auto shift=stick?bed:freeStep+lag*std::min(1.,.72*limit/std::max(speed,1e-9));
            d[i]=shift+n*(dot(n,carrier[i])+normal);
            continue;
        }
        d[i]=carrier[i]+n*normal+tether+relative*std::min(1.,limit/std::max(1e-9,len(relative)));
    }
    // Preserve local coherence without smearing velocity across air.
    for(int pass=0;pass<4;++pass)
    {
        auto last=d;
        for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
            d[i]=d[i]+(last[j]-last[i])*(.60/neighbours[i]);
    }
    for(size_t i=0;i<count;++i)write(m,i,read(m,i)+d[i]);

    // The freshly extracted soft-tissue boundary supplies only scalar
    // distance and normal. It cannot prescribe a tangential skin coordinate.
    TissueField field(std::span<const AnatomyPart>(&s.adipose_surface,1));
    for(size_t i=0;i<count;++i)
    {
        auto hit=field.sample(read(m,i),45*scale);
        d[i]={};
        if(hit.component<0)continue;
        double gap=hit.distance_mm-2.65*scale;
        double reaction=gap<0?-gap:-.68*std::max(0.,gap-.6*scale);
        d[i]=hit.normal*std::clamp(reaction,-14*scale,16*scale);
    }
    smooth_motion(m,d,10*scale);
    for(size_t i=0;i<count;++i)write(m,i,read(m,i)+d[i]);
    // Smooth developing creases along the shell rather than transporting
    // strain from the deep surface across the axilla.
    std::vector<int> degree(count);
    for(auto f:m.triangles)for(auto i:f)degree[i]+=2;
    for(int pass=0;pass<10;++pass)
    {
        std::fill(d.begin(),d.end(),P{});
        for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
            d[i]=d[i]+(read(m,j)-read(m,i));
        for(size_t i=0;i<count;++i)if(degree[i])
            write(m,i,read(m,i)+d[i]*((.52-1.25*s.skin_tether[i])/degree[i]));
    }
    membrane_relax(s,scale,5);

    // Relax excessive material stretch along the shell. Include the
    // altitude of each rest triangle to detect shear missed by edge tests.
    auto plane=shell_normals(m);
    struct Span {int a,b,c; double t,limit;};
    std::vector<Span> spans;
    spans.reserve(m.triangles.size()*3);
    for(auto f:m.triangles)for(int j=0;j<3;++j)
    {
        int a=f[j],b=f[(j+1)%3],c=f[(j+2)%3];
        auto u=read(s.skin_bind,a)-read(s.skin_bind,b);
        auto v=read(s.skin_bind,c)-read(s.skin_bind,b);
        double t=std::clamp(dot(u,v)/std::max(1e-10,dot(v,v)),0.,1.);
        auto altitude=u-v*t;
        double onset=1.14;
        if(s.recovery>=3)
        {
            // Prefer transverse fibres over the chest and oblique fibres
            // around the sleeve. Direction is measured in the rest metric.
            auto p=read(s.skin_bind,a);
            double sleeve=smooth((std::abs(p.x)/scale-140.)/95.);
            P axis=unit(P{1.,-.85*sleeve,.25});
            double alignment=dot(altitude,axis)/std::max(1e-8,len(altitude));
            onset=1.06-.075*alignment*alignment;
        }
        spans.push_back({a,b,c,t,onset*len(altitude)});
    }
    std::vector<P> x(count);
    for(size_t i=0;i<count;++i)x[i]=read(m,i);
    for(int pass=0;pass<(reversible?64:s.dynamic_skin?48:32);++pass)
        for(auto [a,b,c,t,limit]:spans)
        {
            auto u=x[a]-x[b]-(x[c]-x[b])*t;
            double l2=dot(u,u);
            if(l2<=limit*limit || l2<1.e-10)continue;
            // Gradient of quadratic + quartic tensile energy with
            // bounded projection stiffness for large extensions.
            double stiffness=reversible?.42:.36;
            if(s.recovery)
            {
                double excess=std::sqrt(l2)/std::max(limit,1e-8)-1.;
                stiffness+=std::min(.31,1.8*excess*excess);
            }
            auto q=u*(stiffness*(1.-limit/std::sqrt(l2))/(1.+t*t+(1.-t)*(1.-t)));
            auto tangent=[&](int i){return q-plane[i]*dot(q,plane[i]);};
            x[a]=x[a]-tangent(a);
            x[b]=x[b]+tangent(b)*(1.-t);
            x[c]=x[c]+tangent(c)*t;
        }
    if(s.dynamic_skin)
    {
        // Share area stress among the three mobile corners. Work only
        // in each local tangent plane to preserve the contact response.
        std::vector<double> rest;
        rest.reserve(m.triangles.size());
        for(auto [a,b,c]:m.triangles)
        {
            auto p=read(s.skin_bind,a);
            rest.push_back(len(cross(read(s.skin_bind,b)-p,read(s.skin_bind,c)-p)));
        }
        double totalRest=0;
        for(double a:rest)totalRest+=a;
        std::vector<P> areaGradient(reversible?count:0);
        for(int it=0;it<20;++it)
        {
            // Alternate a global area multiplier with local, strain-
            // dependent triangle impulses. Boundary support stays normal.
            if(reversible && it%5==0)
            {
                std::fill(areaGradient.begin(),areaGradient.end(),P{});
                double area=0;
                for(auto [a,b,c]:m.triangles)
                {
                    auto q=cross(x[b]-x[a],x[c]-x[a]);
                    double l=len(q);area+=l;
                    if(l<1e-9)continue;
                    q=q*(1/l);
                    areaGradient[a]=areaGradient[a]+cross(x[b]-x[c],q);
                    areaGradient[b]=areaGradient[b]+cross(x[c]-x[a],q);
                    areaGradient[c]=areaGradient[c]+cross(x[a]-x[b],q);
                }
                double norm=0;
                for(size_t i=0;i<count;++i)
                {
                    auto &g=areaGradient[i];
                    g=g-plane[i]*dot(g,plane[i]);
                    norm+=dot(g,g);
                }
                double multiplier=std::clamp(.08*(totalRest-area)/std::max(norm,1e-9),-.045,.045);
                for(size_t i=0;i<count;++i)x[i]=x[i]+areaGradient[i]*multiplier;
            }
            size_t f=0;
            for(auto [a,b,c]:m.triangles)
            {
                double target=rest[f++];
                auto N=cross(x[b]-x[a],x[c]-x[a]);
                double area=len(N);
                if(area<1e-8 || target<1e-8)continue;
                N=N*(1/area);
                auto grad=[&](int i,P edge){
                    auto g=cross(edge,N);
                    return g-plane[i]*dot(g,plane[i]);
                };
                auto u=grad(a,x[b]-x[c]),v=grad(b,x[c]-x[a]),w=grad(c,x[a]-x[b]);
                double strain=area/target-1.;
                double modulus=s.recovery?.49+std::min(.28,1.6*strain*strain):.49;
                double dl=modulus*(target-area)/(dot(u,u)+dot(v,v)+dot(w,w)+.04*target);
                x[a]=x[a]+u*dl;x[b]=x[b]+v*dl;x[c]=x[c]+w*dl;
            }
        }
    }
    if(reversible)
    {
        // Distributed restoration of the neutral material metric when
        // regional tissue excursion is small. No pose angle is used.
        double unloaded=1./(1.+std::pow(excursion/28.,2));
        for(size_t i=0;i<count;++i)
        {
            auto offset=s.material_rest[i]-x[i];
            auto tangent=offset-plane[i]*dot(offset,plane[i]);
            double compliance=s.fascia_compliance[i];
            double gain=(.48-.29*compliance)*unloaded;
            x[i]=x[i]+tangent*(gain*std::min(1.,9*scale/std::max(len(tangent),1e-9)));
        }
    }
    for(size_t i=0;i<count;++i)write(m,i,x[i]);
}

// Only the last accepted shell and bounded shear state cross a step.
void measure_slip(ShoulderStudy &s,const ShoulderStudy &old,double scale)
{
    FatFlow flow(s,old,scale);
    auto normals=shell_normals(s.skin_surface);
    for(size_t i=0;i<normals.size();++i)
    {
        auto p=read(old.skin_surface,i),n=normals[i];
        auto relative=read(s.skin_surface,i)-p-(s.recovery==4?s.material_flow[i]:flow.sample(p));
        auto slip=relative-n*dot(relative,n);
        auto e=old.shear_memory[i]+slip;
        e=e-n*dot(e,n);
        if(s.dynamic_skin)
        {
            if(s.recovery>=2)
            {
                auto z=old.viscous_slip.at(i);
                z=z-n*dot(z,n);
                s.viscous_slip[i]=z+(e-z)*(1.-std::exp(-skin_dt/.22));
            }
            s.skin_velocity_mm_s[i]=slip*(1./skin_dt);
            // Move the attachment rest offset along the local tangent
            // when traction exceeds the regional yield threshold.
            double yield=scale*(6.+40.*s.skin_tether[i]);
            double excess=std::max(0.,len(e)-yield);
            e=e*(1.-(s.skin_sticking[i]?.12:.72)*excess/std::max(1e-9,len(e)));
        }
        s.shear_memory[i]=e*std::min(1.,22*scale/std::max(1e-9,len(e)));
        s.slip_mm[i]=len(slip);
        s.slip_total[i]+=s.slip_mm[i];
    }
}
