// Conserve deposited volume on the material sheet, not the number of voxels.
void migrate_cap_fat(ShoulderStudy &s,const Dimensions &dims,double scale)
{
    auto &cap=s.deltoid_surface;
    std::array<double,525> area{},mass{},initial{},pressure{};
    for (auto f:cap.triangles)
    {
        if (std::max({f[0],f[1],f[2]})>=525) continue;
        auto a=read(cap,f[0]);
        double share=len(cross(read(cap,f[1])-a,read(cap,f[2])-a))/6.;
        for (auto j:f) area[j]+=share;
    }
    for (int k=0;k<525;++k)
    {
        double width=len(read(cap,k)-read(cap,k+525))/scale;
        initial[k]=mass[k]=area[k]*std::clamp(adipose(dims,read(cap,k),.57),3.*scale,14.*scale);
        pressure[k]=std::clamp((width-14.)*.19,0.,6.)*scale;
    }
    for (int pass=0;pass<12;++pass)
        for (int k=0;k<525;++k)
            for (int stride:{1,25})
            {
                int j=k+stride;
                if (j>=525 || (stride==1 && j%25==0)) continue;
                double a=std::max(1e-8,area[k]),b=std::max(1e-8,area[j]);
                double flux=.32*(mass[k]/a+pressure[k]-mass[j]/b-pressure[j])/(1/a+1/b);
                flux=std::clamp(flux,-.2*mass[j],.2*mass[k]);
                mass[k]-=flux;
                mass[j]+=flux;
            }
    for (int k=0;k<525;++k)
    {
        s.cap_fat_mm.push_back(mass[k]/std::max(1e-8,area[k]));
        s.fat_moved_mm3+=.5*std::abs(mass[k]-initial[k]);
        s.fat_balance_mm3+=mass[k]-initial[k];
    }
}


// P10.13: use the fan as the material boundary of the actual output solid.
// Only the predictor keeps the three legacy lofts.
void solve_cap_solid(ShoulderStudy &s, const ShoulderStudy *prev, const Dimensions &dims, double scale, Side side)
{
    auto &cap=s.deltoid_surface;
    constexpr int w=25, layer=525, count=1050;
    const int base=s.cap_node_start;
    const int firstTet=s.cap_tet_start;
    if (cap.xyz.size()!=3*count || (prev && prev->cap_rest.size()!=5760))
        throw std::invalid_argument("incompatible cap state");
    s.predictor_nodes=s.solid_nodes_mm;
    auto &x=s.solid_nodes_mm;
    x.resize(base);
    x.reserve(base+1530);
    s.elements.resize(firstTet);
    for (int i=0;i<count;++i)
        x.push_back(read(cap,i));
    std::erase_if(s.footprints,[&](auto f){return f[0]>=base;});
    while (!s.fibers.empty() && s.fibers.back().front()>=base)
    {
        s.fibers.pop_back();
        s.fiber_strain.pop_back();
    }
    std::vector<AnatomyPart> collar, shelf, spine, chest;
    for (auto &b:s.bones)
    {
        if (b.name.starts_with("clavicle")) collar.push_back(b);
        if (b.name.starts_with("acromion")) shelf.push_back(b);
        if (b.name.starts_with("scapular_spine") || b.name.starts_with("scapula.")) spine.push_back(b);
    }
    for (auto &m:s.solved)
        if (m.group.starts_with("pectoralis")) chest.push_back(m);
    if (collar.empty() || shelf.empty() || spine.empty() || chest.empty())
        throw std::invalid_argument("missing fascial support");
    TissueField clav(collar), ac(shelf), blade(spine), pec(chest);
    // Sliding fascia attached at the distal clavicle, acromion and scapular spine.
    // Separate normal seating from shear. The latter is limited in mm.
    for (int j=0;j<w;++j)
    {
        auto &bone=j<8?clav:j<17?ac:blade;
        P deep=x[base+layer+j];
        auto sample=bone.sample(deep);
        P anchor=deep+sample.normal*(.8*scale-sample.distance_mm);
        P residual{};
        if (prev)
        {
            residual=prev->cap_fascia.at(j)-prev->cap_anchors.at(j);
            residual=residual-sample.normal*dot(residual,sample.normal);
        }
        P pull=x[base+layer+w+j]-deep;
        P shear=(pull-sample.normal*dot(pull,sample.normal))*.21+residual*.35;
        shear=shear*std::min(1.,3.5*scale/std::max(1e-9,len(shear)));
        s.cap_anchors.push_back(anchor);
        s.cap_fascia.push_back(anchor+shear);
        s.cap_slide_mm=std::max(s.cap_slide_mm,len(shear));
    }
    for (int i=0;i<5;++i)
        for (int j=0;j<w;++j)
        {
            P force{};
            for (int k=-2;k<=2;++k)
            {
                int q=std::clamp(j+k,0,w-1);
                P d=s.cap_fascia[q]-x[base+layer+q];
                force=force+d*(std::min(1.,4*scale/std::max(1e-8,len(d)))*.2);
            }
            int a=base+i*w+j;
            x[a+layer]=x[a+layer]+force*(.65*(1.-i/5.));
            x[a]=x[a]+force*(.48*(1.-i/5.));
        }
    if (!s.arm_heads.empty())
    {
        // Move the two sheets together. Diffuse contact across neighbouring
        // columns before creating the cell centres to avoid isolated dents.
        for(int pass=0;pass<4;++pass)
        {
            std::array<P,layer> delta{};
            for(int i=0;i<21;++i)
                for(int j=0;j<8;++j)
                {
                    int n=i*w+j;
                    for(int face:{0,layer})
                    {
                        auto hit=pec.sample(x[base+n+face],3*scale);
                        if(hit.component<0) continue;
                        double push=std::clamp(1.6*scale-hit.distance_mm,0.,1.2*scale);
                        if(push>len(delta[n]))delta[n]=hit.normal*push;
                    }
                }
            for(int i=0;i<21;++i)
                for(int j=0;j<9;++j)
                {
                    int n=i*w+j;
                    P d=delta[n]*.44;
                    for(int k:{-1,1}) d=d+(delta[i*w+std::max(0,j+k)]+delta[std::clamp(i+k,0,20)*w+j])*.14;
                    for(int f:{0,layer}) x[base+n+f]=x[base+n+f]+d;
                }
        }
    }
    for (int i=0;i<20;++i)
        for (int j=0;j<24;++j)
        {
            int a=base+i*w+j,b=a+w,c=b+1,d=a+1;
            int o=int(x.size());
            P centre{};
            for (int n:{a,b,c,d}) centre=centre+(x[n]+x[n+layer])*.125;
            x.push_back(centre);
            auto quad=[&](int u,int v,int r,int t) {
                if (side==Side::right) std::swap(v,t);
                s.elements.push_back({o,u,v,r});
                s.elements.push_back({o,u,r,t});
            };
            quad(a,b,c,d);
            quad(a+layer,d+layer,c+layer,b+layer);
            quad(a,d,d+layer,a+layer);
            // Match the next cell's proximal diagonal; preserve the
            // original surface winding at the distal boundary.
            if (i==19) quad(c,b,b+layer,c+layer);
            else quad(b,b+layer,c+layer,c);
            quad(b,a,a+layer,b+layer);
            quad(c,c+layer,d+layer,d);
            if (i==0 || i==19)
            {
                s.footprints.push_back({a+layer,d+layer,c+layer});
                s.footprints.push_back({a+layer,c+layer,b+layer});
            }
        }
    auto volume=[&](auto ids){
        auto [a,b,c,d]=ids;
        return dot(x[b]-x[a],cross(x[c]-x[a],x[d]-x[a]));
    };
    // Pressure across cell boundaries and a positive oriented-volume barrier.
    for (int pass=0;pass<48;++pass)
    {
        bool valid=true;
        for (int k=firstTet;k<int(s.elements.size());++k)
        {
            auto ids=s.elements[k];
            auto [o,a,b,c]=ids;
            double v=volume(ids);
            double limit=.09*scale*scale*scale;
            bool bad=v<limit;
            if (!bad && (pass>=4 || !prev)) continue;
            valid &= !bad;
            double ref=prev?prev->cap_rest[k-firstTet]:limit;
            double diff=bad?limit*1.5-v:.018*(ref-v);
            P A=x[a]-x[o],B=x[b]-x[o],C=x[c]-x[o];
            std::array<P,4> g{{{},cross(B,C),cross(C,A),cross(A,B)}};
            g[0]=(g[1]+g[2]+g[3])*(-1);
            double norm=1e-12;
            for (int l=0;l<4;++l)
                norm+=dot(g[l],g[l])*(l?.24:1.);
            for (int l=0;l<4;++l)
                x[ids[l]]=x[ids[l]]+g[l]*((l?.24:1.)*diff/norm);
        }
        if (valid && pass>=4) break;
    }
    s.bind_mm.resize(base);
    for (size_t n=base;n<x.size();++n)
        s.bind_mm.push_back(prev?prev->bind_mm.at(n):x[n]);
    double error=s.pre_cap_error;
    s.inverted_tets=s.pre_cap_flips;
    s.tet_flips_mm.resize(s.pre_cap_flips);
    s.cap_min_mm3=1e9;
    for (int k=firstTet;k<int(s.elements.size());++k)
    {
        auto ids=s.elements[k];
        double v=volume(ids);
        s.cap_min_mm3=std::min(s.cap_min_mm3,v/6);
        s.cap_rest.push_back(prev?prev->cap_rest[k-firstTet]:std::max(v,1e-8));
        error+=std::abs(v/s.cap_rest.back()-1);
        if (v<=0)
        {
            ++s.inverted_tets;
            s.tet_flips_mm.push_back(x[ids[0]]);
        }
    }
    s.tetrahedra=int(s.elements.size());
    s.tet_error=error/s.tetrahedra;
    for (int i=0;i<count;++i) write(cap,i,x[base+i]);
    int first=int(part_index(s,"deltoid_anterior"));
    for (int k=0;k<3;++k)
        for (int i=0;i<42;++i)
            for (int j=0;j<9;++j)
                write(s.solved[first+k],9*i+j,x[base+i*w+8*k+j]);
    for (int j=0;j<w;++j)
    {
        auto &fiber=s.fibers.emplace_back();
        double length=0;
        for (int i=0;i<21;++i)
        {
            int n=base+i*w+j;
            if (i) length+=len(x[n]-x[n-w]);
            fiber.push_back(n);
        }
        s.cap_lengths.push_back(prev?prev->cap_lengths[j]:length);
        s.fiber_strain.push_back(length/s.cap_lengths.back()-1);
    }
    // Measure the nearest pectoral surface at each anterior margin station.
    // Use a strip rather than a single arbitrary edge sample.
    for (int i=0;i<21;++i)
    {
        double gap=1e6;
        for (int j=0;j<5;++j)
            for (int face:{0,layer})
                gap=std::min(gap,pec.sample(x[base+face+i*w+j]).distance_mm);
        s.cap_gaps_mm.push_back(gap);
    }
    migrate_cap_fat(s,dims,scale);
}
