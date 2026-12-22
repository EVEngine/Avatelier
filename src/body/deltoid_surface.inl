// One double-sided fan. The three coloured audit parts below are closed
// partitions of this lattice, never three independently relaxed surfaces.
void rebuild_deltoid(ShoulderStudy &s, const ShoulderStudy *previous, double scale,
                      Side side, ShoulderMotion motion, double degrees, bool unified)
{
    constexpr int rows = 21, cols = 25, layer = rows*cols;
    auto id = [](int i,int j) { return i*cols+j; };
    const double sign = side == Side::left ? 1. : -1.;
    const auto first = part_index(s,"deltoid_anterior");
    if (part_index(s,"deltoid_lateral")!=first+1 || part_index(s,"deltoid_posterior")!=first+2)
        throw std::invalid_argument("unexpected deltoid order");
    std::vector<AnatomyPart> shaft, chest;
    for (auto &m : s.bones)
        if (m.name.starts_with("humerus."))
            shaft.push_back(m);
    for (auto &m : s.solved)
        if (m.group.starts_with("pectoralis"))
            chest.push_back(m);
    if (shaft.size()!=1 || !(scale>0))
        throw std::invalid_argument("invalid humerus");
    TissueField bone(shaft), pec(chest);
    auto &h = shaft.front();
    P origin = read(h,0), axis = unit(read(h,h.xyz.size()/3-1)-origin);
    auto &front = s.raw[first];
    P end = read(front,front.xyz.size()/3-1)-origin;
    double length = dot(end,axis);
    P lateral = unit(end-axis*length);
    double twist = motion == ShoulderMotion::twist ? degrees*std::numbers::pi/180 : 0;
    // Remove shaft twist from the shoulder frame. Reintroduce it gradually
    // towards the insertion, while the proximal band stays on the girdle.
    lateral = rotate(lateral,axis,sign*twist);
    P anterior = cross(axis,lateral)*sign;
    std::array<double,3> start{},spread{};
    for (int k=0;k<3;++k)
    {
        auto p = read(s.driven[first+k],0)-origin;
        start[k] = dot(p,axis);
        spread[k] = len(p-axis*start[k]);
    }
    auto interp = [](auto &a,double u) {
        int k = u<=0 ? 0 : 1;
        return std::lerp(a[k],a[k+1],smooth(u+1-k));
    };
    std::array<P,layer> centre{},normal{};
    std::array<double,layer> deep{},goal{},radius{},low{};
    auto &history = s.cap_offsets_mm;
    history.resize(layer);
    if (previous && previous->cap_offsets_mm.size()!=layer)
        throw std::invalid_argument("missing deltoid motion state");
    for (int i=0;i<rows;++i)
    {
        double t = i/double(rows-1);
        double waist = unified ? smooth((t-.47)/.53) : smooth((t-.43)/.57);
        double pulse = std::pow(std::max(0.,std::sin(t*std::numbers::pi)),.8);
        
        // Couple to the underlying tetrahedral driver through robust ring
        // widths, so a single spiked vertex cannot stretch the whole fan.
        std::array<double,3> load{};
        for (int k=0;k<3;++k)
        {
            auto &driver = s.solved[first+k];
            size_t rings = (driver.xyz.size()/3-2)/24;
            size_t row = std::min(rings-1,size_t(t*rings));
            std::array<double,12> diam{};
            for (int q=0;q<12;++q)
                diam[q]=len(read(driver,1+row*24+q)-read(driver,13+row*24+q));
            std::sort(diam.begin(),diam.end());
            load[k]=std::clamp((diam[5]+diam[6])*.5/scale-30.,-12.,12.);
        }
        for (int j=0;j<cols;++j)
        {
            int n=id(i,j);
            double u=j/12.-1, edge=std::abs(u);
            double taper=std::pow(std::max(0.,1-u*u),.56);
            double z0=std::clamp(interp(start,std::clamp(1.45*u,-1.,1.))/scale,-54.,-5.);
            double z=std::lerp(z0*scale,length,t);
            double arc = 2.28 + .36*u;
            // Preserve the clavicular origin, reducing the anterior
            // sweep through the pectoral margin during external rotation.
            double theta=-u*std::lerp(arc,.65,waist)-twist*smooth(t);
            theta-=.56*twist*std::max(0.,-u)*(1-smooth(t));
            if (!s.arm_heads.empty())
                theta-=(.10+.74*twist)*std::max(0.,-u)*(1-smooth(t));
            centre[n]=origin+axis*z;
            normal[n]=lateral*std::cos(theta)+anterior*std::sin(theta);
            double base=std::lerp(19.,12.,smooth(t/.86));
            double originWidth=std::clamp(interp(spread,std::clamp(1.45*u,-1.,1.))/scale,14.,45.);
            base=std::lerp(originWidth,base,smooth(t/.24));
            auto hit=bone.sample(centre[n]+normal[n]*(base*scale),12*scale);
            deep[n]=base*scale;
            if (hit.component>=0)
                deep[n]+=std::clamp(.65*scale-hit.distance_mm,0.,24.*scale);
            double ridge=std::cos(3*std::numbers::pi*u);
            double belly=std::exp(-std::pow((t-.42-.07*u)/.31,2));
            double crest=(22+3*ridge+4*belly)*pulse*taper;
            if (unified)
                crest=(20+1.8*ridge+2*belly)*pulse*taper;
            if (!s.arm_heads.empty())
                crest*=1.-.19*smooth((t-.47)/.36)+.08*std::exp(-std::pow((t-.34)/.16,2));
            if (s.volumetric)
                crest*=1.-.14*std::exp(-std::pow((t-.40)/.20,2));
            double activation=interp(load,std::clamp(1.45*u,-1.,1.));
            double thickness=3.2+crest+activation*.19*pulse*taper;
            goal[n]=deep[n]+scale*thickness;
            low[n]=deep[n]+2.4*scale;
            // Two entire rows at each end bind the deep sheet. The
            // superficial sheet can still bend and expand over the footprint.
            if (i<2 || i>=rows-2)
                s.cap_attachment.push_back(n+layer);
            auto hitP=pec.sample(centre[n]+normal[n]*goal[n],2*scale);
            if (hitP.component>=0 && hitP.distance_mm<.8*scale)
                goal[n]=std::max(low[n],goal[n]-std::min(5*scale,.8*scale-hitP.distance_mm));
            radius[n]=goal[n];
            if (previous)
                radius[n]+=previous->cap_offsets_mm[n]*.18;
        }
    }
    // Bounded discrete bending on the material grid. Penalise curvature
    // in both directions across the shared columns 8 and 16.
    for (int pass=0;pass<14;++pass)
    {
        auto next=radius;
        for (int i=1;i<rows-1;++i)
            for (int j=1;j<cols-1;++j)
            {
                int n=id(i,j);
                double target=goal[n];
                if (previous)
                    target+=.16*previous->cap_offsets_mm[n];
                double value=.33*target+.67*radius[n];
                for (int stride : {1,cols})
                {
                    double mid=.5*(radius[n-stride]+radius[n+stride]);
                    double curvature=radius[n]-mid;
                    value-=.24*curvature+.15*(curvature-std::clamp(curvature,-.75*scale,.75*scale));
                }
                if (s.volumetric)
                {
                    // Bound axial second difference away from the attachment rows.
                    double mean=.5*(radius[n-cols]+radius[n+cols]);
                    double bound=scale*(.32+1.8*std::pow((i-10)/10.,4));
                    value=std::lerp(value,std::clamp(value,mean-bound,mean+bound),.48);
                }
                next[n]=std::max(low[n],value);
            }
        radius=next;
    }
    auto &cap=s.deltoid_surface;
    cap.name="deltoid_fan";
    cap.tissue=Tissue::muscle;
    cap.group=front.group;
    cap.sheetColumns=cols;
    cap.xyz.resize(6*layer);
    for (int n=0;n<layer;++n)
    {
        history[n]=radius[n]-goal[n];
        write(cap,n,centre[n]+normal[n]*radius[n]);
        write(cap,n+layer,centre[n]+normal[n]*deep[n]);
    }
    auto partition=[&](AnatomyPart &m,int begin,int width) {
        int half=rows*width;
        m.sheetColumns=width;
        m.triangles.clear();
        if (&m!=&cap)
        {
            m.xyz.resize(half*6);
            for (int face=0;face<2;++face)
                for (int i=0;i<rows;++i)
                    for (int j=0;j<width;++j)
                        write(m,face*half+i*width+j,read(cap,face*layer+id(i,begin+j)));
        }
        auto quad=[&](unsigned a,unsigned b,unsigned c,unsigned d) {
            if (sign<0)
                std::swap(b,d);
            m.triangles.push_back({a,b,c});
            m.triangles.push_back({a,c,d});
        };
        for (int i=0;i<rows-1;++i)
            for (int j=0;j<width-1;++j)
            {
                int a=i*width+j,b=a+width,c=b+1,d=a+1;
                quad(a,b,c,d);
                quad(a+half,d+half,c+half,b+half);
                auto edge=[&](int l,int r){quad(r,l,l+half,r+half);};
                if (!i) edge(d,a);
                if (i==rows-2) edge(b,c);
                if (!j) edge(a,b);
                // Opposite seam walls must use the same diagonal even
                // for non-planar quads, with opposite face winding.
                if (j==width-2) quad(c,c+half,d+half,d);
            }
    };
    partition(cap,0,cols);
    // The neutral union across the four study bodies is approximately
    // 95 percent of summed unloaded driver volume (including settling).
    double reference=0;
    for (size_t k=first;k<first+3;++k)
        reference+=.95*muscle_volume_mm3(s.rest[k]);
    std::array<double,layer> cost{};
    for (int i=0;i<rows;++i)
        for (int j=0;j<cols;++j)
        {
            double t=i/double(rows-1), u=j/12.-1;
            cost[id(i,j)]=scale*std::pow(std::max(0.,std::sin(std::numbers::pi*t)),.56)*
                (.34+.66*std::pow(1-u*u,.6))*
                (.23+1.32*std::pow(std::sin(std::numbers::pi*u*.76),2))*(1+.04*u);
            if (unified)
            {
                double shoulder=std::exp(-std::pow((t-.4)/.22,2));
                double distal=std::exp(-std::pow((t-.79)/.17,2));
                cost[id(i,j)]*=s.volumetric?1.-.24*shoulder-.10*distal:s.arm_heads.empty()?1.-.14*shoulder+.21*distal:1.+.09*shoulder-.32*distal;
            }
        }
    double lo=0,hi=60;
    for (int pass=0;pass<14;++pass)
    {
        double gain=(lo+hi)*.5;
        for (int n=0;n<layer;++n)
            write(cap,n,centre[n]+normal[n]*(radius[n]+cost[n]*gain));
        if (muscle_volume_mm3(cap)<reference)
            lo=gain;
        else
            hi=gain;
    }
    for (int k=0;k<3;++k)
        partition(s.solved[first+k],8*k,9);
}
