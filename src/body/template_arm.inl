// Apply atlas support ratios in radial/tangential material coordinates.
// Keep the origin and footprint rings unchanged.
void fit_atlas(ShoulderStudy &s)
{
    const auto &atlas = detail::arm_atlas();
    for(int h=0;h<11;++h)
    {
        auto &m=s.arm_heads[h];
        for(int i=1;i<24;++i)
        {
            P c{};
            for(int j=0;j<16;++j)c=c+read(m,i*16+j)*(1./16);
            double w=std::sin(i*std::numbers::pi/24);
            for(int j=0;j<16;++j)
            {
                auto p=read(m,i*16+j);
                double factor=std::clamp(atlas[h][i][j],.48,1.55);
                double deep=std::max(0.,-std::cos(j*std::numbers::pi/8));
                double inset=h<2?.13*deep:h==2?.09*(1-deep):h==6?.035:0.;
                write(m,i*16+j,c+(p-c)*(1+w*(.22*(factor-1)-inset)));
            }
        }
    }
}

// Swept edge pairs. A segment pair intersects when its Minkowski
// parallelogram contains zero. Test both moving halves and both orientations.
void sweep_edges(ShoulderStudy &s,const ShoulderStudy &prev,double scale)
{
    struct Box {
        P lo{1e8,1e8,1e8},hi{-1e8,-1e8,-1e8};
        void add(P p){
            lo={std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
            hi={std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
        }
        bool intersects(const Box &b)const{
            return lo.x<=b.hi.x && hi.x>=b.lo.x && lo.y<=b.hi.y && hi.y>=b.lo.y && lo.z<=b.hi.z && hi.z>=b.lo.z;
        }
    };
    struct Edge{int a,b;Box bounds;};
    struct Block{Box bounds;std::vector<Edge> edges;};
    std::vector<Block> blocks(275);
    std::vector<P> old(4400),now(4400),delta(4400);
    std::vector<int> count(4400);
    for(int h=0;h<11;++h)
    {
        for(int i=0;i<400;++i)
        {
            old[400*h+i]=read(prev.arm_heads[h],i);
            now[400*h+i]=read(s.arm_heads[h],i);
        }
        for(auto f:s.arm_heads[h].triangles)
            for(int j=0;j<3;++j)
            {
                int a=f[j]+400*h,b=f[(j+1)%3]+400*h;
                if(a>=b)continue; // oriented closed shell
                auto &block=blocks[a/16];
                Edge edge{a,b,{}};
                for(auto p:{old[a],old[b],now[a],now[b]}){edge.bounds.add(p);block.bounds.add(p);}
                block.edges.push_back(edge);
            }
    }
    for(int i=0;i<275;++i)for(int j=(i/25+1)*25;j<275;++j)
    {
        if(!blocks[i].bounds.intersects(blocks[j].bounds))continue;
        for(auto &e:blocks[i].edges)if(e.bounds.intersects(blocks[j].bounds))
            for(auto &f:blocks[j].edges)if(e.bounds.intersects(f.bounds))
            {
                auto quad=[&](auto &p){return std::array<P,4>{p[e.a]-p[f.a],p[e.b]-p[f.a],p[e.b]-p[f.b],p[e.a]-p[f.b]};};
                auto a=quad(old),b=quad(now);
                P n{};double t=1;
                for(int k:{1,3})for(int l:{0,2})
                    entering_face({},{},{a[l],a[k],a[2-l]},{b[l],b[k],b[2-l]},n,t);
                if(t==1)continue;
                ++s.edge_hits_ccd;
                auto step=n*(.5*std::clamp(dot(b[0],n)+.05*scale,0.,.25*scale));
                for(int id:{e.a,e.b}){delta[id]=delta[id]-step;++count[id];}
                for(int id:{f.a,f.b}){delta[id]=delta[id]+step;++count[id];}
            }
    }
    for(int i=0;i<4400;++i)if(count[i] && i%400>=16 && i%400<384)
        write(s.arm_heads[i/400],i%400,now[i]+delta[i]*(1./count[i]));
}

// Independent material sheet with rest-length tension, second difference
// bending, normal support and limited material slip.
void relax_sheet(ShoulderStudy &s,const ShoulderStudy *prev,double scale)
{
    auto &m=s.arm_sheet;
    std::vector<P> x(2800),base(2800),normal(2800);
    for(int i=0;i<2800;++i)
    {
        auto &a=s.arm_heads[i/400];int j=i%400,r=j/16*16;
        auto u=read(a,r+(j+1)%16)-read(a,r+(j+15)%16);
        auto v=read(a,std::min(j,383)+16)-read(a,std::max(j,16)-16);
        normal[i]=unit(cross(u,v));
        base[i]=read(a,j)+normal[i]*(.85*scale);
        x[i]=base[i];
        if(prev)
        {
            auto d=read(prev->arm_sheet,i)-read(prev->arm_heads[i/400],j);
            x[i]=x[i]+(d-normal[i]*dot(d,normal[i]))*.22;
        }
    }
    s.sheet_bind=prev?prev->sheet_bind:base;
    for(int pass=0;pass<12;++pass)
    {
        auto link=[&](int i,int j){
            P d=x[j]-x[i];double l=len(d);
            auto f=d*(.19*(l-len(s.sheet_bind[i]-s.sheet_bind[j]))/std::max(l,1e-8));
            x[i]=x[i]+f;x[j]=x[j]-f;
        };
        for(int i=0;i<2800;++i)
        {
            link(i,i/16*16+(i+1)%16);
            if(i%400<384)link(i,i+16);
        }
        auto y=x;
        for(int i=0;i<2800;++i)
        {
            if(i%400<16 || i%400>=384){x[i]=base[i];continue;}
            auto bend=y[i-16]+y[i+16]+y[i/16*16+(i+15)%16]+y[i/16*16+(i+1)%16]-y[i]*4;
            auto d=y[i]+bend*.035-base[i];
            double gap=dot(d,normal[i]);
            auto tangent=d-normal[i]*gap;
            x[i]=base[i]+normal[i]*std::clamp(.28*gap,-.3*scale,.65*scale)
                +tangent*std::min(.76,1.6*scale/std::max(1e-8,len(tangent)));
        }
    }
    s.sheet_slip=0;
    for(int i=0;i<2800;++i)
    {
        write(m,i,x[i]);
        P d=x[i]-base[i];
        s.sheet_slip=std::max(s.sheet_slip,len(d-normal[i]*dot(d,normal[i])));
    }
}
