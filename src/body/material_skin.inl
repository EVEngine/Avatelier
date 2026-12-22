// Scatter and gather with quadratic B-splines. A smooth spatial
// displacement is shared even across the two sides of a tight crease.
void smooth_motion(const AnatomyPart &m,std::vector<P> &d,double pitch)
{
    struct Bin { P shift{}; double mass=0; };
    struct Stencil { int base; double weight[3][3]; };
    std::vector<Stencil> st(d.size());
    P lo=read(m,0),hi=lo;
    for(size_t i=1;i<d.size();++i)
    {
        auto p=read(m,i);
        lo={std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
        hi={std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
    }
    auto size=(hi-lo)*(1/pitch);
    const int nx=int(size.x)+5,ny=int(size.y)+5,nz=int(size.z)+5;
    std::vector<Bin> bins(nx*ny*nz);
    auto visit=[&](const Stencil &t,auto f){
        for(int z=0;z<3;++z)for(int y=0;y<3;++y)for(int x=0;x<3;++x)
            f(bins[t.base+x+nx*(y+ny*z)],t.weight[0][x]*t.weight[1][y]*t.weight[2][z]);
    };
    for(size_t i=0;i<d.size();++i)
    {
        auto q=(read(m,i)-lo)*(1/pitch);
        auto node=[](double x,double *w){
            int j=int(x+.5);
            double f=x-j;
            w[0]=.5*(.5-f)*(.5-f);w[1]=.75-f*f;w[2]=.5*(.5+f)*(.5+f);
            return j;
        };
        auto &t=st[i];
        t.base=node(q.x,t.weight[0])+nx*(node(q.y,t.weight[1])+ny*node(q.z,t.weight[2]));
        visit(t,[&](Bin &b,double w){b.shift=b.shift+d[i]*w;b.mass+=w;});
    }
    for(auto &b:bins)if(b.mass>0)b.shift=b.shift*(1/b.mass);
    for(size_t i=0;i<d.size();++i)
    {
        d[i]={};
        visit(st[i],[&](const Bin &b,double w){d[i]=d[i]+b.shift*w;});
    }
}

// A Lagrangian shell follows a pose-specific Eulerian guide. Never transfer
// connectivity or nearest-vertex IDs from the guide into the material mesh.
void material_skin(ShoulderStudy &s,const ShoulderStudy *prev,double scale)
{
    P o{},axis{};
    for(auto &bone:s.bones)if(bone.name.starts_with("humerus."))
    {
        o=read(bone,0);
        axis=unit(read(bone,bone.xyz.size()/3-1)-o);
        break;
    }
    if(len(axis)<.9)throw std::invalid_argument("missing humerus");
    auto &m=s.skin_surface;
    if(!prev)
    {
        s.skin_bind=m;s.bind_pivot=o;s.bind_axis=axis;
        for(size_t i=0;i<m.xyz.size()/3;++i)
        {
            auto q=(read(m,i)-o)*(1/scale);
            double t=dot(q,axis);
            s.skin_weights.push_back(smooth((t+22)/134)*smooth((103-len(q-axis*t))/46));
        }
        std::vector<int> degree(s.skin_weights.size());
        for(auto f:m.triangles)for(auto i:f)degree[i]+=2;
        for(int pass=0;pass<32;++pass)
        {
            auto v=s.skin_weights;
            for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                s.skin_weights[i]+=.62*(v[j]-v[i])/degree[i];
        }
        return;
    }
    s.skin_bind=prev->skin_bind;s.bind_axis=prev->bind_axis;
    s.bind_pivot=prev->bind_pivot;s.skin_weights=prev->skin_weights;
    auto guide=std::move(m);
    m=prev->skin_surface;
    if(s.membrane)m.xyz=prev->material_xyz;
    // Integrate short increments so even shoulder-cap vertices remain within
    // the narrow band. Re-evaluate both shaft endpoints in material space.
    P last{},direction{};
    for(auto &bone:prev->bones)if(bone.name.starts_with("humerus."))
    {
        last=read(bone,0);
        direction=unit(read(bone,bone.xyz.size()/3-1)-last);
        break;
    }
    auto a=cross(direction,axis);
    double angle=std::atan2(len(a),dot(direction,axis));
    a=unit(a);
    size_t count=m.xyz.size()/3;
    if(!count||s.skin_weights.size()!=count)throw std::invalid_argument("missing skin bind");
    std::vector<P> transport(count);
    for(size_t i=0;i<count;++i)
    {
        double w=s.skin_weights[i];
        transport[i]=last+rotate(read(m,i)-last,a,angle*w)+(o-last)*w-read(m,i);
    }
    smooth_motion(m,transport,17*scale);
    for(size_t i=0;i<count;++i)write(m,i,read(m,i)+transport[i]);
    // Dense buckets in normalized millimetres with a one-cell halo.
    const double pitch=19*scale;
    auto cell=[&](double x){return std::clamp(int(std::floor(x/pitch))+67,1,132);};
    auto index=[&](P p){return cell(p.x)+134*(cell(p.z)+134*cell(p.y-1300*scale));};
    std::vector<int> first(134*134*134,-1),next(guide.xyz.size()/3);
    std::vector<P> normal(next.size());
    for(auto f:guide.triangles)
    {
        auto q=read(guide,f[0]);
        auto n=cross(read(guide,f[1])-q,read(guide,f[2])-q);
        for(auto i:f)normal[i]=normal[i]+n;
    }
    for(int i=0;i<int(next.size());++i)
    {
        auto &head=first[index(read(guide,i))];
        next[i]=head;head=i;
        normal[i]=unit(normal[i]);
    }
    std::vector<int> degree(count);
    for(auto f:m.triangles)for(auto i:f)degree[i]+=2;
    for(int iteration=0;iteration<3;++iteration)
    {
        std::vector<P> d(count);
        for(size_t i=0;i<count;++i)
        {
            P p=read(m,i);
            int id=index(p),best=-1;
            double dist=pitch*pitch;
            for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z)for(int x=-1;x<=1;++x)
                for(int j=first[id+x+134*(z+134*y)];j>=0;j=next[j])
                {
                    auto v=read(guide,j)-p;
                    if(dot(v,v)<dist){dist=dot(v,v);best=j;}
                }
            if(best>=0)
            {
                auto n=normal[best];
                auto diff=read(guide,best)-p;
                d[i]=n*(.76*dot(diff,n));
            }
        }
        smooth_motion(m,d,16*scale);
        // Diffuse tension through the compressed anterior fold while
        // allowing the next guide sweep to restore its normal offset.
        std::vector<P> q(count),lap(count);
        for(size_t i=0;i<count;++i)q[i]=read(m,i)+d[i];
        for(int pass=0;pass<(s.membrane && s.skin_motion==ShoulderMotion::reach?9:4);++pass)
        {
            std::fill(lap.begin(),lap.end(),P{});
            for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                lap[i]=lap[i]+(q[j]-q[i]);
            for(size_t i=0;i<count;++i)if(degree[i])
            {
                double w=s.skin_weights[i];
                double rate=.08+.58*smooth((w+.08)/.35)*smooth((1.15-w)/.55);
                q[i]=q[i]+lap[i]*(rate/degree[i]);
            }
        }
        for(size_t i=0;i<count;++i)d[i]=q[i]-read(m,i);
        // Reject local collapse relative to the incoming triangle, including
        // at the crease where opposing guide normals can switch sides.
        for(int step=0;step<8;++step)
        {
            bool ok=true;
            for(auto f:m.triangles)
            {
                auto [i,j,k]=f;
                auto u=read(m,j)-read(m,i),v=read(m,k)-read(m,i);
                auto n=cross(u,v);
                auto after=cross(u+d[j]-d[i],v+d[k]-d[i]);
                if(dot(after,n)>=.68*dot(n,n))continue;
                auto mean=(d[i]+d[j]+d[k])*(1./3);
                for(auto id:f)d[id]=(d[id]+mean)*.5;
                ok=false;
            }
            if(ok)break;
        }
        for(size_t i=0;i<count;++i)write(m,i,read(m,i)+d[i]);
    }
}
