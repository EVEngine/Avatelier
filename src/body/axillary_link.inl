// Intermuscular septum between long biceps and lateral triceps.
// Pull only the facing flanks. Material stations share a shaft coordinate.
void close_lateral_gap(ShoulderStudy &s,double scale)
{
    auto &a=s.arm_heads[0],&b=s.arm_heads[5];
    for(int r=13;r<=21;++r)
    {
        int k=int(std::round((r-24*.19)/.81));
        int ia=0,ib=0;double d=1e8;
        for(int i=0;i<16;++i)for(int j=0;j<16;++j)
        {
            double l=len(read(a,r*16+i)-read(b,k*16+j));
            if(l<d){d=l;ia=i;ib=j;}
        }
        if(d<5*scale)continue;
        auto u=unit(read(b,k*16+ib)-read(a,r*16+ia));
        double w=std::sin((r-12)*std::numbers::pi/10.);
        for(int j=-3;j<=3;++j)
        {
            double amount=std::min(2.2*scale,.32*(d-5*scale))*w*std::exp(-.22*j*j);
            int i=16*r+(ia+j+16)%16,l=16*k+(ib+j+16)%16;
            write(a,i,read(a,i)+u*amount);
            write(b,l,read(b,l)-u*amount);
        }
    }
}

void connect_folds(ShoulderStudy &s, double scale, double lift)
{
    auto &p=s.fascia_mm;
    auto &front=s.solved[part_index(s,"pectoralis_costal")];
    auto &back=s.solved[part_index(s,"latissimus_thoracic")];
    auto &major=s.solved[part_index(s,"teres_major")];
    auto &clav=s.solved[part_index(s,"pectoralis_clavicular")];
    auto rail=[](const AnatomyPart &m,double t,int col){
        int w=m.sheetColumns;
        double f=(int(m.xyz.size()/6)/w-1)*t;
        int i=int(f);
        return read(m,i*w+col)*(1-f+i)+read(m,(i+1)*w+col)*(f-i);
    };
    // Two attachment rails bound an open recess. The centre is a
    // compliant roof, with much less padding than either lip.
    for(int r=0;r<=24;++r)
    {
        double t=r/24.,w=std::sin(t*std::numbers::pi);
        P a=rail(front,.29+.709*t,front.sheetColumns-1);
        P b=rail(back,.29+.709*t,2);
        b=b+(read(major,1+24*std::min(9,int(t*10)))-b)*(.28*t);
        for(int j=0;j<=16;++j)
        {
            int k=17*r+j;
            double u=j/16.,arch=4*u*(1-u),lip=std::exp(-170*std::pow(u-.13,2))+std::exp(-170*std::pow(u-.87,2));
            auto rim=a*(1-u)+b*u;
            p[k]=p[k]+(rim-p[k])*(.42*(1-arch));
            p[k].y+=scale*w*((7+13*lift)*arch*arch-3.*lip);
            s.membrane_mm[k]*=.68+.5*lip;
        }
    }
    // A continuous 21 x 7 strip with a shallow central groove.
    auto &m=s.pectoral_sheet;
    m.name="pectoral_sheet";m.xyz.resize(21*7*3);
    for(int r=0;r<=20;++r)
    {
        double t=r*.05;
        auto a=rail(clav,.48+.51*t,0);
        auto b=read(s.deltoid_surface,r*25);
        for(int j=0;j<7;++j)
        {
            double u=j/6.;
            auto q=a*(1-u)+b*u;
            q.z-=scale*2.5*4*u*(1-u);
            unsigned k=7*r+j;write(m,k,q);
            if(r && j)
            {
                m.triangles.push_back({k-8,k-7,k});
                m.triangles.push_back({k-8,k,k-1});
            }
        }
    }
}

// One common pressure chain per exposed arm sample. The nodes are
// actual muscle and sheet particles and the nearest exterior vertices.
// Rest spacings come from the material columns, not the current skin.
void tissue_exchange(ShoulderStudy &s,double scale)
{
    auto &skin=s.skin_surface,&fat=s.adipose_surface;
    struct Column{int h,k,f,z;P n;double rest;};
    std::vector<Column> links;
    auto nearest=[&](const AnatomyPart &m,P p){
        double best=45*45*scale*scale;int id=-1;
        for(int i=0;i<int(m.xyz.size()/3);++i)
        {
            auto d=read(m,i)-p;
            if(dot(d,d)<best){best=dot(d,d);id=i;}
        }
        return id;
    };
    for(int h:{0,1,3,4,5,6})
        for(int i=3;i<=21;i+=2)for(int j:{0,2,14})
        {
            int k=i*16+j;
            auto a=read(s.arm_heads[h],k);
            auto n=unit(a-read(s.arm_heads[h],i*16+(j+8)%16));
            double t=i/24.;
            if(h==3)t*=.55;
            if(h==5)t=.19+.81*t;
            if(h==6)t=.27+.73*t;
            double rest=std::clamp(s.regional_depth[24*int(std::round(t*24))+(int(std::round((std::array<double,7>{68,113,90,156,226,320,274})[h]/15))+24)%24],4.*scale,18.*scale);
            int f=nearest(fat,a+n*(rest+scale));
            if(f<0)continue;
            auto q=read(fat,f);
            if(dot(q-a,n)<2*scale||len(q-a)>29*scale)continue;
            int z=nearest(skin,q+n*(2*scale));
            if(z>=0 && len(read(skin,z)-q)<8*scale)links.push_back({h,k,f,z,n,rest});
        }
    s.coupling_columns=int(links.size());
    std::vector<P> dm(2800),df(2800),da(fat.xyz.size()/3),ds(skin.xyz.size()/3);
    for(int pass=0;pass<(s.fixed_skin?9:6);++pass)
    {
        if(s.fixed_skin && pass%2)
        {
            // Redistribute interface traction before the next reverse sweep.
            auto spread=[](const AnatomyPart &m,std::vector<P> &d){
                auto v=d;
                std::vector<int> degree(d.size());
                for(auto f:m.triangles)for(auto i:f)degree[i]+=2;
                for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                    d[i]=d[i]+(v[j]-v[i])*(.32/degree[i]);
            };
            spread(skin,ds);spread(fat,da);
            std::reverse(links.begin(),links.end());
        }
        for(auto [h,k,f,z,n,r]:links)
        {
            int id=h*400+k;
            auto spring=[&](P a,P b,P &x,P &y,double d,double stiffness){
                double error=dot(b+y-a-x,n)-d;
                auto step=n*std::clamp(error*stiffness,-.14*scale,.14*scale);
                x=x+step;y=y-step;
            };
            auto m=read(s.arm_heads[h],k),u=read(s.arm_sheet,id),v=read(fat,f),w=read(skin,z);
            spring(v,w,da[f],ds[z],1.9*scale,.14);
            spring(u,v,df[id],da[f],r,.045);
            spring(m,u,dm[id],df[id],.85*scale,.13);
        }
        }
    // The roof and the pectoral strip share the same adipose and skin
    // degrees of freedom. Their attachment rails remain on the muscle.
    auto couple=[&](P center,P n){
        int f=nearest(fat,center+n*(7*scale));
        if(f<0)return center;
        P a=read(fat,f);
        int z=nearest(skin,a+n*(1.9*scale));
        if(z<0 || len(a-center)>22*scale || len(read(skin,z)-a)>7*scale)return center;
        auto d=dot(read(skin,z)+ds[z]-a-da[f],n)-1.9*scale;
        auto traction=n*std::clamp(d*.09,-.18*scale,.18*scale);
        ds[z]=ds[z]-traction;da[f]=da[f]+traction;
        auto shift=n*std::clamp((dot(a+da[f]-center,n)-7*scale)*.065,-.45*scale,.45*scale);
        da[f]=da[f]-shift;
        return center+shift;
    };
    for(int r=1;r<24;++r)for(int j=1;j<16;++j)
    {
        int k=17*r+j;
        s.fascia_mm[k]=couple(s.fascia_mm[k],unit(P{0,-1.,(8-j)/6.}));
    }
    for(int r=1;r<20;++r)for(int j=1;j<6;++j)
    {
        int k=r*7+j;
        write(s.pectoral_sheet,k,couple(read(s.pectoral_sheet,k),P{0,0,1}));
    }
    auto &x=s.arm_nodes_mm;
    auto initial=x;
    for(int h=0;h<7;++h)
        for(int k=16;k<384;++k)
        {
            int id=400*h+k;
            auto disp=[&](const auto &v){
                auto d=v[id]*.44+(v[id/16*16+(id+15)%16]+v[id/16*16+(id+1)%16]+v[id-16]+v[id+16])*.14;
                return d*std::min(1.,.20*scale/std::max(1e-9,len(d)));
            };
            x[425*h+k]=x[425*h+k]+disp(dm);
            write(s.arm_sheet,id,read(s.arm_sheet,id)+disp(df));
        }
    auto volume=[](const auto &v,auto cell){
        auto [o,a,b,c]=cell;
        return dot(v[a]-v[o],cross(v[b]-v[o],v[c]-v[o]))/6.;
    };
    // Apply the volume safeguard locally. Thin cells near a footprint
    // must not freeze pressure transmission in unrelated muscle bellies.
    std::vector<unsigned char> limited(x.size());
    for(int pass=0;pass<=18;++pass)
    {
        bool valid=true;
        std::fill(limited.begin(),limited.end(),0);
        for(auto c:s.arm_cells)
        {
            double ratio=volume(x,c)/volume(initial,c);
            if(ratio>=.78 && ratio<=1.22)continue;
            valid=false;
            for(int id:c)limited[id]=1;
        }
        if(valid)break;
        if(pass==18){x=initial;break;}
        for(size_t i=0;i<x.size();++i)if(limited[i])
            x[i]=pass>=12?initial[i]:(x[i]+initial[i])*.5;
    }
    for(int h=0;h<7;++h)for(int i=0;i<400;++i)
    {
        int k=h*425+i;
        write(s.arm_heads[h],i,x[k]);
        s.reverse_mm=std::max(s.reverse_mm,len(x[k]-initial[k]));
    }
    s.arm_volume_mm3=0;s.arm_min=1e10;
    for(auto c:s.arm_cells)
    {
        double v=volume(x,c);
        s.arm_volume_mm3+=v;s.arm_min=std::min(s.arm_min,v);
    }
    s.arm_strain=0;
    for(size_t i=0;i<s.arm_tendons.size();++i)
    {
        auto [a,b]=s.arm_tendons[i];
        s.arm_strain=std::max(s.arm_strain,len(x[b]-x[a])/s.arm_rest_length[i]-1.);
    }
    auto diffuse=[&](AnatomyPart &m,std::vector<P> &d){
        std::vector<int> degree(d.size());
        for(auto f:m.triangles)for(auto i:f)degree[i]+=2;
        for(int pass=0;pass<4;++pass)
        {
            auto v=d;
            for(auto f:m.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                d[i]=d[i]+(v[j]-v[i])*(.6/degree[i]);
        }
        for(size_t i=0;i<d.size();++i)
            write(m,i,read(m,i)+d[i]*std::min(1.,.35*scale/std::max(1e-9,len(d[i]))));
    };
    diffuse(fat,da);diffuse(skin,ds);
}
