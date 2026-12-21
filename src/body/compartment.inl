// Resample the six bind rings of each cuff muscle onto the common
// solid lattice. Keep sections perpendicular to the moving attachment line.
template<class Blade,class Arm>
void add_cuff(ShoulderStudy &s,std::span<const AnatomyPart> parts,const std::string &tag,
              Blade blade,Arm arm,double scale)
{
    for(std::string key:{"supraspinatus","infraspinatus","teres_minor","subscapularis"})
    {
        auto it=std::find_if(parts.begin(),parts.end(),[&](auto &m){return m.name==key+tag;});
        if(it==parts.end() || it->xyz.size()!=146*3)throw std::invalid_argument("cuff bind rings");
        P a=read(*it,0),b=read(*it,145),origin=blade(a),end=arm(b);
        P axis=unit(end-origin);
        std::array<P,8> path{},major{},minor{};
        path[0]=origin; path[7]=end;
        for(int i=1;i<=6;++i)
        {
            int k=1+(i-1)*24;
            P mid{};
            for(int j=0;j<24;++j)mid=mid+read(*it,k+j)*(1./24);
            double t=i/7.;
            P guide=blade(mid)-origin;
            path[i]=origin+(end-origin)*t+(guide-axis*dot(guide,axis))*.76;
            major[i]=read(*it,k)-mid;
            minor[i]=read(*it,k+6)-mid;
        }
        major[0]=major[1]*.28;minor[0]=minor[1]*.28;
        major[7]=major[6]*.45;minor[7]=minor[6]*.45;
        P u=blade(a+major[2])-origin;
        u=unit(u-axis*dot(u,axis));
        P v=cross(axis,u);
        AnatomyPart m{};
        m.name=m.group=key; m.tissue=Tissue::muscle;
        m.triangles=s.arm_heads.front().triangles;
        m.xyz.resize(1200);
        for(int i=0;i<=24;++i)
        {
            double t=i/24.,z=7*t;
            int k=std::min(6,int(z)); double f=z-k;
            P center=path[k]*(1-f)+path[k+1]*f;
            auto width=[&](auto &r){return std::max(.45*scale,std::lerp(len(r[k]),len(r[k+1]),f));};
            for(int j=0;j<16;++j)
            {
                double phi=2*std::numbers::pi*j/16;
                write(m,16*i+j,center+u*(width(major)*std::cos(phi))+v*(width(minor)*std::sin(phi)));
            }
        }
        s.arm_heads.push_back(std::move(m));
    }
}
void contour_sections(ShoulderStudy &s)
{
    // Material coordinates: flattened deep surface, asymmetrical free wall.
    constexpr double skew[]={.11,-.13,.20,-.10,.16,-.20,.21,.09,-.09,.10,-.12};
    for(size_t h=0;h<s.arm_heads.size();++h)
    {
        auto &m=s.arm_heads[h];
        for(int i=1;i<24;++i)
        {
            P center{};
            for(int j=0;j<16;++j)center=center+read(m,i*16+j)*(1./16);
            double t=i/24., w=std::sin(t*std::numbers::pi);
            for(int j=0;j<16;++j)
            {
                double phi=j*std::numbers::pi/8;
                double lobes=skew[h]*std::cos(3*phi+1.6*t)-.085*std::cos(4*phi)+.045*std::sin(2*phi);
                double broad=h==2||h==6?.056:h<7?.012:.025;
                auto r=read(m,16*i+j)-center;
                write(m,16*i+j,center+r*(1+w*(lobes+broad)));
            }
        }
    }
}
// Intermuscular septa join neighbouring flanks.
// Exclude the shaft lumen and distant tissue pairs.
void make_septa(ShoulderStudy &s,double scale)
{
    auto &sheet=s.septa;
    sheet.name="intermuscular_septa";sheet.tissue=Tissue::muscle;
    for(auto ij:std::array<std::array<int,2>,6>{{{0,1},{1,3},{3,4},{4,6},{6,5},{5,0}}})
    {
        int prev=-1;
        for(int i=3;i<=21;++i)
        {
            auto &a=s.arm_heads[ij[0]],&b=s.arm_heads[ij[1]];
            double best=15*scale;
            P p{},q{};
            int j=int(std::round(24*std::clamp((i/24.-(ij[0]==5?.19:ij[0]==6?.27:0.))/(ij[0]==3?.55:ij[0]==5?.81:ij[0]==6?.73:1.),0.,1.)));
            int k=int(std::round(24*std::clamp((i/24.-(ij[1]==5?.19:ij[1]==6?.27:0.))/(ij[1]==3?.55:ij[1]==5?.81:ij[1]==6?.73:1.),0.,1.)));
            if(j==0||j==24||k==0||k==24){prev=-1;continue;}
            for(int r=0;r<16;++r)for(int t=0;t<16;++t)
            {
                auto x=read(a,16*j+r),y=read(b,16*k+t);
                double d=len(x-y);
                if(d<best){p=x;q=y;best=d;}
            }
            if(best>=15*scale){prev=-1;continue;}
            unsigned id=unsigned(sheet.xyz.size()/3);
            sheet.xyz.resize(sheet.xyz.size()+6);
            write(sheet,id,p);write(sheet,id+1,q);
            if(prev>=0)
            {
                sheet.triangles.push_back({id-2,id-1,id});
                sheet.triangles.push_back({id-1,id+1,id});
            }
            prev=int(id);
        }
    }
}
