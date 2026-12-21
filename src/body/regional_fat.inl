// Two periodic finite-volume sleeves. Each column has a deep and a
// superficial mass, plus three vertices. Preserve cap indices 0..1574.
void regional_fat(ShoulderStudy &s,const ShoulderStudy *prev,const Dimensions &d,double scale,double sign)
{
    constexpr int rows=25,cols=24,N=rows*cols;
    P arm{},tip{};
    for(auto &bone:s.bones)if(bone.name.starts_with("humerus."))
    {arm=read(bone,0);tip=read(bone,bone.xyz.size()/3-1);}
    P axis=unit(tip-arm);
    P lateral=unit(cross(P{0,0,1},axis)*sign);
    if(axis.z>.001)lateral=unit(P{sign,0,0}-axis*(sign*axis.x));
    P front=cross(axis,lateral)*sign;
    std::array<P,2*N> p{},normal{};
    std::array<double,2*N> area{},pressure{},target{};
    double fullness=std::clamp((d.waist_mm/d.height_mm-.38)*4.,0.,1.);
    for(int n=0;n<2*N;++n)
    {
        double t=double((n%N)/cols)/(rows-1),a=2*std::numbers::pi*(n%cols)/cols;
        double u=std::cos(a),v=std::sin(a);
        if(n<N)
        {
            normal[n]=lateral*u+front*v;
            auto centre=arm+(tip-arm)*t;
            double r=(30+6*std::sin(t*std::numbers::pi)-5*t)*scale;
            // Directional support from the seven solved bellies.
            for(int h=0;h<7;++h)
            {
                auto &m=s.arm_heads[h];
                for(int i=0;i<400;i+=2)
                {
                    auto q=read(m,i)-centre;
                    double z=dot(q,axis);
                    if(std::abs(z)<18*scale)r=std::max(r,dot(q,normal[n])-.025*z*z/scale);
                }
            }
            p[n]=centre+normal[n]*r;
            pressure[n]=std::clamp((r/scale-33)*.34,0.,5.)*scale;
            target[n]=scale*(5.6+8*fullness+1.4*(1-t)-1.6*v);
        }
        else
        {
            double y=.595+.216*t;
            double girth=std::lerp(d.waist_mm,d.chest_mm,smooth((y-.595)/.115));
            double width=.15*girth*(1-.36*smooth((y-.755)/.056));
            double depth=.108*girth*(1-.23*smooth((y-.75)/.061));
            p[n]={sign*width*u,y*d.height_mm,depth*v-6*scale};
            normal[n]=unit(P{sign*u/width,0,v/depth});
            target[n]=scale*(6+11*fullness+2.5*v+3*(1-t));
            pressure[n]=scale*3*std::max(0.,u)*smooth((t-.35)/.45)*(1-std::abs(axis.y));
        }
    }
    auto &mass=s.fat_mass;
    if(prev&&prev->fat_mass.size()!=1050+4*N)throw std::invalid_argument("regional fat history");
    for(int k=0;k<2*N;++k)
    {
        int row=k/cols%rows;
        int j=k%cols==cols-1?k+1-cols:k+1;
        area[k]=std::max(1.,len(cross(p[j]-p[k],p[row==rows-1?k-cols:k+cols]-p[k])));
        for(int layer=0;layer<2;++layer)
            mass.push_back(prev?prev->fat_mass[1050+2*k+layer]:area[k]*target[k]*(layer?.44:.56));
    }
    auto start=mass;
    auto flux=[&](int a,int b,double rate){
        int i=1050+a,j=1050+b;
        double A=area[a/2],B=area[b/2];
        double q=rate*(mass[i]/A-mass[j]/B+pressure[a/2]*(a%2?.15:.55)-pressure[b/2]*(b%2?.15:.55))/(1/A+1/B);
        q=std::clamp(q,-.1*mass[j],.1*mass[i]);
        mass[i]-=q;mass[j]+=q;
    };
    for(int pass=0;pass<5;++pass)
        for(int i=0;i<2*N;++i)
        {
            flux(2*i,2*i+1,.05);
            int j=i%cols==cols-1?i+1-cols:i+1;
            for(int z=0;z<2;++z)
            {
                flux(2*i+z,2*j+z,.12);
                if(i%N<N-cols)flux(2*i+z,2*(i+cols)+z,.09);
            }
        }
    // Couple the mobile medial upper arm to the lateral chest near the
    // axilla. Exchange fades continuously as the arm moves away.
    for(int r=1;r<9;++r)
    {
        int i=r*cols+12,j=N+(18-r)*cols;
        flux(2*i,2*j,.18*std::exp(-dot(p[i]-p[j],p[i]-p[j])/(7500*scale*scale)));
    }
    for(int i=0;i<2*N;++i)
    {
        int a=1050+2*i;
        double thickness=(mass[a]+mass[a+1])/area[i];
        s.regional_depth.push_back(thickness);
        s.fat_grid.push_back(p[i]);s.fat_grid.push_back(p[i]+normal[i]*(mass[a]/area[i]));
        s.fat_grid.push_back(p[i]+normal[i]*thickness);
        if(i%N<N-cols)
        {
            int b=1575+3*i,c=b+(i%cols==cols-1?3-3*cols:3);
            for(int k=0;k<2;++k,++b,++c)
                s.fat_cells.push_back({b,c,c+72,b+72,b+1,c+1,c+73,b+73});
        }
    }
    for(size_t i=1050;i<mass.size();++i)
    {
        s.fat_balance_mm3+=mass[i]-start[i];
        s.fat_moved_mm3+=.5*std::abs(mass[i]-start[i]);
    }
}
