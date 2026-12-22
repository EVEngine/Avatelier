// Material columns follow the outer sheet. Two finite-volume compartments
// share a pressure interface, and exchange mass with their four neighbours.
void fat_volume(ShoulderStudy &s,const ShoulderStudy *prev,double scale)
{
    constexpr int n=525;
    auto &m=s.deltoid_surface;
    std::array<double,n> area{},load{};
    for(auto f:m.triangles)
    {
        auto [a,b,c]=f;
        if(std::max({a,b,c})>=n)continue;
        double v=len(cross(read(m,b)-read(m,a),read(m,c)-read(m,a)))/6.;
        for(auto k:f)area[k]+=v;
    }
    auto &mass=s.fat_mass;
    if(prev && prev->fat_mass.size()!=(s.compartments?3450:2*n))throw std::invalid_argument("fat history");
    for(int k=0;k<n;++k)
    {
        if(!(area[k]>0))throw std::runtime_error("collapsed fat cell");
        load[k]=std::clamp(.17*(len(read(m,k)-read(m,k+n))/scale-16.),0.,6.)*scale;
    }
    for(int i=0;i<2*n;++i)
    {
        int k=i%n;
        mass.push_back(prev?prev->fat_mass[i]:area[k]*s.cap_fat_mm[k]*(i<n?.56:.44));
    }
    auto before=mass;
    auto exchange=[&](int i,int j,double weight){
        double a=area[i%n],b=area[j%n];
        auto p=[&](int k,double A){return mass[k]/A+(k<n?.58:.16)*load[k%n];};
        double flux=weight*(p(i,a)-p(j,b))/(1./a+1./b);
        flux=std::clamp(flux,-.12*mass[j],.12*mass[i]);
        mass[i]-=flux;
        mass[j]+=flux;
    };
    for(int pass=0;pass<6;++pass)
        for(int i=0;i<2*n;++i)
        {
            if(i%25<24)exchange(i,i+1,.14);
            if(i%n<500)exchange(i,i+25,.10);
            if(i<n)exchange(i,i+n,.08);
        }
    s.fat_moved_mm3=s.fat_balance_mm3=0.;
    for(int i=0;i<2*n;++i)
    {
        s.fat_moved_mm3+=.5*std::abs(mass[i]-before[i]);
        s.fat_balance_mm3+=mass[i]-before[i];
    }
    for(int k=0;k<n;++k)
    {
        auto p=read(m,k),normal=unit(p-read(m,k+n));
        s.cap_fat_mm[k]=(mass[k]+mass[k+n])/area[k];
        s.fat_grid.push_back(p);
        s.fat_grid.push_back(p+normal*(mass[k]/area[k]));
        s.fat_grid.push_back(p+normal*s.cap_fat_mm[k]);
        if(k%25<24 && k<500)
            for(int j=0;j<2;++j)
            {
                int a=3*k+j;
                s.fat_cells.push_back({a,a+3,a+78,a+75,a+1,a+4,a+79,a+76});
            }
    }
}
