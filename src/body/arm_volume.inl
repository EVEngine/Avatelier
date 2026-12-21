// A ring and its centre form 16 oriented triangles. Extrude each into
// three tetrahedra with matching diagonals on the shared radial walls.
void arm_volume(ShoulderStudy &s,const ShoulderStudy *previous,double scale)
{
    auto &x=s.arm_nodes_mm;
    auto &cells=s.arm_cells;
    const int stride=425;
    for(int h=0;h<int(s.arm_heads.size());++h)
    {
        int base=h*stride;
        auto &head=s.arm_heads[h];
        for(int i=0;i<400;++i)x.push_back(read(head,i));
        for(int i=0;i<25;++i)
        {
            P c{};
            for(int j=0;j<16;++j)c=c+x[base+16*i+j]*(1./16);
            x.push_back(c);
            if(i==0)continue;
            int o=base+399+i,O=o+1;
            for(int j=0;j<16;++j)
            {
                int a=base+16*(i-1)+j,b=base+16*(i-1)+(j+1)%16,A=a+16,B=b+16;
                cells.push_back({o,a,b,A});
                cells.push_back({o,b,B,A});
                cells.push_back({o,B,O,A});
            }
        }
        // Compliant tendon links from two material rings to each footprint.
        for(int end:{0,24})
            for(int j=0;j<16;++j)
                s.arm_tendons.push_back({base+400+end,base+16*(end?22:2)+j});
    }
    auto det=[&](auto t){
        auto [o,a,b,c]=t;
        return dot(x[a]-x[o],cross(x[b]-x[o],x[c]-x[o]));
    };
    if(previous && (previous->arm_cells!=cells || previous->arm_tendons!=s.arm_tendons))
        throw std::invalid_argument("arm motion topology");
    const auto original=x;
    auto mobility=[&](int k){
        int n=k%stride,ring=n<400?n/16:n-400;
        return ring==0 || ring==24 ? .025 : n<400 ? .65 : 1.;
    };
    // Fix the material order once. Never reverse a cell to conceal a flip.
    double eps=.018*scale*scale*scale;
    for(auto t:cells)s.arm_rest6.push_back(std::max(2*eps,det(t)));
    for(auto [a,b]:s.arm_tendons)s.arm_rest_length.push_back(len(x[b]-x[a]));
    if(previous)
    {
        s.arm_rest6=previous->arm_rest6;
        s.arm_rest_length=previous->arm_rest_length;
    }
    auto sync=[&](){
        for(int h=0;h<int(s.arm_heads.size());++h)
            for(int i=0;i<400;++i)write(s.arm_heads[h],i,x[h*stride+i]);
    };
    if(s.active_arm && previous)
    {
        if(s.templated)sweep_edges(s,*previous,scale);
        sweep_heads(s,*previous,scale);
        for(int h=0;h<11;++h)
            for(int i=0;i<400;++i)x[h*stride+i]=read(s.arm_heads[h],i);
    }
    for(int pass=0;pass<160;++pass)
    {
        if(pass<24 || (s.active_arm && pass==24))
        {
            if(pass%3==0 || (s.compartments && pass==23))
            {
                sync();
                separate_arm(s.arm_heads,scale,s.active_arm && pass==24?(s.templated?12:10):s.compartments && pass==23?7:2,s.active_arm,s.templated);
                // Resolve opposing contacts on free rings before enforcing
                // positive tetrahedral volumes. Leave footprint rings pinned.
                if(s.fixed_skin && pass==24)
                {
                    constexpr int neighbours[][2]={{1,3},{0,2},{1,2},{5,6}};
                    for(int sweep=0;sweep<3;++sweep)for(auto &pair:neighbours)
                        for(int side=0;side<2;++side)
                        {
                            TissueField obstacle(std::span<const AnatomyPart>(&s.arm_heads[pair[1-side]],1));
                            auto &m=s.arm_heads[pair[side]];
                            for(int i=16;i<384;++i)
                            {
                                auto p=read(m,i);
                                auto hit=obstacle.sample(p,scale);
                                if(hit.component>=0 && hit.distance_mm<.16*scale)
                                    write(m,i,p+hit.normal*std::min(.45*scale,(.20*scale-hit.distance_mm)*.75));
                            }
                        }
                }
                for(int h=0;h<int(s.arm_heads.size());++h)
                    for(int i=0;i<400;++i)x[h*stride+i]=read(s.arm_heads[h],i);
            }
            if(pass<24)for(size_t k=0;k<s.arm_tendons.size();++k)
            {
                auto [a,b]=s.arm_tendons[k];
                P v=x[b]-x[a];
                double l=std::max(1.e-8,len(v)),r=s.arm_rest_length[k];
                x[b]=x[b]+v*(.22*(r/l-1.));
                x[a]=x[a]+(original[a]-x[a])*.65;
            }
        }
        bool valid=true;
        for(size_t k=0;k<cells.size();++k)
        {
            auto t=cells[k];
            auto [o,a,b,c]=t;
            double v=det(t),r=s.arm_rest6[k];
            if(v>=eps && pass>=24)continue;
            valid&=v>=eps;
            P A=x[a]-x[o],B=x[b]-x[o],C=x[c]-x[o];
            std::array<P,4> g{{{},cross(B,C),cross(C,A),cross(A,B)}};
            g[0]=(g[1]+g[2]+g[3])*(-1.);
            double norm=1.e-10;
            for(int j=0;j<4;++j)norm+=mobility(t[j])*dot(g[j],g[j]);
            double pressure=(v<eps?std::max(2.*eps,.025*r)-v:(s.compartments?.105:.055)*(r-v))/norm;
            for(int j=0;j<4;++j)
            {
                P delta=g[j]*(pressure*mobility(t[j]));
                x[t[j]]=x[t[j]]+delta*std::min(1.,scale/std::max(1.e-8,len(delta)));
            }
        }
        if(pass>=24 && valid)break;
    }
    sync();
    s.arm_min=1.e10;
    for(size_t k=0;k<cells.size();++k)
    {
        double v=det(cells[k]);
        s.arm_min=std::min(s.arm_min,v/6);
        s.arm_volume_mm3+=v/6;
        s.arm_reference_mm3+=s.arm_rest6[k]/6;
        s.arm_inverted+=v<=0;
    }
    for(size_t k=0;k<s.arm_tendons.size();++k)
    {
        auto [a,b]=s.arm_tendons[k];
        s.arm_strain=std::max(s.arm_strain,len(x[b]-x[a])/s.arm_rest_length[k]-1.);
    }
}

