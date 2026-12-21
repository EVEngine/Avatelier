// Seven closed upper-arm bellies in a moving humeral frame. The proximal
// tendons share scapular landmarks. Distal tendons end at the elbow proxy.
void build_arm(ShoulderStudy &s, P glenoid, P elbow, P coracoid, P lower, double sign, double twist, double scale,
               double width)
{
    P axis = unit(elbow - glenoid);
    P lateral = axis.z > 1e-5 ? unit(P{sign, 0, 0} - axis * (axis.x * sign)) : unit(cross(P{0, 0, 1}, axis) * sign);
    lateral = rotate(lateral, axis, -sign * twist);
    P front = cross(axis, lateral) * sign;
    auto shaft = [&](double t) { return glenoid + (elbow - glenoid) * t; };
    for (auto h : detail::arm_profiles(glenoid, elbow, coracoid, lower, lateral, front, scale))
    {
        auto &m = s.arm_heads.emplace_back();
        m.name = m.group = h.name;
        m.tissue = Tissue::muscle;
        double a = h.angle * std::numbers::pi / 180.;
        P n = lateral * std::cos(a) + front * std::sin(a), tangent = cross(axis, n);
        constexpr unsigned N = 16, R = 24;
        for (unsigned i = 0; i <= R; ++i)
        {
            double t = double(i) / R, z = std::lerp(h.from, h.to, t);
            double u = std::min(1., t / .31);
            u = u * u * (3 - 2 * u);
            double b = std::sin(1.57079632679 * (t < h.peak ? t / h.peak : (1 - t) / (1 - h.peak)));
            P centre = shaft(z) + n * ((14 + (h.radius - 14) * b) * width);
            centre = centre * u + (h.origin + (elbow - glenoid) * ((h.to - h.from) * t)) * (1 - u);
            for (unsigned j = 0; j < N; ++j)
            {
                double phi = 2 * std::numbers::pi * j / N;
                P p = centre +
                      (n * (std::cos(phi) * h.depth) + tangent * (std::sin(phi) * h.span)) * (width * (.14 + .86 * b));
                for (double v : {p.x, p.y, p.z})
                    m.xyz.push_back(float(v * .001));
                if (i)
                {
                    unsigned k = i * N + j, l = i * N + (j + 1) % N;
                    m.triangles.push_back({k - N, l - N, k});
                    m.triangles.push_back({l - N, l, k});
                }
            }
        }
        for (unsigned j = 1; j < N - 1; ++j)
        {
            m.triangles.push_back({0, j + 1, j});
            m.triangles.push_back({R * N, R * N + j, R * N + j + 1});
        }
    }
}

// Split correction between the two movable sides of each contact.
// Preserve tendon ends and diffuse along the perimeter of each material ring.
void separate_arm(std::vector<AnatomyPart> &heads,double scale,int iterations=4,bool barrier=false,bool balanced=false)
{
    for(int pass=0;pass<iterations;++pass)
    {
        std::vector<std::vector<P>> move(heads.size(),std::vector<P>(400));
        for(auto &other:heads)
        {
            TissueField field(std::span<const AnatomyPart>(&other,1));
            for(size_t h=0;h<heads.size();++h)
            {
                if(&heads[h]==&other)continue;
                for(int i=16;i<384;++i)
                {
                    auto hit=field.sample(read(heads[h],i),scale);
                    if(hit.component<0) continue;
                    double r=std::clamp((heads.size()==11?.66:.3)*scale-hit.distance_mm,0.,3.*scale);
                    if(barrier)
                    {
                        // Capped negative gradient of -(x-1)^2 log(x).
                        // Restore penetrated starts separately.
                        double x=hit.distance_mm/scale;
                        double d=std::clamp(x,.09,1.);
                        r=scale*(x<=0?std::min(3.,.65-x):
                            std::min(.65,.17*((1-d)*(1-d)/d+2*(d-1)*std::log(d))));
                    }
                    if(balanced)
                    {
                        // Diagonal Newton step of the logarithmic barrier,
                        // with a separate feasibility correction on overlap.
                        double d=std::clamp(hit.distance_mm/(.48*scale),.001,1.);
                        double g=(1-d)*(1-d)/d+2*(d-1)*std::log(d);
                        double H=-2*std::log(d)+4*(1-d)/d+(1-d)*(1-d)/(d*d);
                        r=hit.distance_mm<.08*scale?std::min(2.*scale,.26*scale-hit.distance_mm):
                          .48*scale*g/(1+H);
                    }
                    if(heads.size()==11 && r>0)
                    {
                        // Equal and opposite penalty impulses at the two walls.
                        auto q=read(heads[h],i)-hit.normal*hit.distance_mm;
                        int best=16;
                        double distance=1.e30;
                        for(int j=16;j<384;++j)
                        {
                            auto d=read(other,j)-q;
                            if(dot(d,d)<distance){best=j;distance=dot(d,d);}
                        }
                        auto force=hit.normal*((balanced?.72:.45)*r);
                        move[h][i]=move[h][i]+force;
                        auto &reaction=move[&other-heads.data()][best];
                        reaction=reaction-force;
                    }
                    else if(r>len(move[h][i]))move[h][i]=hit.normal*r;
                }
            }
        }
        for(size_t h=0;h<heads.size();++h)
            for(int i=16;i<384;++i)
            {
                auto &m=move[h];
                int k=i/16*16;
                auto step=m[i]*.52+(m[k+(i+1)%16]+m[k+(i+15)%16])*.09;
                if(heads.size()==11 && len(step)>scale)step=unit(step)*scale;
                write(heads[h],i,read(heads[h],i)+step);
            }
    }
}
