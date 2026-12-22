// Transport residual motion in the driven frame, so rigid arm motion is
// not damped. Shared nodes and the interior of the belly use the same solve.
void settle_motion(ShoulderStudy &out, size_t first, const ShoulderStudy *prev,
                   std::vector<P> &x, const std::vector<P> &rest, const std::vector<bool> &fixed,
                   const std::vector<Edge> &edges, const std::vector<Cell> &cells, size_t probes,
                   const std::vector<Constraint> &bands, const TissueField &bones, double scale)
{
    // A replay from a different bind fit can already violate local probes.
    // Restore signed orientation before computing the per-step barrier.
    if (!out.arm_heads.empty())
        for (int it=0;it<512;++it)
        {
            if (it==48 && std::none_of(cells.begin(),cells.end(),[&](auto &c){
                return determinant(x,c.id)/c.rest<=0;
            })) break;
            bool valid=true;
            for(auto &c:cells)
            {
                auto [a,b,d,o]=c.id;
                double v=determinant(x,c.id);
                if(v/c.rest>=(it<48?.012:.001)) continue;
                valid=false;
                P A=x[a]-x[o],B=x[b]-x[o],D=x[d]-x[o];
                std::array<P,4> g{cross(B,D),cross(D,A),cross(A,B),{}};
                g[3]=(g[0]+g[1]+g[2])*(-1);
                double norm=1e-12;
                for(int j=0;j<4;++j) if(!fixed[c.id[j]]) norm+=dot(g[j],g[j]);
                for(int j=0;j<4;++j) if(!fixed[c.id[j]])
                    x[c.id[j]]=x[c.id[j]]+g[j]*(((it<48?.018:.002)*c.rest-v)/norm);
            }
            if(valid)break;
        }
    const auto base = x;
    const size_t offset = out.solid_nodes_mm.size();
    const bool cap = out.rest[first].group.starts_with("deltoid");
    std::vector<P> target = x;
    std::vector<std::vector<int>> incident(x.size()), near(x.size());
    std::vector<double> floor(cells.size());
    for (size_t k = 0; k < cells.size(); ++k)
    {
        auto &c = cells[k];
        floor[k] = std::min(.48,.7*determinant(x,c.id)/c.rest);
        for (int i : c.id)
            incident[i].push_back(int(k));
    }
    for (auto e : edges)
    {
        near[e.a].push_back(e.b);
        near[e.b].push_back(e.a);
    }
    for (size_t k = 0; k < bands.size(); ++k)
    {
        auto &ids = bands[k].ids;
        auto &m = out.driven[first+k];
        if (prev && (prev->driven.at(first+k).name != m.name ||
                     prev->driven[first+k].xyz.size() != m.xyz.size()))
            throw std::invalid_argument("incompatible shoulder motion history");
        for (size_t j = 0; j < ids.size(); ++j)
        {
            int i = ids[j];
            if (prev && !fixed[i])
            {
                P predicted = (prev->predictor_nodes.empty()?prev->solid_nodes_mm:prev->predictor_nodes).at(offset+i) +
                              (read(m,j)-read(prev->driven[first+k],j));
                double jump = len(predicted-x[i])/scale;
                double mix = cap ? .42+.38*smooth((jump-3)/12) : .12;
                target[i] = x[i]+(predicted-x[i])*mix;
            }
        }
        if (!cap)
            continue;
        // Three head-specific crests. Vary the load along the fibre and
        // flatten the proximal lateral bundle below the acromial shelf.
        double head = m.name.starts_with("deltoid_anterior") ? 1 :
                      m.name.starts_with("deltoid_posterior") ? -1 : 0;
        for (size_t j = 1; j+24 < ids.size(); j+=24)
        {
            P center{};
            for (size_t q = 0; q < 24; ++q)
                center = center+x[ids[j+q]]*(1./24);
            double t = double(1+(j-1)/24)/(1+(ids.size()-2)/24);
            double width = std::sin(std::numbers::pi*t);
            double crest = std::exp(-std::pow((t-(.48+.085*head))/.24,2));
            double side = center.x < 0 ? -1 : 1;
            for (size_t q = 0; q < 24; ++q)
            {
                int i = ids[j+q];
                P v = x[i]-center;
                double outer = smooth(side*v.x/(12*scale));
                target[i] = target[i]+P{side*(head ? -.65 : 2.7)*crest*outer,
                                       head ? -.5*width : -1.8*width*(1-t),
                                       head*1.8*crest-.09*v.z*width/scale}*scale;
            }
        }
    }
    // A shared tetrahedral pressure distributes volume changes at the
    // elastic attachment through neighbouring belly cells. Test each
    // coordinate against its incident elements before committing it.
    std::vector<AnatomyPart> chest;
    if (cap)
        for (size_t k = 0; k < first; ++k)
            if (out.solved[k].group.starts_with("pectoralis"))
                chest.push_back(out.solved[k]);
    TissueField chestField(chest);
    // Transport can cross the thin pectoral fan even when the endpoint
    // is clear. Sample the sweep and shorten only the entering residual.
    if (cap)
        for (size_t i = 0; i < x.size(); ++i)
        {
            P travel = target[i]-x[i];
            double length = len(travel);
            if (fixed[i] || length < .1*scale)
                continue;
            int count = std::max(1,int(std::ceil(length/(1.4*scale))));
            double last = chestField.sample(x[i],4*scale).distance_mm;
            for (int k = 1; k <= count; ++k)
            {
                auto h = chestField.sample(x[i]+travel*(double(k)/count),4*scale);
                if (h.distance_mm < 1.5*scale && h.distance_mm < last)
                {
                    target[i] = x[i]+travel*(double(k-1)/count);
                    break;
                }
                last = h.distance_mm;
            }
        }
    std::vector<P> delta(x.size());
    double travel = 0;
    for (size_t i = 0; i < x.size(); ++i)
        travel = std::max(travel,len(target[i]-x[i])/scale);
    const int iterations = cap ? std::clamp(int(1.5*travel),16,72) : 9;
    for (int pass = 0; pass < iterations; ++pass)
    {
        std::fill(delta.begin(),delta.end(),P{});
        for (size_t k = probes; k < cells.size(); ++k)
        {
            auto &c = cells[k];
            auto [a,b,d,o] = c.id;
            P A = x[a]-x[o], B = x[b]-x[o], D = x[d]-x[o];
            std::array<P,4> g{cross(B,D),cross(D,A),cross(A,B),{}};
            g[3] = (g[0]+g[1]+g[2])*(-1);
            double norm = 1e-12;
            for (int j = 0; j < 4; ++j)
                if (!fixed[c.id[j]])
                    norm += dot(g[j],g[j]);
            double pressure = .085*(c.rest-dot(A,g[0]))/norm;
            for (int j = 0; j < 4; ++j)
                delta[c.id[j]] = delta[c.id[j]]+g[j]*pressure;
        }
        for (auto e : edges)
        {
            P v = x[e.a]-x[e.b];
            double l = len(v);
            if (l < 1e-8)
                continue;
            double error = std::clamp(l,.748*e.length,1.32*e.length)-l;
            P force = v*(.43*error/l);
            delta[e.a] = delta[e.a]+force;
            delta[e.b] = delta[e.b]-force;
        }
        // Stop face interiors from cutting through the pectoral sheet
        // between sparse ring samples, sharing reaction across the face.
        if (cap)
            for (size_t k = 0; k < bands.size(); ++k)
                for (auto f : out.rest[first+k].triangles)
                {
                    auto &ids = bands[k].ids;
                    int a = ids[f[0]], b = ids[f[1]], c = ids[f[2]];
                    auto h = chestField.sample((x[a]+x[b]+x[c])*(1./3),1.5*scale);
                    if (h.component < 0)
                        continue;
                    P force = h.normal*std::clamp(.19*(.65*scale-h.distance_mm),0.,.85*scale);
                    for (int id : {a,b,c})
                        delta[id] = delta[id]+force;
                }
        for (size_t i = 0; i < x.size(); ++i)
        {
            if (fixed[i])
                continue;
            P old = x[i];
            P step = delta[i]+(target[i]-old)*(pass < iterations-4 ? .28 : .035);
            step = step*std::min(1.,3.3*scale/std::max(1e-8,len(step)));
            if (len(step) < .0001)
                continue;
            // Remove inward velocity in tight cells instead of stalling
            // the entire vertex. The determinant is affine in one vertex.
            if (!near[i].empty())
                for (int sweep = 0; sweep < 2; ++sweep)
                {
                    for (int j : near[i])
                    {
                        P v = old-x[j];
                        double l = len(v);
                        if (l < 1e-8)
                            continue;
                        P n = v*(1./l);
                        double r = len(rest[i]-rest[j]), init = len(base[i]-base[j]);
                        double d = dot(n,step);
                        double lower = std::min(.70*r,init)-l;
                        double upper = std::max((fixed[j] ? 1.215 : 1.46)*r,init)-l;
                        step = step+n*(std::clamp(d,lower,upper)-d);
                    }
                    for (int k : incident[i])
                    {
                        auto &c = cells[k];
                        auto [a,b,d,o] = c.id;
                        P A = x[a]-x[o], B = x[b]-x[o], D = x[d]-x[o];
                        auto g = i==a ? cross(B,D) : i==b ? cross(D,A) :
                                 i==d ? cross(A,B) : cross(x[d]-x[a],x[b]-x[a]);
                        g = g*(1./c.rest);
                        double shortfall = floor[k]-determinant(x,c.id)/c.rest-dot(step,g);
                        step = step+g*(std::max(0.,shortfall)/std::max(1e-14,dot(g,g)));
                    }
                }
            if (cap && !near[i].empty())
            {
                auto h = chestField.sample(old,4*scale);
                if (h.component >= 0)
                    step = step+h.normal*std::clamp(1.2*scale-h.distance_mm-dot(step,h.normal),0.,2.4*scale);
            }
            auto hit = bones.sample(old,5*scale);
            if (hit.component >= 0)
                step = step+hit.normal*std::max(0.,std::min(0.,.10*scale-hit.distance_mm)-dot(step,hit.normal));
            for (double gain = 1; gain >= .015625; gain *= .5)
            {
                x[i] = old+step*gain;
                bool ok = true;
                for (int j : near[i])
                {
                    double l = len(x[i]-x[j]), r = len(rest[i]-rest[j]), init = len(base[i]-base[j]);
                    if (l+1e-8 < std::min(.69*r,init) ||
                        l > std::max((fixed[j] ? 1.218 : 1.5)*r,init)+1e-8)
                        ok = false;
                }
                for (int k : incident[i])
                    if (determinant(x,cells[k].id)/cells[k].rest < floor[k])
                        ok = false;
                if (ok)
                    break;
                x[i] = old;
            }
        }
    }
}
