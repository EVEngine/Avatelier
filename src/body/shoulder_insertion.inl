// Local attachment pass on the accepted contact solution, in millimetres.
void relax_insertion(const ShoulderStudy &out, std::vector<P> &x, const std::vector<P> &rest,
                     const std::vector<bool> &fixed, const std::vector<Edge> &edges,
                     const std::vector<Cell> &cells, const Fascicles &bundles,
                     const TissueField &bones, double scale, bool overload, bool humeral)
{
    std::vector<AnatomyPart> shaft;
    for (const auto &bone : out.bones)
        if (bone.name.starts_with("humerus"))
            shaft.push_back(bone);
    if (shaft.empty())
        return;
    TissueField guide(shaft);
    const auto before = x;
    std::vector<std::vector<int>> adjacent(x.size()), incident(x.size());
    std::vector<double> drive(x.size());
    for (auto &path : bundles.paths)
        for (int i : path.ids)
            drive[i] = std::max(drive[i],path.shortening);
    for (auto e : edges)
    {
        adjacent[e.a].push_back(e.b);
        adjacent[e.b].push_back(e.a);
    }
    for (int i = 0; i < int(cells.size()); ++i)
        for (int id : cells[i].id)
            incident[id].push_back(i);

    // Limit each individual step. A crushed short edge in one insertion
    // should not veto an unrelated correction on the opposite side.
    auto move = [&](int i, P d) {
        P old = x[i];
        for (double gain = 1; gain >= .03125; gain *= .5)
        {
            x[i] = old+d*gain;
            bool ok = true;
            for (int k : incident[i])
            {
                auto &c = cells[k];
                if (determinant(x,c.id)/c.rest < .08*determinant(before,c.id)/c.rest)
                    ok = false;
            }
            for (int j : adjacent[i])
            {
                double r = len(rest[i]-rest[j]), l = len(x[i]-x[j]);
                if (l < std::min(.601*r,len(before[i]-before[j]))-1e-8 ||
                    (fixed[i] != fixed[j] && l > std::max(1.25*r,len(before[i]-before[j]))+1e-8))
                    ok = false;
            }
            if (ok)
            {
                auto h = bones.sample(x[i],2*scale);
                if (h.component < 0 || h.distance_mm >= .08*scale ||
                    h.distance_mm >= bones.sample(old,3*scale).distance_mm)
                    return;
            }
        }
        x[i] = old;
    };
    for (int pass = 0; pass < 7; ++pass)
        for (auto e : edges)
        {
            if (fixed[e.a] == fixed[e.b] || e.length < 1e-6)
                continue;
            int a = fixed[e.a] ? e.a : e.b, b = a == e.a ? e.b : e.a;
            // Sliding guides form a tensioned polyline over the posed bone.
            std::array<P,5> route{x[a],x[a]*.75+x[b]*.25,(x[a]+x[b])*.5,x[a]*.25+x[b]*.75,x[b]};
            for (int it = 0; humeral && it < 3; ++it)
                for (int k = 1; k <= 3; ++k)
                {
                    P q = (route[k-1]+route[k+1])*.5;
                    auto h = guide.sample(q,2*scale);
                    if (h.component >= 0 && h.distance_mm < .3*scale)
                        q = q+h.normal*(.3*scale-h.distance_mm);
                    route[k] = q;
                }
            double arc = 0;
            for (int k = 0; k < 4; ++k)
                arc += len(route[k]-route[k+1]);
            double excess = arc-(1.245-.12*drive[b])*e.length;
            if (excess <= 0 || len(route[3]-x[b]) < 1e-7)
                continue;
            // Contracting fibres preload the spring. Transmit its reaction
            // to the free ring while keeping the deep footprint seated.
            P pull = unit(route[3]-x[b])*std::min(.68*excess,.55*scale);
            for (int j : adjacent[b])
                if (!fixed[j])
                    move(j,pull*(.12+.4*drive[j]));
            move(b,pull+(before[b]-x[b])*.025);
        }

    if (!overload)
        return;
    // High load: permit a small displacement of the seated patch itself.
    // Raw and driven retain the unloaded and seated reference positions.
    for (int pass = 0; pass < 12; ++pass)
        for (auto e : edges)
        {
            if (fixed[e.a] == fixed[e.b] || e.length < 1e-6)
                continue;
            int a = fixed[e.a] ? e.a : e.b, b = a == e.a ? e.b : e.a;
            P d = x[b]-x[a];
            double excess = len(d)-1.265*e.length;
            if (excess <= 0)
                continue;
            P pull = unit(d)*std::min(.32*scale,.58*excess);
            P delta = x[a]-before[a]+pull;
            double reach = 1.45*scale;
            if (len(delta) > reach)
                delta = unit(delta)*reach;
            auto slide = [&](int i, P step) {
                auto h = bones.sample(x[i],2*scale);
                if (h.component >= 0 && h.distance_mm < .5*scale)
                    step = step-h.normal*std::min(0.,dot(h.normal,step));
                move(i,step);
            };
            slide(a,before[a]+delta-x[a]);
            slide(b,pull*(-.55));
        }

    // At a contact corner the direct spring direction can be infeasible.
    // Search a bounded neighbourhood for a descent direction on the same
    // footprint, preserving the local volume and contact barriers above.
    for (int pass = 0; pass < 18; ++pass)
        for (auto e : edges)
        {
            if (fixed[e.a] == fixed[e.b] || e.length < 1e-6 ||
                len(x[e.a]-x[e.b]) < 1.29*e.length)
                continue;
            for (int i : {e.a,e.b})
            {
                auto cost = [&]() {
                    double energy = 0;
                    for (int j : adjacent[i])
                        if (fixed[i] != fixed[j])
                        {
                            double r = len(x[i]-x[j])/std::max(1e-6,len(rest[i]-rest[j]));
                            energy += std::pow(std::max(0.,r-1.265),4);
                        }
                    return energy;
                };
                P old = x[i], best = old;
                double score = cost();
                double step = std::min(.35*scale,.06*e.length)*std::pow(.86,pass);
                for (int u = -1; u <= 1; ++u)
                    for (int v = -1; v <= 1; ++v)
                        for (int w = -1; w <= 1; ++w)
                        {
                            if (!u && !v && !w)
                                continue;
                            P d = unit(P{double(u),double(v),double(w)})*step;
                            if (fixed[i] && len(old+d-before[i]) > 1.45*scale)
                                continue;
                            x[i] = old;
                            move(i,d);
                            double value = cost();
                            if (value < score)
                            {
                                best = x[i];
                                score = value;
                            }
                        }
                x[i] = best;
            }
        }
}
