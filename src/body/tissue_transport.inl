void transport(const Character &base, const std::vector<AnatomyPart> &before, BodyMuscles &r, TissueHistory &h)
{
    auto &skin = r.layers.skin;
    size_t n = skin.positions.size();
    std::vector<bool> active;
    for (size_t j = 0; j < before.size(); ++j)
        active.push_back(before[j].xyz != r.muscles[j].xyz);
    r.transport_mm.resize(n);
    if (!h.base.empty())
    {
        if (h.base.size() != n || h.active.size() != active.size() || h.muscles.size() != before.size() ||
            h.skin.triangles != skin.triangles || h.skin.positions.size() != n)
            throw std::invalid_argument("reset tissue history");
        auto mm = [](Vec3 v) { return P{v[0] * 1000., v[1] * 1000., v[2] * 1000.}; };
        auto vec = [](P p) { return Vec3{float(p.x), float(p.y), float(p.z)}; };
        auto raw = skin.positions;
        Nodes axes(n), prev(n), target(n);
        std::vector<double> lift(n);
        for (size_t i = 0; i < n; ++i)
        {
            axes[i] = unit(mm(base.normals[i]));
            prev[i] = mm(h.skin.positions[i]) - mm(h.base[i]);
            target[i] = mm(raw[i]) - mm(base.positions[i]);
            r.raw_step_mm = std::max(r.raw_step_mm, len(target[i] - prev[i]));
        }
        for (int pass = 0; pass < 6; ++pass)
        {
            auto next = axes;
            for (auto f : skin.triangles)
                for (int j = 0; j < 3; ++j)
                {
                    auto a = f[j], b = f[(j + 1) % 3];
                    next[a] = next[a] + axes[b];
                    next[b] = next[b] + axes[a];
                }
            for (size_t i = 0; i < n; ++i)
                axes[i] = unit(next[i]);
        }
        // Recheck the entire interval after each redistribution, including
        // cuts that were absent on the independent endpoint.
        for (int iter = 0; iter < 10; ++iter)
        {
            std::vector<SkinHit> hits;
            for (size_t j = 0; j < active.size(); ++j)
            {
                if (h.muscles[j].name != r.muscles[j].name)
                    throw std::invalid_argument("muscle order");
                if (active[j] || h.active[j])
                    skin_impact(h.skin, skin, h.muscles[j], r.muscles[j], &hits);
            }
            if (hits.empty() && iter)
                break;
            // Keep support from the previous accepted frame, relaxing only
            // the component normal to the current surface.
            auto next = lift;
            Nodes contact(n);
            if (!iter)
                for (size_t i = 0; i < n; ++i)
                    next[i] = std::max(0., dot(prev[i] - target[i], axes[i]) - 3.);
            for (auto &hit : hits)
            {
                if (!iter)
                    r.first_impact = std::min(r.first_impact, hit.time);
                for (auto i : hit.face)
                {
                    double d = dot(hit.remaining_mm, axes[i]);
                    contact[i] = contact[i] + unit(hit.remaining_mm);
                    next[i] = std::max(next[i], std::min(48., lift[i] + std::max(1., d + .8)));
                }
            }
            for (size_t i = 0; i < n; ++i)
                if (len(contact[i]) > 0)
                    axes[i] = unit(axes[i] + unit(contact[i]) * .58);
            lift.swap(next);
            if (*std::max_element(lift.begin(), lift.end()) == 0)
                break;
            Nodes raw_mm(n);
            for(size_t i=0;i<n;++i)raw_mm[i]=mm(raw[i]);
            spread_support(skin.triangles,raw_mm,axes,lift);
            for (size_t i = 0; i < n; ++i)
                if (lift[i] > 0)
                    skin.positions[i] = vec((mm(raw[i]) + axes[i] * lift[i]) * .001);
            // Limit differential motion across a fold, retaining the translation
            // shared by the two faces. Test both the skin and the inner fat sheet.
            if (*std::max_element(lift.begin(), lift.end()) > 0)
            {
                using Face = std::array<unsigned, 3>;
                struct Bend
                {
                    Face face;
                    unsigned opposite;
                };
                std::map<std::pair<unsigned, unsigned>, Bend> edges;
                for (int pass = 0; pass < 12; ++pass)
                {
                    bool adjusted = false;
                    edges.clear();
                    auto offset = [&](auto i) { return mm(skin.positions[i]) - mm(raw[i]); };
                    auto normal = [&](Face f, bool inner, bool moved) {
                        auto vertex = [&](unsigned i) {
                            P p = mm(base.positions[i]);
                            if (inner)
                                p = p - mm(base.normals[i]) * (.001 * base.fat_mm[i]);
                            if (!moved)
                                return p;
                            return inner ? mm(r.layers.fat_inner[i]) + offset(i) : mm(skin.positions[i]);
                        };
                        return cross(vertex(f[1]) - vertex(f[0]), vertex(f[2]) - vertex(f[0]));
                    };
                    for (auto f : skin.triangles)
                    {
                        bool flip = false;
                        for (bool inner : {false, true})
                        {
                            auto u = normal(f, inner, false);
                            flip |= dot(u, normal(f, inner, true)) < .15 * dot(u, u);
                        }
                        for (int k = 0; k < 3; ++k)
                        {
                            auto a = f[k], b = f[(k + 1) % 3], c = f[(k + 2) % 3];
                            auto [it, added] = edges.emplace(std::minmax(a, b), Bend{f, c});
                            if (added)
                                continue;
                            auto other = it->second.face;
                            bool fold = dot(normal(f, false, false), normal(other, false, false)) >= 0 &&
                                        dot(normal(f, false, true), normal(other, false, true)) < 0;
                            if (!fold && !flip)
                                continue;
                            std::array<unsigned, 4> ids{a, b, c, it->second.opposite};
                            P mean{};
                            for (auto i : ids)
                                mean = mean + offset(i) * .25;
                            for (auto i : ids)
                            {
                                skin.positions[i] = vec((mm(raw[i]) + offset(i) * .35 + mean * .65) * .001);
                                lift[i] = len(offset(i));
                            }
                            adjusted = true;
                        }
                    }
                    if (!adjusted)
                        break;
                }
            }
        }
        Nodes normals(n);
        std::vector<bool> changed(n);
        for (auto f : skin.triangles)
        {
            auto a = mm(skin.positions[f[0]]);
            auto v = cross(mm(skin.positions[f[1]]) - a, mm(skin.positions[f[2]]) - a);
            for (auto i : f)
            {
                normals[i] = normals[i] + v;
                if (lift[f[0]] + lift[f[1]] + lift[f[2]] > 0)
                    changed[i] = true;
            }
        }
        for (size_t i = 0; i < n; ++i)
        {
            auto delta = mm(skin.positions[i]) - mm(raw[i]);
            if (lift[i] > 0)
            {
                r.transport_mm[i] = vec(delta);
                r.layers.fat_inner[i] = vec((mm(r.layers.fat_inner[i]) + delta) * .001);
            }
            if (changed[i] && len(normals[i]) > 1e-10)
                skin.normals[i] = vec(unit(normals[i]));
            r.peak_step_mm = std::max(r.peak_step_mm, len(target[i] + delta - prev[i]));
        }
    }
    h = {skin, r.muscles, base.positions, std::move(active)};
}
