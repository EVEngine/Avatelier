#include "avatelier/body/tissue_field.hpp"
#include <fstream>
#include <map>
namespace
{
PointMm mm(Vec3 v)
{
    return {1000. * v[0], 1000. * v[1], 1000. * v[2]};
}
Vec3 sub(Vec3 a, Vec3 b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
double dot3(Vec3 a, Vec3 b)
{
    return double(a[0]) * b[0] + double(a[1]) * b[1] + double(a[2]) * b[2];
}
Vec3 normal(const std::vector<Vec3> &v, std::array<unsigned, 3> f)
{
    auto a = sub(v[f[1]], v[f[0]]), b = sub(v[f[2]], v[f[0]]);
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
int fasciaAudit(const MotionRig &rig, const Character &skin, const std::map<std::string, Channels> &poses,
                const char *path, bool cycle)
{
    std::cout << "pose,passive,passive_mm,inner_mm,outer_mm,slide_mm,fat_loss_mm,skin_gap_mm,contact_mm,tet_flips,skin_"
                 "flips,inner_flips,new_creases,peak_volume,local_error,secondary,contacts,slip_mm,skin_slide_mm,rest_"
                 "faces,loaded_faces,new_faces,fit_mm,reaction_mm,first_hit,hit_muscle,predicted_hit,predictor_step_mm,"
                 "step_mm,independent_step_mm,transport_mm"
              << std::endl;
    int status = 0;
    std::vector<std::string> order;
    for (auto &[name, pose] : poses)
        if (!name.starts_with("sweep_"))
            order.push_back(name);
    for (int i = 0; i <= 150; i += 10)
        order.push_back("sweep_" + std::to_string(i));
    TissueHistory history;
    if (cycle)
    {
        order.clear();
        for (int i = 100; i <= 150; i += 5)
            order.push_back("sweep_" + std::to_string(i));
        for (int i = 145; i >= 100; i -= 5)
            order.push_back("sweep_down_" + std::to_string(i));
    }
    Character previous;
    std::vector<Vec3> lastRaw;
    std::vector<AnatomyPart> last, lastActive;
    for (auto &name : order)
    {
        MotionRequest req;
        req.pose = poses.at(name.starts_with("sweep_down_") ? "sweep_" + name.substr(11) : name);
        auto o = rig.solve(req);
        auto base = rig.skin(skin, o);
        auto parts = rig.geometry(o, false);
        auto r = solve_body_muscles(base, parts,
                                    {{"supraspinatus.L", {.65}}, {"infraspinatus.L", {.4}}, {"biceps_short.L", {.7}}},
                                    true, name.starts_with("sweep_") ? &history : nullptr);
        auto &layer = r.layers;
        double uncoupled = 0, peakTransport = 0;
        if (name.starts_with("sweep_"))
        {
            for (size_t i = 0; i < base.positions.size(); ++i)
            {
                Vec3 raw{};
                auto v = r.transport_mm[i];
                peakTransport = std::max(peakTransport, std::sqrt(dot3(v, v)));
                for (int k = 0; k < 3; ++k)
                    raw[k] = 1000 * (layer.skin.positions[i][k] - base.positions[i][k]) - v[k];
                if (lastRaw.size() == base.positions.size())
                {
                    auto d = sub(raw, lastRaw[i]);
                    uncoupled = std::max(uncoupled, std::sqrt(dot3(d, d)));
                    lastRaw[i] = raw;
                }
                else
                    lastRaw.push_back(raw);
            }
        }
        std::vector<AnatomyPart> before, after;
        size_t m = 0;
        for (auto &part : parts)
            if (part.tissue == Tissue::muscle)
            {
                if (part.xyz != r.muscles.at(m).xyz)
                {
                    before.push_back(part);
                    after.push_back(r.muscles[m]);
                }
                ++m;
            }
        double toi = 2;
        std::string obstacle;
        if (name.starts_with("sweep_"))
        {
            if (!last.empty())
            {
                for (size_t i = 0; i < r.muscles.size(); ++i)
                {
                    auto &m = r.muscles[i];
                    auto same = [&](auto &p) { return p.name == m.name; };
                    if (std::none_of(after.begin(), after.end(), same) &&
                        std::none_of(lastActive.begin(), lastActive.end(), same))
                        continue;
                    if (last.at(i).name != m.name)
                        throw std::runtime_error("CCD muscle order");
                    auto t = skin_impact(previous, layer.skin, last[i], m);
                    if (t < toi)
                    {
                        toi = t;
                        obstacle = m.name;
                    }
                }
            }
            previous = layer.skin;
            last = r.muscles;
            lastActive = after;
        }
        TissueField ref(before), current(after);
        std::vector<Vec3> inner = base.positions;
        double a = 0, b = 0, c = 0, gap = 0, fat = 0;
        for (size_t i = 0; i < inner.size(); ++i)
        {
            for (int j = 0; j < 3; ++j)
                inner[i][j] -= float(.001 * base.fat_mm[i] * base.normals[i][j]);
            a = std::max(a, layer.inner_mm[i]);
            b = std::max(b, layer.outer_mm[i]);
            c = std::max(c, std::sqrt(dot3(r.fascia_slide_mm[i], r.fascia_slide_mm[i])));
            fat = std::max(fat, double(base.fat_mm[i] - layer.skin.fat_mm[i]));
            double d = current.sample(mm(layer.skin.positions[i]), .01).distance_mm;
            if (d < 0)
                gap = std::max(gap, std::min(0., ref.sample(mm(base.positions[i]), .01).distance_mm) - d);
            if (!(layer.skin.fat_mm[i] >= 0 && std::isfinite(layer.outer_mm[i])))
                status = 11;
        }
        double skinSlide = 0;
        for (auto v : r.skin_slide_mm)
            skinSlide = std::max(skinSlide, std::sqrt(dot3(v, v)));
        size_t initialFaces = 0, loadedFaces = 0, newFaces = 0;
        size_t flips = 0, inv = 0, creases = 0;
        std::map<std::pair<unsigned, unsigned>, std::pair<Vec3, Vec3>> edges;
        for (auto f : base.triangles)
        {
            auto intersects = [&](const TissueField &field, const auto &v) {
                return field.crosses(mm(v[f[0]]), mm(v[f[1]]), mm(v[f[2]]));
            };
            bool old = intersects(ref, base.positions), now = intersects(current, layer.skin.positions);
            initialFaces += old;
            loadedFaces += now;
            newFaces += now && !old;
            auto u = normal(base.positions, f), v = normal(layer.skin.positions, f);
            if (dot3(u, v) < 0)
                ++flips;
            if (dot3(normal(inner, f), normal(layer.fat_inner, f)) < 0)
                ++inv;
            for (int j = 0; j < 3; j++)
            {
                auto key = std::minmax(f[j], f[(j + 1) % 3]);
                auto [it, added] = edges.emplace(key, std::pair{u, v});
                if (!added && dot3(it->second.first, u) >= 0 && dot3(it->second.second, v) < 0)
                    ++creases;
            }
        }
        std::cout << name << "," << r.passive_solids << "," << r.passive_displacement_mm << "," << a << "," << b << ","
                  << c << "," << fat << "," << gap << "," << r.peak_contact_mm << "," << r.inversions << "," << flips
                  << "," << inv << "," << creases << "," << r.max_volume_error << "," << r.mean_local_error << ","
                  << r.secondary_solids << "," << r.fascia_contacts << "," << r.peak_fascia_slip_mm << "," << skinSlide
                  << "," << initialFaces << "," << loadedFaces << "," << newFaces << ","
                  << *std::max_element(r.fit_mm.begin(), r.fit_mm.end()) << "," << r.peak_reaction_mm << ","
                  << (toi > 1 ? -1 : toi) << "," << obstacle << "," << (r.first_impact > 1 ? -1 : r.first_impact) << ","
                  << r.raw_step_mm << "," << r.peak_step_mm << "," << uncoupled << "," << peakTransport << std::endl;
        if (path && name == "overhead")
        {
            std::ofstream out(path);
            for (size_t i = 0; i < inner.size(); ++i)
            {
                auto v = layer.skin.positions[i];
                out << "v " << v[0] << " " << v[1] << " " << v[2] << " " << layer.inner_mm[i] << " "
                    << layer.outer_mm[i] << " " << r.fascia_slide_mm[i][0] << " " << r.fascia_slide_mm[i][1] << " "
                    << r.fascia_slide_mm[i][2] << " " << r.skin_slide_mm[i][0] << " " << r.skin_slide_mm[i][1] << " "
                    << r.skin_slide_mm[i][2] << " " << base.fat_mm[i] << " " << layer.skin.fat_mm[i] << "\n";
            }
            for (auto t : base.triangles)
                out << "f " << t[0] << " " << t[1] << " " << t[2] << "\n";
            if (!out)
                throw std::runtime_error("fascia export");
        }
        if (toi <= 1 || newFaces || creases || flips || inv || r.inversions || gap > .1 || r.max_volume_error > .02 ||
            r.mean_local_error > .05)
            status = 10;
    }
    return status;
}
} // namespace
