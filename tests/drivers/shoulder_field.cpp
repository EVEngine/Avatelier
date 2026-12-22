#include "avatelier/body/tissue_field.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace avatelier;
namespace fs = std::filesystem;
struct Check
{
    int edges = 0, hits = 0, centers = 0, anchors = 0;
    double peak = 0, error = 0;
};
Check inspect(const ShoulderStudy &r, const std::vector<AnatomyPart> &parts, const TissueField &field, fs::path file,
              std::ostream &contacts, const std::string &pose)
{
    std::ofstream obj;
    if (!file.empty())
    {
        obj.open(file);
        obj.exceptions(std::ios::badbit | std::ios::failbit);
        obj << std::setprecision(9);
    }
    if (obj.is_open() && &parts == &r.solved)
        for (auto p : r.tet_flips_mm)
            obj << "# flip_mm " << p.x << " " << p.y << " " << p.z << "\n";
    if (obj.is_open() && &parts == &r.solved)
    {
        if (!r.membrane_mm.empty())
        {
            for (auto m : {&r.adipose_surface, &r.skin_surface})
            {
                auto path = file;
                std::ofstream layer(path.replace_extension("." + m->name + ".obj"));
                        layer.exceptions(std::ios::failbit | std::ios::badbit);
                layer << std::setprecision(9) << "o " << m->name << "\n";
                for (size_t i = 0; i < m->xyz.size(); i += 3)
                    layer << "v " << m->xyz[i] << " " << m->xyz[i + 1] << " " << m->xyz[i + 2] << "\n";
                for (auto f : m->triangles)
                    layer << "f " << f[0] + 1 << " " << f[1] + 1 << " " << f[2] + 1 << "\n";
            }
            auto path = file;
            std::ofstream thickness(path.replace_extension(".thickness.csv"));
            thickness << "vertex,mm\n";
            for (size_t i = 0; i < r.membrane_mm.size(); i++)
                thickness << i << "," << r.membrane_mm[i] << "\n";
        }
        if (!r.fascia_mm.empty())
        {
            auto surface = shoulder_envelope(r);
            auto outerPath = file;
            std::ofstream outer(outerPath.replace_extension(".envelope.obj"));
            outer.exceptions(std::ios::failbit | std::ios::badbit);
            outer << std::setprecision(9) << "o envelope\n";
            for (size_t i = 0; i < surface.xyz.size(); i += 3)
                outer << "v " << surface.xyz[i] << " " << surface.xyz[i + 1] << " " << surface.xyz[i + 2] << "\n";
            for (auto t : surface.triangles)
                outer << "f " << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "\n";
            auto path = file;
            std::ofstream net(path.replace_extension(".fascia.obj"));
            for (auto p : r.fascia_mm)
                net << "v " << p.x * .001 << " " << p.y * .001 << " " << p.z * .001 << "\n";
            auto faces = [&](const char *name, auto &tri) {
                net << "o " << name << "\n";
                for (auto f : tri)
                    net << "f " << f[0] + 1 << " " << f[1] + 1 << " " << f[2] + 1 << "\n";
            };
            faces("anterior", r.anterior_fold);
            faces("posterior", r.posterior_fold);
            faces("fascia", r.fascia_faces);
        }
        if (!r.fibers.empty())
        {
            auto path = file;
            std::ofstream stream(path.replace_extension(".fibers.obj"));
            stream.exceptions(std::ios::failbit | std::ios::badbit);
            for (auto p : r.solid_nodes_mm)
                stream << "v " << p.x * .001 << " " << p.y * .001 << " " << p.z * .001 << "\n";
            stream << "o footprint\n";
            for (auto f : r.footprints)
                stream << "f " << f[0] + 1 << " " << f[1] + 1 << " " << f[2] + 1 << "\n";
            for (size_t i = 0; i < r.fibers.size(); i++)
            {
                stream << "# strain " << r.fiber_strain[i] << "\nl";
                for (auto id : r.fibers[i])
                    stream << " " << id + 1;
                stream << "\n";
            }
        }
        if (!r.transfer_mm.empty())
        {
            auto path = file;
            std::ofstream net(path.replace_extension(".transfer.obj"));
            for (auto p : r.transfer_mm)
                net << "v " << p.x * .001 << " " << p.y * .001 << " " << p.z * .001 << "\n";
            net << "o tendon\n";
            for (auto t : r.tendon_faces)
                net << "f " << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "\n";
            net << "o aponeurosis\n";
            for (auto t : r.aponeurosis_faces)
                net << "f " << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "\n";
        }
        for (bool bind : {false, true})
        {
            if (bind && file.filename().string().find("twist0") == std::string::npos)
                continue;
            auto path = file;
            std::ofstream vtk(path.replace_extension(bind ? ".bind.vtk" : ".vtk"));
            vtk.exceptions(std::ios::failbit | std::ios::badbit);
            vtk << "# vtk DataFile Version 3.0\nAvatelier shoulder mm\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS "
                << r.solid_nodes_mm.size() << " double\n"
                << std::setprecision(17);
            for (auto p : bind ? r.bind_mm : r.solid_nodes_mm)
                vtk << p.x << " " << p.y << " " << p.z << "\n";
            vtk << "CELLS " << r.elements.size() << " " << 5 * r.elements.size() << "\n";
            for (auto t : r.elements)
                vtk << "4 " << t[0] << " " << t[1] << " " << t[2] << " " << t[3] << "\n";
            vtk << "CELL_TYPES " << r.elements.size() << "\n";
            for (size_t i = 0; i < r.elements.size(); i++)
                vtk << "10\n";
        }
    }
    int base = 1;
    Check c;
    auto write = [&](const AnatomyPart &m, bool muscle) {
        if (obj.is_open())
            obj << "o " << m.name << "\n";
        size_t n = m.xyz.size() / 3;
        auto pos = [&](size_t i) {
            return PointMm{m.xyz[i * 3] * 1000., m.xyz[i * 3 + 1] * 1000., m.xyz[i * 3 + 2] * 1000.};
        };
        for (size_t i = 0; i < n; ++i)
        {
            auto p = pos(i);
            double depth = 0;
            if (muscle)
            {
                auto hit = field.sample(p, .01);
                depth = std::max(0., -hit.distance_mm);
                bool anchor = m.sheetColumns ? (i >= n / 2 && (i < n / 2 + m.sheetColumns || i >= n - m.sheetColumns) &&
                                                (i % m.sheetColumns == 0 || (i + 1) % m.sheetColumns == 0))
                                             : i == 0 || i + 1 == n;
                if (depth > .1)
                {
                    contacts << pose << "," << m.name << "," << r.bones[hit.component].name << ","
                             << (anchor ? "anchor" : "vertex") << "," << depth << "\n";
                    ++c.hits;
                    c.anchors += anchor;
                }
                c.peak = std::max(c.peak, depth);
            }
            if (obj.is_open())
                obj << "# depth_mm " << depth << "\nv " << p.x * .001 << " " << p.y * .001 << " " << p.z * .001 << "\n";
        }
        for (auto f : m.triangles)
        {
            if (muscle)
            {
                auto a = pos(f[0]), b = pos(f[1]), d = pos(f[2]);
                for (int k = 0; k < 3; k++)
                {
                    if (f[k] >= f[(k + 1) % 3])
                        continue;
                    auto u = pos(f[k]), v = pos(f[(k + 1) % 3]);
                    auto edge = field.sample({(u.x + v.x) / 2, (u.y + v.y) / 2, (u.z + v.z) / 2}, .01);
                    c.peak = std::max(c.peak, -edge.distance_mm);
                    if (edge.distance_mm < -.1)
                    {
                        c.edges++;
                        contacts << pose << "," << m.name << "," << r.bones[edge.component].name << ",edge,"
                                 << -edge.distance_mm << "\n";
                    }
                }
                auto hit = field.sample({(a.x + b.x + d.x) / 3, (a.y + b.y + d.y) / 3, (a.z + b.z + d.z) / 3}, .01);
                double dist = hit.distance_mm;
                if (dist < -.1)
                    contacts << pose << "," << m.name << "," << r.bones[hit.component].name << ",centroid," << -dist
                             << "\n";
                if (obj.is_open() && dist < -.1)
                    obj << "# center_mm " << -dist << "\n";
                c.centers += dist < -.1;
                c.peak = std::max(c.peak, -dist);
            }
            if (obj.is_open())
                obj << "f " << base + f[0] << " " << base + f[1] << " " << base + f[2] << "\n";
        }
        base += int(n);
    };
    if (obj.is_open())
        for (auto &m : r.bones)
            write(m, false);
    for (size_t k = 0; k < parts.size(); ++k)
    {
        write(parts[k], true);
        c.error = std::max(c.error, std::abs(muscle_volume_mm3(parts[k]) / muscle_volume_mm3(r.rest[k]) - 1));
    }
    return c;
}
// Directed samples match contact_loads. Keep local vertex IDs so the same
// material sample can be followed from bind through each angular sweep.
static void audit(const fs::path &dir, const std::string &key, const std::vector<AnatomyPart> &parts, double scale)
{
    std::ofstream hits(dir / (key + ".csv")), mesh(dir / (key + ".obj"));
    hits.exceptions(std::ios::badbit | std::ios::failbit);
    mesh.exceptions(std::ios::badbit | std::ios::failbit);
    hits << "source,target,id,depth_mm\n" << std::setprecision(10);
    int offset = 1;
    for (auto &target : parts)
    {
        mesh << "o " << target.name << "\n";
        for (size_t i = 0; i < target.xyz.size(); i += 3)
            mesh << "v " << target.xyz[i]*1000 << " " << target.xyz[i+1]*1000 << " " << target.xyz[i+2]*1000 << "\n";
        for (auto f : target.triangles)
            mesh << "f " << offset+f[0] << " " << offset+f[1] << " " << offset+f[2] << "\n";
        offset += int(target.xyz.size()/3);
        TissueField field(std::span<const AnatomyPart>(&target, 1));
        for (auto &source : parts)
        {
            if (source.group == target.group)
                continue;
            for (size_t i = 0; i < source.xyz.size(); i += 3)
            {
                auto h = field.sample({1000.*source.xyz[i],1000.*source.xyz[i+1],1000.*source.xyz[i+2]}, 1.2*scale);
                if (h.component >= 0 && h.distance_mm < -.1)
                    hits << source.name << "," << target.name << "," << i/3 << "," << -h.distance_mm << "\n";
            }
        }
    }
}
int main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    fs::path dir = argv[1];
    fs::create_directories(dir);
    std::ofstream contacts(dir / "contacts.csv");
    contacts.exceptions(std::ios::badbit | std::ios::failbit);
    contacts << "body,motion,angle,stage,muscle,bone,type,depth_mm\n";
    std::ofstream log(dir / "results.csv");
    log << "body,motion,angle,stage,vertices,anchors,centroids,peak_mm,max_volume_error_pct,mean_tangent_mm,peak_edge_"
           "compression_pct,anchor_shift_mm,rib_rest_mm,rib_before_mm,rib_after_mm,edge_hits,probes,inversions,min_"
           "ratio,local_mae_pct,tendon_peak_pct,worst_group,tets,tet_flips,tet_mae_pct,bind_flips,bind_min_quality,"
           "remeshed,tendon_faces,aponeurosis_faces,fibers,footprints,trap_pct,interface_hits,overlap_mm,membrane_"
           "motion_mm,fat_faces,skin_faces\n";
    int index = 0;
    for (auto d : {Dimensions{1550, 360, 810, 635, 855}, Dimensions{}, Dimensions{1880, 500, 1130, 860, 1020},
                   Dimensions{1660, 440, 1090, 1030, 1180}})
    {
        std::string body = std::array{"Petite", "Standard", "Athletic", "Full"}[index++];
        if (argc > 2 && body != argv[2] && std::string(argv[2]) != "all")
            continue;
        BodyRecipe recipe;
        recipe.dimensions = d;
        const std::string mode = argc > 3 ? argv[3] : "";
        const int recovery=mode=="scan25"?4:mode=="scan24a"?1:mode=="scan24b"?2:mode=="scan24"?3:0;
        const bool dynamic_skin=recovery || mode=="scan23";
        const bool endurance=dynamic_skin && argc>5 && std::string(argv[5])=="endurance";
        const bool repeat=endurance || dynamic_skin && argc>5 && std::string(argv[5])=="repeat";
        const bool sliding=dynamic_skin || mode=="scan22";
        const bool membrane=sliding || mode=="scan21";
        const bool fixed_skin=membrane || mode=="scan20";
        const bool linked=fixed_skin || mode=="scan19";
        const bool templated=linked || mode=="scan18";
        const bool active_arm=templated || mode=="scan17";
        const bool compartments=active_arm || mode=="scan16";
        const bool volumetric=compartments || mode=="scan15";
        const bool integrated=volumetric || mode=="scan14";
        const bool cycle = integrated || mode=="scan13" || mode == "scan11both" || mode == "scan12";
        const bool sequence = cycle || mode == "scan11";
        const bool elastic = sequence || mode == "study10" || mode == "scan10";
        const bool groove = elastic || mode == "study6" || mode == "scan9";
        const int stage = (groove || mode == "contact" || mode == "scan8" || mode == "study5") ? 5 : mode == "study1" ? 1 : mode == "study2" ? 2 : mode == "study3" ? 3 : (mode == "study4" || mode == "scan7") ? 4 : 0;
        if (stage)
            recipe.shape.shoulder_slope = .85;
        auto rig = evaluate_body(recipe).skeleton;
        auto parts = anatomy_geometry(recipe);
        if (stage)
        {
            // Warp the unloaded thorax and girdle together before binding.
            // Keep arm centers unchanged and taper into the lateral ribs.

            auto calibrate = [&](double x, double y, double &z) {
                double medial = std::clamp((.5 - std::abs(x) / d.shoulder_mm) / .24, 0., 1.);
                double thorax = std::clamp((.16 - std::abs(y / d.height_mm - .728)) / .07, 0., 1.);
                z *= 1 - medial * thorax * (z > 0 ? .14 : .045);
            };
            for (auto &joint : rig.joints)
            {
                auto &p = joint.world_mm;
                calibrate(p.x, p.y, p.z);
            }
            for (auto &m : parts)
                for (size_t i = 0; i < m.xyz.size(); i += 3)
                {
                    double x = m.xyz[i] * 1000., y = m.xyz[i+1] * 1000., z = m.xyz[i+2] * 1000.;
                    calibrate(x, y, z);
                    if (stage >= 2)
                    {
                        const double k = d.height_mm / 1750.;
                        const double sign = x < 0 ? -1. : 1.;
                        const size_t n = m.xyz.size() / 3;
                        if (m.sheetColumns && (m.name.starts_with("pectoralis") || m.name.starts_with("latissimus")))
                        {
                            // Shorten the distal fan along the humerus, taper
                            // the belly toward the fold without moving origins.
                            const double t = double((i/3 % (n/2)) / m.sheetColumns) / (n/2/m.sheetColumns - 1);
                            const double arch = std::sin(3.141592653589793 * t);
                            const double pull = std::max(0., .78*d.height_mm - y) * .27*t*t;
                            x -= sign * (.31 * pull + 14*k*arch*t);
                            y += pull + 9*k*arch;
                            if (m.name.starts_with("pectoralis"))
                                z *= 1 - .085*arch;
                            else
                            {
                                x -= sign * (stage >= 3 ? 4 : 13)*k*arch;
                                if (stage == 5)
                                {
                                    // Drape the posterior sheet over the rib slips and
                                    // teres major. Shared fan seams use the same offset.
                                    double u = (std::abs(x) - .299*d.shoulder_mm)/(66*k);
                                    double v = (y - .724*d.height_mm)/(86*k);
                                    double bed = std::exp(-u*u - v*v)*arch;
                                    z -= 19*k*bed;
                                    x += sign * 3*k*bed;
                                }
                            }
                        }
                        if (m.name.starts_with("deltoid") && !m.sheetColumns && n > 26)
                        {
                            const double t = i == 0 ? 0 : i/3 == n-1 ? 1 :
                                double(1+(i/3-1)/24) / ((n-2)/24+1);
                            const double arch = std::sin(3.141592653589793 * t);
                            x -= sign * .32*arch*std::max(0., std::abs(x)-d.shoulder_mm*.5);
                            z *= 1 - .12*arch;
                        }
                        m.elasticInsertion = elastic;
                        if (groove && (m.name.starts_with("pectoralis") || m.name.starts_with("deltoid")))
                        {
                            m.deltopectoral = true;
                            if (m.sheetColumns)
                            {
                                // All three fan bands share the same cross-band coordinate
                                // on each common edge. Wrap the deep insertion medially.
                                size_t w = m.sheetColumns;
                                double t = double(i/3 % (n/2) / w) / (n/2/w - 1);
                                int band = m.name.starts_with("pectoralis_clavicular") ? 0 :
                                           m.name.starts_with("pectoralis_sternal") ? 1 : 2;
                                double u = (band + double(i/3 % w)/(w-1))/3.;
                                double distal = std::clamp((t-.51)/.49, 0., 1.);
                                distal *= distal*(3-2*distal);
                                x -= sign*k*distal*(9+5*u);
                                y -= k*distal*(3+2*u);
                                z += k*distal*(4-5*u);
                            }
                            else if (m.name.starts_with("deltoid_anterior") && i && i/3+1 < n)
                            {
                                double t = double(1+(i/3-1)/24)/((n-2)/24+1);
                                double ridge = std::sin(3.141592653589793*t);
                                x += sign*14*k*ridge;
                                y += 4*k*ridge;
                                z += 3*k*ridge;
                            }
                        }
                        m.xyz[i] = float(x/1000.);
                        m.xyz[i+1] = float(y/1000.);
                    }
                    m.xyz[i+2] = float(z / 1000.);
                }
        }
        auto unbound=rig.at("clavicle.L").world_mm;
        auto registration=membrane?bind_thorax(rig,parts):PointMm{};
        for (auto motion : {ShoulderMotion::lift, ShoulderMotion::reach, ShoulderMotion::twist})
        {
            std::string name = motion == ShoulderMotion::lift    ? "lift"
                               : motion == ShoulderMotion::reach ? "reach"
                                                                 : "twist";
            int stop = motion == ShoulderMotion::twist ? 45 : 90;
            ShoulderStudy history;
            bool scan = sequence || mode == "scan10" || mode == "scan9" || mode == "contact" || mode == "scan7" || mode == "scan8";
            if (scan && argc > 4 && name != argv[4])
                continue;
            if (scan)
                std::ofstream(dir / (name + "-scan.csv")).close();
            if (cycle)
            {
                fs::create_directories(dir / "return");
                std::ofstream(dir / "return" / (name + "-scan.csv")).close();
            }
            // Independent contact seeds are symmetric. Reuse only within
            // this body and motion. Dynamic history still crosses the turn.
            std::vector<ShoulderStudy> seeds(integrated ? stop/5+1 : 0);
            std::ofstream recoveryLog;
            std::vector<float> neutral;
            if(repeat)
            {
                recoveryLog.open(dir/(name+"-recovery.csv"));
                recoveryLog.exceptions(std::ios::failbit|std::ios::badbit);
                recoveryLog<<"frame,angle,rms_mm,peak_mm,mean_speed_mm_s,inverse_mm\n";
            }
            for (int step = 0; step <= (endurance ? 20*stop+750 : repeat ? 4*stop+150 : cycle ? 2*stop : stop); step += scan ? 5 : 15)
            {
                int phase=repeat?std::min(step,(endurance?20:4)*stop)%(2*stop):step;
                int angle = phase > stop ? 2*stop-phase : phase;
                if (scan && !sequence && argc > 5)
                {
                    bool requested = false;
                    for (int arg = 5; arg < argc; ++arg)
                        requested |= argv[arg] == std::to_string(angle);
                    if (!requested)
                        continue;
                }
                if (!scan && stage && angle != stop && !(angle == 0 && name == "twist")) continue;
                bool peak = argc > 3 && std::string(argv[3]) == "rebuild-peak";
                bool layers = stage || argc > 3 && std::string(argv[3]) == "layers";
                bool fascia = layers || argc > 3 && std::string(argv[3]) == "fascia";
                bool fibers = fascia || argc > 3 && std::string(argv[3]) == "fibers";
                bool rebuild = fibers || peak || (argc > 3 && std::string(argv[3]) == "rebuild");
                bool compare = rebuild || argc > 3 && std::string(argv[3]) == "compare";
                if (argc > 3 && (!compare || peak) && angle != stop)
                    continue;
                ShoulderStudy baseline;
                auto r = integrated && step>stop ? seeds.at(angle/5) : mode == "contact" ? contact_proposal(rig, parts, Side::left, motion, angle)
                       : layers   ? solve_layers(rig, parts, Side::left, motion, angle, d, &baseline, stage >= 3, stage >= 4, stage == 5)
                         : fascia ? solve_fascia(rig, parts, Side::left, motion, angle, &baseline)
                                  : solve_shoulder(rig, parts, Side::left, motion, angle, true,
                                                   compare || (argc > 3 && std::string(argv[3]) == "solid-peak"),
                                                   rebuild, fibers);
                if (sequence)
                {
                    if(integrated && step<stop) seeds.at(angle/5).solid_nodes_mm=r.solid_nodes_mm;
                    r = advance_shoulder(rig,parts,Side::left,motion,angle,d,r,step ? &history : nullptr, mode=="scan12", integrated || mode=="scan13",integrated,volumetric,compartments,active_arm,templated,linked,fixed_skin,membrane,sliding,dynamic_skin,recovery);
                    if(repeat)
                    {
                        auto &pos=r.skin_surface.xyz;
                        if(!step)neutral=pos;
                        double sum=0,peakDistance=0,speed=0;
                        for(size_t i=0;i<pos.size();i+=3)
                        {
                            double d2=0,v2=0;
                            for(size_t k=i;k<i+3;++k)
                            {
                                double delta=1000.*(pos[k]-neutral.at(k));
                                d2+=delta*delta;
                                if(step){double v=30000.*(pos[k]-history.skin_surface.xyz.at(k));v2+=v*v;}
                            }
                            sum+=d2;speed+=std::sqrt(v2);peakDistance=std::max(peakDistance,std::sqrt(d2));
                        }
                        recoveryLog<<step/5<<","<<angle<<","<<std::sqrt(3*sum/pos.size())<<","<<peakDistance<<","<<3*speed/pos.size()<<","<<r.inverse_error_mm<<"\n";
                    }
                    if(endurance)
                    {
                        recoveryLog.flush();
                        // Sample each crest, each return and the final hold.
                        if(step%stop==0 && step<=20*stop || step==20*stop+750)
                        {
                            std::ofstream checkpoint(dir/("sample-"+std::to_string(step/5)+".bin"),std::ios::binary);
                            checkpoint.exceptions(std::ios::failbit|std::ios::badbit);
                            auto &xyz=r.skin_surface.xyz;
                            checkpoint.write(reinterpret_cast<const char*>(xyz.data()),xyz.size()*sizeof(float));
                        }
                    }
                    history = r;
                    if(step>2*stop)continue;
                }
                if (scan)
                {
                    auto output = step > stop ? dir / "return" : dir;
                    auto key = body + "-" + name + std::to_string(angle);
                    if(fixed_skin)
                    {
                        auto delta=membrane?registration:register_thorax(r,rig,Side::left);
                        if(membrane)
                        {
                            std::ofstream q(output/(key+".contact21"));
                            q<<r.skin_thin<<" "<<r.skin_residual<<" "<<r.skin_deficit<<" "<<r.skin_pairs<<" "<<r.skin_limited;
                        }
                        if(sliding)
                        {
                            if(r.path_step || !r.material_xyz.empty() || !r.skin_weights.empty())
                                throw std::runtime_error("sliding skin used kinematic history");
                            std::ofstream slip(output/(key+".slip"),std::ios::binary);
                            for(auto &values:{&r.slip_mm,&r.slip_total})
                                slip.write(reinterpret_cast<const char*>(values->data()),values->size()*sizeof(double));
                        }
                        const auto &mesh=r.skin_surface;
                        if(mesh.triangles!=r.skin_bind.triangles || mesh.xyz.size()!=r.skin_bind.xyz.size())
                            throw std::runtime_error("material topology changed");
                        std::ofstream b(output/(key+".skin.bin"),std::ios::binary);
                        b.write(reinterpret_cast<const char*>(mesh.xyz.data()),mesh.xyz.size()*sizeof(float));
                        unsigned long long stamp=14695981039346656037ull;
                        for(auto f:mesh.triangles)for(auto i:f)stamp=(stamp^i)*1099511628211ull;
                        auto offset=unbound;
                        auto joint=rig.at("shoulder.L").world_mm;
                        std::ofstream c(output/(key+".material"));
                        c<<stamp<<" "<<offset.x-joint.x<<" "<<offset.y-joint.y<<" "<<offset.z-joint.z
                         <<" "<<delta.y<<" "<<delta.z<<" "<<rig.at("crown").world_mm.y/1750.;
                    }
                    if(templated && step<=stop && (angle==stop || !angle))
                    {
                        std::ofstream fat(output/(key+".fat.obj")),sheet(output/(key+".sheet.obj"));
                        fat.exceptions(std::ios::badbit|std::ios::failbit);
                        sheet.exceptions(std::ios::badbit|std::ios::failbit);
                        auto mesh=[](auto &file,const auto &part,const char *name,int offset){
                            file<<"o "<<name<<"\n"<<std::setprecision(9);
                            for(size_t i=0;i<part.xyz.size();i+=3)
                                file<<"v "<<part.xyz[i]<<" "<<part.xyz[i+1]<<" "<<part.xyz[i+2]<<"\n";
                            for(auto f:part.triangles)file<<"f "<<offset+1+f[0]<<" "<<offset+1+f[1]<<" "<<offset+1+f[2]<<"\n";
                        };
                        mesh(fat,r.adipose_surface,"fat",0);
                        for(auto p:r.fascia_mm)sheet<<"v "<<p.x*.001<<" "<<p.y*.001<<" "<<p.z*.001<<"\n";
                        auto band=[&](const char *name,const auto &faces){
                            sheet<<"o "<<name<<"\n";
                            for(auto f:faces)sheet<<"f "<<1+f[0]<<" "<<1+f[1]<<" "<<1+f[2]<<"\n";
                        };
                        band("frontfold",r.anterior_fold);band("backfold",r.posterior_fold);band("floor",r.fascia_faces);
                        mesh(sheet,r.arm_sheet,"sheet",int(r.fascia_mm.size()));
                        mesh(sheet,r.pectoral_sheet,"bridge",int(r.fascia_mm.size()+r.arm_sheet.xyz.size()/3));
                        mesh(sheet,r.septa,"septa",int(r.fascia_mm.size()+r.arm_sheet.xyz.size()/3+r.pectoral_sheet.xyz.size()/3));
                    }

                    if(linked)
                    {
                        std::ofstream c(output/(key+".link"));
                        c.exceptions(std::ios::failbit|std::ios::badbit);
                        c<<r.coupling_columns<<" "<<r.reverse_mm<<" "<<r.skin_surface.xyz.size()/3<<" "<<r.skin_surface.triangles.size();
                    }
                    if (!angle)
                        audit(output, body + "-bind", r.rest, d.height_mm/1750.);
                    if (elastic && (angle == stop || !angle || angle == 65 || (cycle && angle == 70)))
                    {
                        auto m = &r.skin_surface;
                        std::ofstream layer(output / (key + ".skin.obj"));
                        layer.exceptions(std::ios::failbit | std::ios::badbit);
                        layer << std::setprecision(9) << "o " << m->name << "\n";
                        for (size_t i = 0; i < m->xyz.size(); i += 3)
                            layer << "v " << m->xyz[i] << " " << m->xyz[i + 1] << " " << m->xyz[i + 2] << "\n";
                        for (auto f : m->triangles)
                            layer << "f " << f[0] + 1 << " " << f[1] + 1 << " " << f[2] + 1 << "\n";
                    }
                    if (volumetric)
                    {
                        std::ofstream stats(output/(key+".solid"));
                        stats.exceptions(std::ios::badbit|std::ios::failbit);
                        double total=0;
                        for(double v:r.fat_mass)total+=v;
                        stats<<std::setprecision(14)<<r.arm_cells.size()<<" "<<r.arm_inverted<<" "<<r.arm_min<<" "
                             <<r.arm_volume_mm3<<" "<<r.arm_reference_mm3<<" "<<r.arm_strain<<" "
                             <<r.fat_cells.size()<<" "<<total<<" "<<r.fat_balance_mm3<<" "<<r.arm_tendons.size()<<"\n";
                    }
                    if(active_arm)
                    {
                        std::ofstream log(output/(key+".active"));
                        log.exceptions(std::ios::failbit|std::ios::badbit);
                        log<<r.swept_hits<<" "<<r.sheet_slip<<" "<<r.peak_activation<<" "<<r.septa.triangles.size();
                        if(templated)log<<" "<<r.edge_hits_ccd;
                    }
                    if (volumetric && angle==stop)
                    {
                        std::ofstream f(output/(key+".volume.txt"));
                        f.exceptions(std::ios::failbit|std::ios::badbit);
                        f<<std::setprecision(12);
                        for(auto v:r.arm_nodes_mm)f<<v.x<<" "<<v.y<<" "<<v.z<<"\n";
                        for(auto t:r.arm_cells)f<<t[0]<<" "<<t[1]<<" "<<t[2]<<" "<<t[3]<<"\n";
                        for(auto v:r.fat_grid)f<<v.x<<" "<<v.y<<" "<<v.z<<"\n";
                    }
                    if (compartments || (integrated && angle==stop))
                        audit(output,key+"-arm",r.arm_heads,d.height_mm/1750.);
                    if (integrated || mode=="scan13")
                    {
                        std::ofstream report(output/(key+".gap"));
                        report.exceptions(std::ios::failbit | std::ios::badbit);
                        report<<std::setprecision(12)<<r.cap_min_mm3<<" "<<r.cap_slide_mm<<" "
                              <<r.fat_moved_mm3<<" "<<r.fat_balance_mm3<<" "<<r.cap_rest.size();
                        for (double gap:r.cap_gaps_mm) report<<" "<<gap;
                        report<<"\n";
                    }
                    audit(output, key, r.solved, d.height_mm/1750.);
                    for (auto &bone : r.bones)
                        if (bone.name == "humerus.L")
                        {
                            std::ofstream axis(output / (key + ".axis"));
                            axis << std::setprecision(10);
                            for (size_t j : {size_t(0), bone.xyz.size()-3})
                                axis << 1000.*bone.xyz[j] << " " << 1000.*bone.xyz[j+1] << " " << 1000.*bone.xyz[j+2] << "\n";
                        }
                    std::ofstream metrics(output / (name + "-scan.csv"), std::ios::app);
                    metrics << std::setprecision(10) << angle << "," << r.interface_hits << "," << r.overlap_mm << ","
                            << r.tendon_strain << "," << r.peak_compression << "," << r.trap_compression << ","
                            << r.inversions << "," << r.inverted_tets << "," << r.tet_error << "\n";
                    continue;
                }
                if (compare && !fascia)
                    baseline = solve_shoulder(rig, parts, Side::left, motion, angle, true, rebuild, fibers);
                TissueField field(r.bones);
                for (bool after : {false, true})
                {
                    std::string state = after ? "solved" : compare ? "baseline" : "driven";
                    auto &s = after || !compare ? r : baseline;
                    auto c = inspect(s, after || compare ? s.solved : s.raw, field,
                                     (angle == stop || (rebuild && after && s.inverted_tets) ||
                                      (fascia && name == "reach" && angle == 45) ||
                                      (rebuild && !angle && name == "twist") || (compare && name == "twist" && angle))
                                         ? dir / (body + "-" + name + (angle == stop ? "" : std::to_string(angle)) +
                                                  "-" + state + ".obj")
                                         : fs::path{},
                                     contacts, body + "," + name + "," + std::to_string(angle) + "," + state);
                    log << body << "," << name << "," << angle << "," << state << "," << c.hits << "," << c.anchors
                        << "," << c.centers << "," << c.peak << "," << 100 * c.error << ","
                        << (after || compare ? s.mean_slide_mm : 0) << ","
                        << (after || compare ? s.peak_compression * 100 : 0) << "," << r.max_anchor_shift_mm << ","
                        << r.scapular_clearance.rest_mm << "," << r.scapular_clearance.before_mm << ","
                        << r.scapular_clearance.after_mm << "," << c.edges;
                    if (after || compare)
                        log << "," << s.probes << "," << s.inversions << "," << s.min_ratio << ","
                            << 100 * s.local_error << "," << 100 * s.tendon_strain << "," << s.worst_group << ","
                            << s.tetrahedra << "," << s.inverted_tets << "," << 100 * s.tet_error << ","
                            << s.bind_inverted << "," << s.bind_min_quality << "," << s.flips23 << ","
                            << s.tendon_faces.size() << "," << s.aponeurosis_faces.size() << "," << s.fibers.size()
                            << "," << s.footprints.size() << "," << 100 * s.trap_compression << "," << s.interface_hits
                            << "," << s.overlap_mm << "," << s.membrane_shift_mm << ","
                            << s.adipose_surface.triangles.size() << "," << s.skin_surface.triangles.size();
                    else
                        log << ",,,,,,,,,,,,,,,,,,,";
                    log << std::endl;
                }
            }
            std::cout << body << " " << name << std::endl;
        }
    }
    return log ? 0 : 1;
}
