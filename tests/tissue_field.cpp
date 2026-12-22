#include "avatelier/body/tissue_field.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <source_location>
#include <stdexcept>
using namespace avatelier;
void require(bool ok, std::source_location where = std::source_location::current())
{
    if (!ok)
    {
        std::fprintf(stderr, "failed at %u\n", where.line());
        std::exit(1);
    }
}
int main()
{
    AnatomyPart box{"box", Tissue::bone, {}, {}};
    for (int i = 0; i < 8; i++)
        for (int axis = 0; axis < 3; axis++)
            box.xyz.push_back((i & (1 << axis)) ? .01f : -.01f);
    for (unsigned i = 0; i < 3; i++)
    {
        unsigned a = 1u << i, b = 1u << ((i + 1) % 3), c = 1u << ((i + 2) % 3);
        box.triangles.push_back({0, c, b});
        box.triangles.push_back({b, c, b + c});
        box.triangles.push_back({a, a + b, a + c});
        box.triangles.push_back({a + b, 7, a + c});
    }
    require(std::abs(muscle_volume_mm3(box) - 8000) < .01);
    std::vector<AnatomyPart> meshes{box, box};
    meshes.back().tissue = Tissue::muscle;
    for (size_t i = 0; i < meshes.back().xyz.size(); i += 3)
        meshes.back().xyz[i] += .018f;
    TissueField single({&box, 1});
    // The corners, edge midpoints and centroid of this large triangle are
    // outside the cube. The face still passes through two of its side walls.
    PointMm a{-70, -40, 0}, b{120, -40, 0}, c{-70, 140, 0};
    require(single.crosses(a, b, c));
    require(single.crosses(c, b, a));
    require(!single.crosses({-3, -3, 0}, {3, -3, 0}, {0, 3, 0}));
    require(!single.crosses({-30, -30, 11}, {30, -30, 11}, {0, 30, 11}));
    a.z = b.z = c.z = -20;
    require(std::abs(single.sweep(a, b, c, {0, 0, 40}) - .75) < 1e-6);
    require(single.sweep(a, b, c, {0, 0, -20}) == 0);
    TissueField field(meshes);
    auto inside = field.sample({0, 0, 0}, 1);
    require(inside.component == 0 && std::abs(inside.distance_mm + 10) < 1e-5);
    auto corner = field.sample({-13, 14, 0});
    require(std::abs(corner.distance_mm - 5) < 1e-5 && std::abs(corner.normal.x + .6) < 1e-5);
    require(field.sample({200, 0, 0}, 1).component < 0);
    require(field.sample({19, 0, 0}).component == 1 && field.sample({9, 0, 0}).distance_mm < 0);
    auto rig = evaluate_body({}).skeleton;
    auto anatomy = anatomy_geometry({});
    for (auto mode : {ShoulderMotion::lift, ShoulderMotion::reach, ShoulderMotion::twist})
    {
        auto report = solve_shoulder(rig, anatomy, mode == ShoulderMotion::twist ? Side::right : Side::left, mode,
                                     mode == ShoulderMotion::twist ? 45 : 90);
        require(report.solved.size() == 21 && report.max_volume_error < .001 && report.mean_slide_mm > 0);
        TissueField b(report.bones);
        auto hits = [&](const auto &parts) {
            int n = 0;
            for (auto &m : parts)
                for (size_t i = 0; i < m.xyz.size(); i += 3)
                    n += b.sample({1000. * m.xyz[i], 1000. * m.xyz[i + 1], 1000. * m.xyz[i + 2]}, 1).distance_mm < -.1;
            return n;
        };
        require(hits(report.solved) == 0 && hits(report.raw) > 0);
        auto gap = report.scapular_clearance;
        require(gap.after_mm > 0 && std::abs(gap.after_mm - gap.rest_mm) < .05);
        require(report.max_anchor_shift_mm < 6);
        std::vector<AnatomyPart> ribs;
        for (auto &m : report.bones)
            if (m.name.starts_with("rib"))
                ribs.push_back(m);
        require(!ribs.empty());
        TissueField thorax(ribs);
        auto check_surface = [](const AnatomyPart &m, const TissueField &field) {
            auto point = [&](unsigned i) {
                return PointMm{1000. * m.xyz[3 * i], 1000. * m.xyz[3 * i + 1], 1000. * m.xyz[3 * i + 2]};
            };
            for (auto f : m.triangles)
            {
                auto a = point(f[0]), b = point(f[1]), c = point(f[2]);
                require(field.sample(a, 1).distance_mm >= -.1);
                require(field.sample({(a.x + b.x + c.x) / 3, (a.y + b.y + c.y) / 3, (a.z + b.z + c.z) / 3}, 1)
                            .distance_mm >= -.1);
                for (int k = 0; k < 3; k++)
                {
                    auto u = point(f[k]), v = point(f[(k + 1) % 3]);
                    if (f[k] < f[(k + 1) % 3])
                        require(field.sample({(u.x + v.x) / 2, (u.y + v.y) / 2, (u.z + v.z) / 2}, 1).distance_mm >=
                                -.1);
                }
            }
        };
        for (auto &m : report.bones)
            if (m.name.starts_with("scapul"))
                check_surface(m, thorax);
        for (auto &m : report.solved)
            check_surface(m, b);
        for (size_t k = 0; k < report.solved.size(); ++k)
        {
            auto &m = report.solved[k];
            auto &v = report.driven[k].xyz;
            size_t count = v.size() / 3;
            for (size_t j : {m.sheetColumns ? count / 2 : 0, count - 1})
                for (size_t axis = 0; axis < 3; axis++)
                    require(m.xyz[3 * j + axis] == v[3 * j + axis]);
            if (m.sheetColumns && k && m.group == report.solved[k - 1].group)
            {
                auto &before = report.solved[k - 1].xyz;
                for (size_t i = 0; i < count; i += m.sheetColumns)
                    for (size_t axis = 0; axis < 3; axis++)
                        require(m.xyz[i * 3 + axis] == before[3 * (i + m.sheetColumns - 1) + axis]);
            }
        }
    }
    for (auto dims : {Dimensions{1550, 360, 810, 635, 855}, Dimensions{}, Dimensions{1880, 500, 1130, 860, 1020},
                      Dimensions{1660, 440, 1090, 1030, 1180}})
    {
        BodyRecipe body;
        body.dimensions = dims;
        auto model = anatomy_geometry(body);
        auto result =
            solve_shoulder(evaluate_body(body).skeleton, model, Side::left, ShoulderMotion::twist, 0, true, true, true);
        require(result.bind_inverted == 0 && result.bind_min_quality > .04 && result.flips23 > 0);
        require(result.inverted_tets == 0);
        require(result.elements.size() == 15264u + result.flips23 &&
                result.bind_mm.size() == result.solid_nodes_mm.size());
        for (auto tet : result.elements)
        {
            auto a = result.bind_mm.at(tet[0]);
            auto edge = [&](int k) {
                auto p = result.bind_mm.at(tet[k]);
                return PointMm{p.x - a.x, p.y - a.y, p.z - a.z};
            };
            auto b = edge(1), c = edge(2), d = edge(3);
            require(b.x * (c.y * d.z - c.z * d.y) + b.y * (c.z * d.x - c.x * d.z) + b.z * (c.x * d.y - c.y * d.x) > 0);
        }
        require(!result.tendon_faces.empty() && !result.aponeurosis_faces.empty());
        for (auto mesh : {&result.tendon_faces, &result.aponeurosis_faces})
            for (auto f : *mesh)
                for (int i : f)
                    require(i >= 0 && size_t(i) < result.transfer_mm.size());
        require(result.peak_compression < .43);
        // Exercise the thin cells that pinch during forward reach.
        if (dims.height_mm == 1550 || dims.height_mm == 1880)
        {
            auto reach = solve_shoulder(evaluate_body(body).skeleton, model, Side::left, ShoulderMotion::reach,
                                        dims.height_mm == 1550 ? 60 : 75, true, true, true);
            require(reach.elements == result.elements);
            require(reach.inverted_tets == 0 && reach.max_volume_error < .001);
        }
    }
    ShoulderStudy base9;
    auto layers = solve_layers(evaluate_body({}).skeleton, anatomy_geometry({}), Side::left, ShoulderMotion::reach, 45,
                               Dimensions{}, &base9);
    require(layers.membrane_mm.size() == 425 && layers.membrane_shift_mm > 0 && layers.overlap_mm <= base9.overlap_mm);
    auto [thin, thick] = std::minmax_element(layers.membrane_mm.begin(), layers.membrane_mm.end());
    require(*thin > 0 && *thick > 2 * (*thin));
    require(layers.skin_surface.tissue == Tissue::skin && layers.adipose_surface.tissue == Tissue::fat);
    auto wrapped = solve_layers(evaluate_body({}).skeleton, anatomy_geometry({}), Side::left, ShoulderMotion::reach, 45,
                                Dimensions{}, nullptr, true);
    auto coupled = solve_layers(evaluate_body({}).skeleton, anatomy_geometry({}), Side::left, ShoulderMotion::reach, 45,
                                Dimensions{}, nullptr, true, true);
    require(coupled.inverted_tets <= wrapped.inverted_tets && coupled.inversions <= wrapped.inversions);
    require(coupled.overlap_mm <= wrapped.overlap_mm && coupled.tendon_strain <= wrapped.tendon_strain);
    auto layered = solve_layers(evaluate_body({}).skeleton, anatomy_geometry({}), Side::left, ShoulderMotion::lift, 20,
                                Dimensions{}, nullptr, true, true, true);
    require(layered.inverted_tets == 0 && layered.tendon_strain < .45 && !layered.skin_surface.xyz.empty());
    auto groove_parts = anatomy_geometry({});
    for (auto &part : groove_parts)
        part.deltopectoral = part.name.starts_with("pectoralis") || part.name.starts_with("deltoid");
    auto groove = solve_layers(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                               Dimensions{}, nullptr, true, true, true);
    require(groove.inverted_tets == 0 && groove.inversions == 0 && !groove.tendon_faces.empty());
    require(std::isfinite(groove.tendon_strain) && !groove.skin_surface.xyz.empty());
    for (auto &part : groove_parts)
        part.elasticInsertion = true;
    auto elastic = solve_layers(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                Dimensions{}, nullptr, true, true, true);
    require(elastic.inverted_tets == 0 && elastic.inversions == 0);
    require(elastic.elements == groove.elements && elastic.tendon_strain <= groove.tendon_strain + 1e-7);
    require(elastic.skin_surface.xyz != groove.skin_surface.xyz);
    auto frame = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                  Dimensions{}, elastic, nullptr);
    auto next = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                 Dimensions{}, elastic, &frame);
    require(frame.elements == elastic.elements && next.elements == frame.elements);
    require(!frame.inversions && !frame.inverted_tets && !next.inversions && !next.inverted_tets);
    require(frame.peak_compression <= elastic.peak_compression + 1e-6 || frame.peak_compression <= .311);
    require(next.solved.back().xyz != frame.solved.back().xyz);
    require(next.skin_surface.xyz != elastic.skin_surface.xyz);
    auto fan = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                Dimensions{}, elastic, nullptr, true);
    auto &surface = fan.deltoid_surface;
    require(surface.sheetColumns == 25 && surface.xyz.size() == 21 * 25 * 6 && fan.cap_attachment.size() == 100);
    require(muscle_volume_mm3(surface) > 0 && fan.cap_offsets_mm.size() == 525);
    std::map<std::pair<unsigned, unsigned>, int> balance, degree;
    for (auto f : surface.triangles)
        for (int i = 0; i < 3; ++i)
        {
            unsigned a = f[i], b = f[(i + 1) % 3];
            require(a != b && a < 1050 && b < 1050);
            auto key = std::minmax(a, b);
            ++degree[key];
            balance[key] += a < b ? 1 : -1;
        }
    for (auto [k, v] : degree)
        require(v == 2 && balance[k] == 0);
    double capVolume = 0;
    for (size_t k = fan.solved.size() - 3; k < fan.solved.size(); ++k)
    {
        auto &m = fan.solved[k];
        require(m.sheetColumns == 9);
        capVolume += muscle_volume_mm3(m);
        if (k + 1 < fan.solved.size())
            for (int i = 0; i < 42; ++i)
                for (int q = 0; q < 3; ++q)
                    require(m.xyz[3 * (i * 9 + 8) + q] == fan.solved[k + 1].xyz[3 * i * 9 + q]);
    }
    require(std::abs(capVolume / muscle_volume_mm3(surface) - 1) < 1e-5);
    double bindVolume = 0;
    for (size_t k = fan.rest.size() - 3; k < fan.rest.size(); ++k)
        bindVolume += muscle_volume_mm3(fan.rest[k]);
    require(std::abs(capVolume / bindVolume - .95) < .002);
    auto back = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                 Dimensions{}, elastic, &fan, true);
    require(back.deltoid_surface.triangles == surface.triangles && back.cap_attachment == fan.cap_attachment);
    auto unified = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                    Dimensions{}, elastic, nullptr, true, true);
    require(unified.cap_rest.size() == 5760 && unified.cap_min_mm3 > 0);
    require(unified.cap_anchors.size() == 25 && unified.cap_gaps_mm.size() == 21);
    require(unified.cap_slide_mm > 0 && unified.fat_moved_mm3 > 0 && std::abs(unified.fat_balance_mm3) < 1e-6);
    require(unified.bind_mm.size() == unified.solid_nodes_mm.size());
    std::map<std::array<int, 3>, int> boundary;
    for (size_t i = unified.cap_tet_start; i < unified.elements.size(); ++i)
        for (int j = 0; j < 4; ++j)
        {
            std::array<int, 3> f{};
            for (int k = 0; k < 3; ++k)
                f[k] = unified.elements[i][(j + k + 1) % 4] - unified.cap_node_start;
            std::sort(f.begin(), f.end());
            ++boundary[f];
        }
    for (auto face : unified.deltoid_surface.triangles)
    {
        std::array<int, 3> f{int(face[0]), int(face[1]), int(face[2])};
        std::sort(f.begin(), f.end());
        require(boundary.at(f) == 1);
        boundary.erase(f);
    }
    for (auto &[key, n] : boundary)
        require(n == 2);
    auto integrated = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                       Dimensions{}, elastic, nullptr, true, true, true);
    require(integrated.arm_heads.size() == 7 && integrated.cap_min_mm3 > 0);
    for (auto &head : integrated.arm_heads)
    {
        require(head.xyz.size() == 1200 && head.triangles.size() == 796);
        require(muscle_volume_mm3(head) > 0);
        std::map<std::pair<unsigned, unsigned>, int> faces;
        for (auto f : head.triangles)
            for (int i = 0; i < 3; ++i)
                ++faces[std::minmax(f[i], f[(i + 1) % 3])];
        for (auto &[edge, n] : faces)
            require(n == 2);
    }
    auto regional = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                     Dimensions{}, elastic, nullptr, false, true, true, true, true);
    require(regional.arm_heads.size() == 11 && regional.arm_cells.size() == 12672 && regional.arm_min > 0);
    require(regional.fat_grid.size() == 5175 && regional.fat_cells.size() == 3264 &&
            regional.arm_tendons.size() == 352);
    require(!regional.septa.triangles.empty() && regional.regional_depth.size() == 1200);
    auto again = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                  Dimensions{}, elastic, &regional, false, true, true, true, true);
    auto active = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                   Dimensions{}, elastic, nullptr, false, true, true, true, true, true);
    require(active.fiber_rest.size()==176 && active.peak_activation>0 && active.arm_min>0);
    auto replay = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                   Dimensions{}, elastic, &active, false, true, true, true, true, true);
    require(replay.arm_sheet.xyz.size()==8400 && replay.sheet_slip<=2.01 && replay.arm_inverted==0);
    auto mapped = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                   Dimensions{}, elastic, nullptr, false, true, true, true, true, true, true);
    require(mapped.templated && mapped.sheet_bind.size()==2800 && mapped.arm_min>0);
    auto nextMapped = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                   Dimensions{}, elastic, &mapped, false, true, true, true, true, true, true);
    require(nextMapped.arm_rest6==mapped.arm_rest6 && nextMapped.sheet_slip<=1.61 && !nextMapped.arm_inverted);
    auto link = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                 Dimensions{}, elastic, nullptr, false, true, true, true, true, true, true, true);
    require(link.coupling_columns>0 && link.reverse_mm>0 && link.arm_min>0 && link.pectoral_sheet.triangles.size()==240);
    std::map<std::pair<unsigned,unsigned>,int> skinEdges;
    for(auto f:link.skin_surface.triangles)for(int j=0;j<3;++j)++skinEdges[std::minmax(f[j],f[(j+1)%3])];
    for(auto &edge:skinEdges)require(edge.second==2);
    require(2*(link.skin_surface.xyz.size()/3)==link.skin_surface.triangles.size()+4);
    auto fixedFrame=[&](const ShoulderStudy *prior){
        return advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                Dimensions{}, elastic, prior, false,true,true,true,true,true,true,true,true);
    };
    auto fixedFirst=fixedFrame(nullptr);
    auto fixedNext=fixedFrame(&fixedFirst);
    require(fixedFirst.skin_surface.triangles==fixedNext.skin_surface.triangles);
    require(fixedFirst.skin_bind.xyz==fixedNext.skin_bind.xyz && fixedNext.coupling_columns>0);
    require(fixedNext.reverse_mm>0 && fixedNext.arm_min>0);
    {
        auto rig=evaluate_body({}).skeleton;
        auto parts=groove_parts;
        auto sc=rig.at("clavicle.L").world_mm;
        auto gh=rig.at("shoulder.L").world_mm;
        auto delta=bind_thorax(rig,parts);
        require(delta.y>0 && std::abs(rig.at("clavicle.L").world_mm.y-sc.y-delta.y)<1e-6);
        require(gh.y==rig.at("shoulder.L").world_mm.y);
        for(auto &j:rig.joints)if(j.parent>=0)
            require(std::abs(j.local_mm.y+rig.joints.at(j.parent).world_mm.y-j.world_mm.y)<1.e-6);
        auto frame21=[&](double angle,const ShoulderStudy *prior,bool sliding=false,bool dynamic=false,int recovery=0){
            auto seed21=solve_layers(rig,parts,Side::left,ShoulderMotion::reach,angle,
                                     Dimensions{},nullptr,true,true,true);
            return advance_shoulder(rig,parts,Side::left,ShoulderMotion::reach,angle,
                                    Dimensions{},seed21,prior,false,true,true,true,true,true,true,true,true,true,sliding,dynamic,recovery);
        };
        auto zero=frame21(0,nullptr);
        auto out=frame21(5,&zero);
        auto back=frame21(0,&out);
        require(out.path_step && !back.path_step && zero.skin_surface.triangles==back.skin_surface.triangles);
        require(zero.material_xyz.size()==back.material_xyz.size() && !zero.material_xyz.empty());
        for(size_t i=0;i<zero.material_xyz.size();++i)
            require(std::abs(zero.material_xyz[i]-back.material_xyz[i])<1.e-6);
        auto start=frame21(0,nullptr,true);
        auto forward=frame21(5,&start,true);
        auto reverse=frame21(0,&forward,true);
        require(reverse.skin_surface.triangles==start.skin_surface.triangles);
        require(reverse.slip_total.size()==start.skin_surface.xyz.size()/3);
        require(!reverse.path_step && reverse.material_xyz.empty() && reverse.skin_weights.empty());
        double peak=0;
        for(size_t i=0;i<reverse.slip_total.size();++i)
        {
            require(std::isfinite(reverse.slip_total[i]) && reverse.slip_total[i]>=forward.slip_total[i]);
            require(std::abs(reverse.slip_total[i]-forward.slip_total[i]-reverse.slip_mm[i])<1e-8);
            peak=std::max(peak,forward.slip_mm[i]);
        }
        require(peak>0 && reverse.coupling_columns>0);
        auto neutral23=frame21(0,nullptr,true,true);
        auto moving23=frame21(5,&neutral23,true,true);
        auto back23=frame21(0,&moving23,true,true);
        require(!back23.path_step && back23.skin_weights.empty());
        auto start24=frame21(0,nullptr,true,true,3);
        auto move24=frame21(5,&start24,true,true,3);
        auto end24=frame21(0,&move24,true,true,3);
        require(end24.viscous_slip.size()==start24.skin_surface.xyz.size()/3);
        require(!end24.path_step && end24.material_xyz.empty() && end24.skin_weights.empty());
        double magnitude=0;
        for(auto v:end24.viscous_slip)magnitude+=v.x*v.x+v.y*v.y+v.z*v.z;
        require(std::isfinite(magnitude) && magnitude>0);
        auto start25=frame21(0,nullptr,true,true,4);
        auto out25=frame21(5,&start25,true,true,4);
        auto back25=frame21(0,&out25,true,true,4);
        require(out25.inverse_error_mm<.001 && back25.inverse_error_mm<.001);
        require(!back25.path_step && back25.material_xyz.empty() && back25.skin_weights.empty());
        require(back25.material_flow.size()==back25.material_rest.size());
        require(back25.fascia_compliance.size()==back25.material_rest.size());
        require(!back25.fascia_compliance.empty());
        size_t stuck=0;
        for(auto flag:moving23.skin_sticking)stuck+=flag;
        require(stuck>0 && stuck<moving23.skin_sticking.size());
        require(back23.skin_velocity_mm_s.size()==reverse.slip_total.size());
        for(auto v:back23.skin_velocity_mm_s)
            require(std::isfinite(v.x+v.y+v.z));
        require(out.arm_min>0 && back.arm_min>0 && out.coupling_columns>0);
    }
    auto correction=register_thorax(fixedNext,evaluate_body({}).skeleton,Side::left);
    require(correction.x==0 && correction.y>0 && correction.y<=14);
    require(again.fat_mass.size() == 3450 && std::abs(again.fat_balance_mm3) < 1.e-5);
    auto volume = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                   Dimensions{}, elastic, nullptr, true, true, true, true);
    require(volume.arm_cells.size() == 8064 && volume.arm_nodes_mm.size() == 2975);
    require(volume.arm_tendons.size() == 224 && volume.arm_min > 0 && !volume.arm_inverted);
    require(volume.fat_mass.size() == 1050 && volume.fat_cells.size() == 960 && volume.fat_grid.size() == 1575);
    require(std::all_of(volume.fat_mass.begin(), volume.fat_mass.end(), [](double a) { return a > 0; }));
    std::map<std::array<int, 3>, int> armFaces;
    for (auto t : volume.arm_cells)
        for (int j = 0; j < 4; ++j)
        {
            std::array<int, 3> f{t[j], t[(j + 1) % 4], t[(j + 2) % 4]};
            std::sort(f.begin(), f.end());
            ++armFaces[f];
        }
    int exterior = 0;
    for (auto &[face, n] : armFaces)
    {
        require(n == 1 || n == 2);
        exterior += n == 1;
    }
    require(exterior == 7 * (24 * 32 + 32));
    auto follow = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                   Dimensions{}, elastic, &volume, true, true, true, true);
    require(follow.arm_cells == volume.arm_cells && follow.arm_rest6 == volume.arm_rest6);
    require(follow.arm_min > 0 && std::abs(follow.fat_balance_mm3) < 1.e-6);
    require(follow.fat_cells == volume.fat_cells);
    double fatDelta = 0;
    for (size_t i = 0; i < volume.fat_mass.size(); ++i)
        fatDelta += volume.fat_mass[i] - follow.fat_mass[i];
    require(std::abs(fatDelta) < 1.e-6);
    auto unified2 = advance_shoulder(evaluate_body({}).skeleton, groove_parts, Side::left, ShoulderMotion::lift, 90,
                                     Dimensions{}, elastic, &unified, true, true);
    require(unified2.elements == unified.elements && unified2.cap_min_mm3 > 0);
    require(wrapped.skin_surface.xyz != layers.skin_surface.xyz && wrapped.inverted_tets == layers.inverted_tets);
    for (auto mesh : {&layers.adipose_surface, &layers.skin_surface, &wrapped.adipose_surface, &wrapped.skin_surface})
    {
        require(!mesh->triangles.empty());
        std::map<std::pair<unsigned, unsigned>, int> edges;
        for (auto f : mesh->triangles)
            for (int i = 0; i < 3; i++)
            {
                auto a = f[i], b = f[(i + 1) % 3];
                require(a != b && a < mesh->xyz.size() / 3);
                ++edges[std::minmax(a, b)];
            }
        for (auto &edge : edges)
            require(edge.second == 2);
    }
    require(muscle_volume_mm3(layers.skin_surface) > muscle_volume_mm3(layers.adipose_surface));
    ShoulderStudy before;
    auto fascia =
        solve_fascia(evaluate_body({}).skeleton, anatomy_geometry({}), Side::left, ShoulderMotion::reach, 45, &before);
    require(fascia.trap_compression < .32 && fascia.trap_compression < before.trap_compression);
    require(fascia.overlap_mm < before.overlap_mm && fascia.fascia_mm.size() == 425);
    require(fascia.anterior_fold.size() == 192 && fascia.posterior_fold.size() == 192 &&
            fascia.fascia_faces.size() == 384);
    auto mesh = shoulder_envelope(fascia);
    require(!mesh.triangles.empty());
    std::map<std::pair<unsigned, unsigned>, int> incidence;
    for (auto f : mesh.triangles)
        for (int i = 0; i < 3; i++)
        {
            unsigned a = f[i], b = f[(i + 1) % 3];
            require(a != b && a < mesh.xyz.size() / 3);
            ++incidence[std::minmax(a, b)];
        }
    for (auto &e : incidence)
        require(e.second == 2);
    BodyRecipe full;
    full.dimensions = {1660, 440, 1090, 1030, 1180};
    auto skeleton = evaluate_body(full).skeleton;
    auto parts = anatomy_geometry(full);
    BodyRecipe petite;
    petite.dimensions = {1550, 360, 810, 635, 855};
    auto rotated = solve_shoulder(evaluate_body(petite).skeleton, anatomy_geometry(petite), Side::left,
                                  ShoulderMotion::twist, 45, true, true, true, true);
    require(rotated.inverted_tets < 10 && rotated.tet_error < .20);
    for (size_t i = 0; i < rotated.solid_nodes_mm.size(); i++)
    {
        auto a = rotated.solid_nodes_mm[i], b = rotated.bind_mm[i];
        require(std::hypot(a.x - b.x, a.y - b.y, a.z - b.z) < 150.);
    }
    auto fibrous = solve_shoulder(skeleton, parts, Side::left, ShoulderMotion::twist, 30, true, true, true, true);
    require(fibrous.bind_inverted == 0 && fibrous.fibers.size() == 369 && fibrous.footprints.size() == 864);
    require(fibrous.fiber_strain.size() == fibrous.fibers.size());
    bool longer = false, shorter = false;
    for (double s : fibrous.fiber_strain)
    {
        require(std::isfinite(s));
        longer |= s > .01;
        shorter |= s < -.01;
    }
    require(longer && shorter);
    for (auto &path : fibrous.fibers)
    {
        require(path.size() >= 10);
        for (auto id : path)
            require(id >= 0 && size_t(id) < fibrous.solid_nodes_mm.size());
    }
    for (auto f : fibrous.footprints)
    {
        require(f[0] != f[1] && f[1] != f[2] && f[0] != f[2]);
        for (auto id : f)
            require(id >= 0 && size_t(id) < fibrous.solid_nodes_mm.size());
    }
    for (int angle : {15, 30, 45})
    {
        auto s = solve_shoulder(skeleton, parts, Side::left, ShoulderMotion::twist, angle);
        require(s.probes > 10000 && s.inversions == 0 && s.min_ratio > 0);
        require(s.local_error < .10 && s.peak_compression < .42 && s.tendon_strain < .65);
        require(s.max_volume_error < .001);
        auto solid = solve_shoulder(skeleton, parts, Side::left, ShoulderMotion::twist, angle, true, true);

        require(solid.elements.size() == 15264 && solid.elements == s.elements);
        require(solid.inverted_tets * 10 < s.inverted_tets && solid.tet_error < s.tet_error);
        require(solid.inverted_tets == 0 && solid.peak_compression < .43);
        require(solid.inversions == 0 && solid.min_ratio > 0);
        auto right = solve_shoulder(skeleton, parts, Side::right, ShoulderMotion::twist, angle, true, true);
        require(right.inverted_tets == 0 && right.inversions == 0 && right.min_ratio > 0);
        require(right.peak_compression < .43 && right.tendon_strain < .43 && right.max_volume_error < .001);
        require(solid.tendon_strain < .43 && solid.max_volume_error < .001);
        for (auto tet : solid.elements)
            for (int index : tet)
                require(index >= 0 && size_t(index) < solid.solid_nodes_mm.size());
    }
}
