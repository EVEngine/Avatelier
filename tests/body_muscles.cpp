#include "avatelier/body/body_muscles.hpp"
#include "avatelier/body/tissue_field.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numbers>
#include <stdexcept>
using namespace avatelier;
int main(int argc, char **argv)
try
{
    // Endpoints are disjoint. Both triangles move, with first impact at t = 1/3.
    Character sheet;
    sheet.positions = {{0, 0, 0}, {.01f, 0, 0}, {0, .01f, 0}};
    sheet.triangles = {{0, 1, 2}};
    auto end = sheet;
    for (auto &p : end.positions)
        p[2] = .001f;
    AnatomyPart tri{
        "probe", Tissue::muscle, {.001f, .001f, .001f, .002f, .001f, .001f, .001f, .002f, .001f}, {{0, 1, 2}}};
    auto target = tri;
    for (int k = 2; k < 9; k += 3)
        target.xyz[k] = -.001f;
    double toi = skin_impact(sheet, end, tri, target);
    if (!(toi <= 1. / 3 && toi >= 1. / 3 - 1. / 4096))
        throw std::runtime_error("tunneling");
    std::vector<SkinHit> hits;
    skin_impact(sheet, end, tri, target, &hits);
    if (hits.size() != 1 || hits[0].time != toi || std::abs(hits[0].remaining_mm.z + 2) > .001)
        throw std::runtime_error("relative rollback");
    for (auto &p : end.positions)
        p[2] = -.003f;
    if (skin_impact(sheet, end, tri, target) <= 1)
        throw std::runtime_error("separating trajectory");
    auto skin = build_character({});
    auto parts = anatomy_geometry({});
    auto rest = solve_body_muscles(skin, parts, {});
    if (rest.layers.skin.positions != skin.positions || rest.solids != 202 || rest.tetrahedra != 83568)
        throw std::runtime_error("rest");
    std::cout << rest.solids << " solids, " << rest.tetrahedra << " tets\n";
    for (auto name :
         {"supraspinatus.L", "biceps_short.L", "rectus.R", "longissimus.L", "gluteus_medius.R", "vastus_lateralis.L",
          "gastrocnemius.R", "masseter.L", "abductor_pollicis_brevis.R", "abductor_hallucis.L", "piriformis.L"})
    {
        auto r = solve_body_muscles(skin, parts, {{name, {.8}}});
        auto &u = r.layers.outer_mm;
        double peak = *std::max_element(u.begin(), u.end());
        std::cout << name << " " << r.mean_local_error << " " << r.max_volume_error << " " << r.peak_contact_mm << " "
                  << peak << " spheres " << r.interior_spheres << " bone " << r.bone_sphere_contacts << " muscle "
                  << r.muscle_sphere_contacts << " gaps " << r.peak_bone_sphere_mm << " " << r.peak_muscle_sphere_mm
                  << std::endl;
        if (r.inversions || r.max_volume_error > .02 || r.mean_local_error > .05 || peak <= 0)
            throw std::runtime_error("contraction");
        for (size_t j = 0; j < r.muscles.size(); ++j)
        {
            const auto &a = rest.muscles[j], &b = r.muscles[j];
            if ((a.xyz != b.xyz) != (a.name == name))
                throw std::runtime_error("isolation");
            for (size_t k = 0; k < 3; k++)
                if (a.xyz[k] != b.xyz[k] || a.xyz[a.xyz.size() - 1 - k] != b.xyz[b.xyz.size() - 1 - k])
                    throw std::runtime_error("pin");
        }
    }
    // Compress an activated 24-point loft between two rigid faces. The
    // comparison has identical activation and pins but no confining walls.
    auto source = std::find_if(parts.begin(), parts.end(), [](auto &m) { return m.name == "supraspinatus.L"; });
    if (source == parts.end() || source->xyz.size() != 146 * 3)
        throw std::runtime_error("missing six-ring test template");
    auto sample = *source;
    size_t tip = sample.xyz.size() / 3 - 1;
    auto setPoint = [&](size_t i, double x, double y, double z) {
        sample.xyz[i * 3] = float(x * .001);
        sample.xyz[i * 3 + 1] = float(y * .001);
        sample.xyz[i * 3 + 2] = float(z * .001);
    };
    setPoint(0, 0, 0, -35);
    setPoint(tip, 0, 0, 35);
    for (size_t i = 1; i < tip; i++)
    {
        double t = 2 * std::numbers::pi * ((i - 1) % 24) / 24;
        setPoint(i, 10 * std::cos(t), 10 * std::sin(t), -25. + 10 * ((i - 1) / 24));
    }
    std::vector<AnatomyPart> fixture{sample};
    std::map<std::string, MuscleDrive> contraction{{sample.name, {.7, {0, 0, 7}, {0, 0, -7}}}};
    // Place a 6 mm fat pad over the free side of the fixture. Same skin
    // patch, anchors and activation in the free and confined solves.
    Character patch;
    patch.skeleton = skin.skeleton;
    constexpr unsigned side = 21;
    for (unsigned row = 0; row < side; ++row)
        for (unsigned col = 0; col < side; ++col)
        {
            patch.positions.push_back({.001f * (int(col) - 10), .016f, .002f * (int(row) - 10)});
            patch.normals.push_back({0, 1, 0});
            patch.fat_mm.push_back(6);
            unsigned i = row * side + col;
            if (row && col)
            {
                patch.triangles.push_back({i - side - 1, i - 1, i});
                patch.triangles.push_back({i - side - 1, i, i - side});
            }
        }
    auto freeBelly = solve_body_muscles(patch, fixture, contraction, true);
    TissueHistory sequence;
    auto initial = solve_body_muscles(patch, fixture, contraction, true, &sequence);
    if (initial.layers.skin.positions != freeBelly.layers.skin.positions)
        throw std::runtime_error("history start");
    // A loaded patch crosses the cylinder when its independent endpoint moves below it.
    auto moving = patch;
    for (auto &v : moving.positions)
        v[1] = .005f;
    auto continued = solve_body_muscles(moving, fixture, contraction, false, &sequence);
    auto impact = skin_impact(initial.layers.skin, continued.layers.skin, initial.muscles[0], continued.muscles[0]);
    std::cout << "rollback " << continued.first_impact << " residual " << impact << std::endl;
    if (continued.first_impact > 1 || impact <= 1)
        throw std::runtime_error("persistent tissue contact");
    auto buried = patch;
    for (auto &p : buried.positions)
        p[1] = .009f;
    auto fitted = solve_body_muscles(buried, fixture, contraction, true);
    double lift = *std::max_element(fitted.fit_mm.begin(), fitted.fit_mm.end());
    std::cout << "clearance fit mm " << lift << std::endl;
    if (lift < 1 || lift > 3 || *std::max_element(freeBelly.fit_mm.begin(), freeBelly.fit_mm.end()) != 0)
        throw std::runtime_error("initial tissue fit");
    for (int side : {-1, 1})
    {
        AnatomyPart wall{"wall", Tissue::bone, {}, {}};
        for (int i = 0; i < 8; i++)
        {
            wall.xyz.push_back(float(.0201 * side + (i & 1 ? .01 : -.01)));
            wall.xyz.push_back(i & 2 ? .03f : -.03f);
            wall.xyz.push_back(i & 4 ? .05f : -.05f);
        }
        for (unsigned i = 0; i < 3; i++)
        {
            unsigned a = 1u << i, b = 1u << ((i + 1) % 3), c = 1u << ((i + 2) % 3);
            wall.triangles.insert(wall.triangles.end(),
                                  {{0, c, b}, {b, c, b + c}, {a, a + b, a + c}, {a + b, 7, a + c}});
        }
        fixture.push_back(wall);
    }
    auto squeezed = solve_body_muscles(patch, fixture, contraction, true);
    std::cout << "reaction mm " << squeezed.peak_reaction_mm << " impact " << toi << std::endl;
    if (!(squeezed.peak_reaction_mm > 0 && squeezed.peak_reaction_mm <= .08))
        throw std::runtime_error("pad reaction");
    size_t centre = side * side / 2;
    auto &a0 = freeBelly.layers;
    auto &a1 = squeezed.layers;
    std::cout << "fat interface " << a0.inner_mm[centre] << " -> " << a1.inner_mm[centre] << " skin "
              << a0.outer_mm[centre] << " -> " << a1.outer_mm[centre] << " thickness " << a1.skin.fat_mm[centre]
              << std::endl;
    if (a1.outer_mm[centre] <= a0.outer_mm[centre] || a1.inner_mm[centre] <= a0.inner_mm[centre] ||
        a1.skin.fat_mm[centre] <= 0 || squeezed.fascia_slide_mm == squeezed.skin_slide_mm)
        throw std::runtime_error("fat and skin transfer");
    if (argc == 3)
    {
        std::ofstream out(argv[2]);
        out << "x_mm,z_mm,free_inner,free_outer,squeezed_inner,squeezed_outer,fat_mm,fascia_x,skin_x\n";
        for (size_t i = 0; i < patch.positions.size(); ++i)
            out << 1000 * patch.positions[i][0] << "," << 1000 * patch.positions[i][2] << "," << a0.inner_mm[i] << ","
                << a0.outer_mm[i] << "," << a1.inner_mm[i] << "," << a1.outer_mm[i] << "," << a1.skin.fat_mm[i] << ","
                << squeezed.fascia_slide_mm[i][0] << "," << squeezed.skin_slide_mm[i][0] << "\n";
        if (!out)
            throw std::runtime_error("layer export");
    }
    auto width = [&](const BodyMuscles &r, int axis) {
        auto &v = r.muscles.front().xyz;
        double lo = 0, hi = 0;
        for (size_t i = 1 + 2 * 24; i < 1 + 4 * 24; i++)
        {
            double q = 1000. * v[3 * i + axis];
            lo = std::min(lo, q);
            hi = std::max(hi, q);
        }
        return hi - lo;
    };
    std::cout << "squeeze x " << width(freeBelly, 0) << " -> " << width(squeezed, 0) << " y " << width(freeBelly, 1)
              << " -> " << width(squeezed, 1) << " contacts " << squeezed.bone_sphere_contacts << " local "
              << squeezed.mean_local_error << " volume " << squeezed.max_volume_error << std::endl;
    if (!squeezed.bone_sphere_contacts || squeezed.inversions || squeezed.max_volume_error > .02 ||
        width(freeBelly, 0) < 21 || width(squeezed, 0) > 20.4 || width(squeezed, 1) <= width(freeBelly, 1))
        throw std::runtime_error("compression response");
    auto adjacent = sample;
    adjacent.name = "adjacent";
    for (size_t i = 0; i < adjacent.xyz.size(); i += 3)
        adjacent.xyz[i] += .0202f;
    auto passive = solve_body_muscles(skin, std::vector<AnatomyPart>{sample, adjacent}, contraction, true);
    std::cout << "passive " << passive.passive_solids << " displacement " << passive.passive_displacement_mm
              << " volume " << passive.max_volume_error << " surface " << passive.peak_contact_mm << std::endl;
    if (passive.passive_solids != 1 || passive.passive_displacement_mm < .05 || passive.inversions ||
        passive.max_volume_error > .02 || passive.muscles[1].xyz == adjacent.xyz)
        throw std::runtime_error("passive response");
    if (!passive.fascia_contacts || passive.peak_fascia_slip_mm <= .01)
        throw std::runtime_error("fascia did not slide");
    auto third = adjacent;
    third.name = "far";
    for (size_t i = 0; i < third.xyz.size(); i += 3)
        third.xyz[i] += .02001f;
    auto press = contraction;
    press[sample.name].origin_mm.x = press[sample.name].insertion_mm.x = 4;
    auto chain = solve_body_muscles(skin, std::vector<AnatomyPart>{sample, adjacent, third}, press, true);
    std::cout << "chain " << chain.passive_solids << " second " << chain.secondary_solids << " slip "
              << chain.peak_fascia_slip_mm << " contact " << chain.peak_contact_mm << std::endl;
    contraction[adjacent.name] = contraction.at(sample.name);
    auto paired = solve_body_muscles(skin, std::vector<AnatomyPart>{sample, adjacent}, contraction);
    std::cout << "paired " << paired.muscle_sphere_contacts << " contacts, gap " << paired.peak_muscle_sphere_mm
              << " surface " << paired.peak_contact_mm << " volume " << paired.max_volume_error << " local "
              << paired.mean_local_error << std::endl;
    if (paired.bone_sphere_contacts || !paired.muscle_sphere_contacts || paired.inversions ||
        paired.max_volume_error > .02 || paired.interior_spheres != 2 * squeezed.interior_spheres)
        throw std::runtime_error("paired contraction");
    if (paired.peak_contact_mm > .1 || paired.peak_muscle_sphere_mm > .1 || paired.mean_local_error > .01 ||
        squeezed.mean_local_error > .01 || squeezed.peak_contact_mm > .1)
        throw std::runtime_error("residual pressure");
    if (argc >= 2)
    {
        std::ofstream output(argv[1]);
        output << "state,body,node,x_mm,y_mm,z_mm\n";
        auto emit = [&](const char *label, const BodyMuscles &r) {
            for (size_t b = 0; b < r.muscles.size(); ++b)
            {
                auto &v = r.muscles[b].xyz;
                for (size_t i = 0; i < v.size(); i += 3)
                    output << label << "," << b << "," << i / 3 << "," << 1000. * v[i] << "," << 1000. * v[i + 1] << ","
                           << 1000. * v[i + 2] << "\n";
            }
        };
        emit("free", freeBelly);
        emit("compressed", squeezed);
        emit("paired", paired);
        emit("passive", passive);
        emit("chain", chain);
        if (!output)
            throw std::runtime_error("probe export");
    }
    for (auto dims : {Dimensions{1550, 360, 810, 635, 855}, Dimensions{1880, 500, 1130, 860, 1020},
                      Dimensions{1660, 440, 1090, 1030, 1180}})
    {
        BodyRecipe recipe;
        recipe.dimensions = dims;
        auto bind = build_character(recipe);
        auto meshes = anatomy_geometry(recipe);
        auto trial = flex_elbow(bind, meshes, Side::right, 85);
        auto anchor = [](const auto &parts, std::string name) {
            for (const auto &p : parts)
                if (p.name == name)
                    return PointMm{p.xyz[0], p.xyz[1], p.xyz[2]};
            throw std::runtime_error("missing bone " + name);
        };
        auto span = [&](const auto &parts) {
            auto a = anchor(parts, "scaphoid.R"), b = anchor(parts, "finger_distal_middle.R");
            return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
        };
        if (std::abs(span(meshes) - span(trial.bones)) > 1e-6 ||
            std::abs(anchor(meshes, "finger_distal_middle.R").y - anchor(trial.bones, "finger_distal_middle.R").y) <
                .05 ||
            anchor(meshes, "finger_distal_middle.L").y != anchor(trial.bones, "finger_distal_middle.L").y)
            throw std::runtime_error("hand must follow its forearm rigidly");
        std::cout << "right " << dims.height_mm << " " << trial.inversions << " " << trial.max_volume_error << " "
                  << trial.peak_contact_mm << std::endl;
        if (trial.inversions || trial.max_volume_error > .02 || trial.tetrahedra != rest.tetrahedra)
            throw std::runtime_error("right elbow");
        double slide = 0;
        for (auto v : trial.fascia_slide_mm)
            slide = std::max(slide, double(std::hypot(v[0], v[1], v[2])));
        if (!(slide > 0 && slide < 5))
            throw std::runtime_error("membrane slide");
    }
}
catch (const std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 1;
}
