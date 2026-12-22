#include "avatelier/garment/garment.hpp"
#include "avatelier/body/shoulder.hpp"
#include <map>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
using namespace avatelier;
#include "../src/garment/live/outfit.hpp"
void check(bool ok)
{
    if (!ok)
        throw std::runtime_error("garment invariant");
}
int main(int argc, char **argv)
{
    check(argc == 2);
    {
        auto body = build_character(BodyRecipe{});
        auto load = [&](const char *name, Pieces &pieces) {
            std::ifstream input(std::filesystem::path(argv[1]).parent_path() / name);
            std::ostringstream src;
            src << input.rdbuf();
            return arrangeShirt(src.str(), body, pieces);
        };
        Pieces outer, inner;
        auto coat = load("blazer.ava", outer);
        auto shirt = load("oxford.ava", inner);
        int split = int(outer.size()), total = split + int(inner.size());
        auto seams = coat.seams.size() + shirt.seams.size();
        addUnderShirt(coat, outer, shirt, inner);
        check(outer.size() == total && coat.positions_mm.size() == total && coat.seams.size() == seams);
        check(coat.inner_support.size() == split && coat.inner_bend == shirt.fabric.bend);
        std::map<std::string, double> cuffDepth;
        for (const auto &face : coat.faces)
            for (int corner : face.corners)
                cuffDepth[face.panel] = std::max(cuffDepth[face.panel], coat.flat_mm.at(corner)[1]);
        for (std::string side : {"L", "R"})
        {
            auto girth = [&](std::string prefix) {
                return cuffDepth.at(prefix + side + "F") + cuffDepth.at(prefix + side + "B");
            };
            check(std::abs(girth("") - girth("shirt_") - 44.) < 1e-5);
        }
        for (int ref : coat.inner_support)
            check(ref == -1 || (ref >= split && ref < total));
        for (auto &spring : coat.springs)
            check((spring.a < split) == (spring.b < split));
        for (auto &seam : coat.seams)
            for (size_t j = 0; j < seam.particles.size(); ++j)
                check((seam.particles[j] < split) == (seam.partners[j] < split));
        for (auto &face : coat.faces)
            for (int v : face.vertices)
                check(v >= 0 && v < total && (v >= split) == face.panel.starts_with("shirt_"));
    }
    std::ifstream stream(argv[1]);
    std::ostringstream pattern;
    pattern << stream.rdbuf();
    check(stream.good());
    std::ifstream gradedFile(std::filesystem::path(argv[1]).parent_path() / "graded.ava");
    check(gradedFile.good());
    std::ostringstream gradedSource;
    gradedSource << gradedFile.rdbuf();
    for (auto dims : {Dimensions{1550, 360, 810, 635, 855}, Dimensions{}, Dimensions{1880, 500, 1130, 860, 1020},
                      Dimensions{1660, 440, 1090, 1030, 1180}})
    {
        BodyRecipe recipe;
        recipe.dimensions = dims;
        auto skirtFit = compile_pattern(gradedSource.str(), recipe);
        check(skirtFit.inside_samples == 0 && skirtFit.seams.at(1).particles.size() == 48);
        check(skirtFit.values.at("frontEase") >= 0 && skirtFit.values.at("sweepEase") <= 45);
        check(skirtFit.values.at("girth") >= skirtFit.values.at("body.waist"));
        auto fit = compile_pattern(pattern.str(), recipe);
        auto &v = fit.values;
        check(std::abs(v.at("body.chest") - dims.chest_mm) < 2);
        check(v.at("width") * 2 >= std::max({v.at("body.hip"), v.at("body.chest"), v.at("body.waist")}) + 40);
        check(fit.inside_samples == 0 && fit.min_gap_mm > 0 && fit.sample_count > 0);
        check(fit.curves == 6 && fit.darts.size() == 4);
        for (const auto &dart : fit.darts)
            check(dart.intake_mm == v.at("take") && dart.particles.size() > 2);
        check(fit.seams.size() == 4 && fit.max_strain < .12);
        check(std::count(fit.pinned.begin(), fit.pinned.end(), true) >= 4);
    }
    const std::string skirtSource = "pattern 1\nstep 20\npleated_skirt test 12 200 1050 164 138 18 135 ";
    auto belted =
        compile_pattern("pattern 1\nstep 20\nfit 6\nwaistband 40\npleated_skirt test 12 200 1055 164 138 18 135 8");
    check(belted.waistband_mm == 40 && belted.seams.size() == 3 && belted.seams[1].particles.size() == 24);
    for (int id : belted.seams[1].particles)
        check(!belted.pinned[id]);
    check(std::count(belted.pinned.begin(), belted.pinned.end(), true) == 24);
    auto start = belted.positions_mm;
    SimulationOptions moving;
    moving.action = Action::Walk;
    auto state = simulate(belted, {}, 14, 0, {}, moving);
    check(belted.positions_mm != start && state.peak_strain < .3);
    const std::string flexPattern = "pattern 1\nstep 20\nfit 6\nwaistband 40\nelastic 120 35\nweave 380 145 "
                                    "92\npleated_skirt test 12 200 1055 164 138 18 135 8";
    auto flex = compile_pattern(flexPattern);
    check(flex.woven && flex.warp > flex.weft && flex.release > .9 && flex.band_anchor == 120);
    check(std::count(flex.warp_edges.begin(), flex.warp_edges.end(), true) == 288);
    check(std::count(flex.band_edges.begin(), flex.band_edges.end(), true) == 72);
    auto easePattern = flexPattern;
    easePattern.insert(easePattern.find("pleated_skirt"), "ease 12 8 16\n");
    auto relaxed = compile_pattern(easePattern);
    check(relaxed.faces.size() == flex.faces.size() && relaxed.pinned == flex.pinned);
    for (size_t i = 0; i < flex.pinned.size(); ++i)
        if (flex.pinned[i])
            check(relaxed.positions_mm[i] == flex.positions_mm[i]);
    check(relaxed.flat_mm != flex.flat_mm && relaxed.seams[1].particles == flex.seams[1].particles);
    for (auto bad : {"ease -1 0 0", "ease 0 0 46", "ease 1 2 3\nease 1 2 3"})
    {
        try
        {
            compile_pattern(std::string("pattern 1\nstep 20\n") + bad +
                            "\npleated_skirt test 12 200 1055 164 138 18 135 8");
            check(false);
        }
        catch (const PatternError &e)
        {
            check(e.line >= 3);
        }
    }
    auto rim = flex.positions_mm;
    simulate(flex, {}, 2, 0);
    bool displaced = false;
    for (size_t j = 0; j < rim.size(); ++j)
        if (flex.pinned[j] && rim[j] != flex.positions_mm[j])
            displaced = true;
    check(displaced);
    try
    {
        compile_pattern("pattern 1\nstep 20\nweave 100 100 101");
        check(false);
    }
    catch (const PatternError &e)
    {
        check(e.line == 3);
    }
    auto skirt = compile_pattern(skirtSource + "8");
    check(skirt.folds.size() == 240 && skirt.faces.size() == 480 && skirt.positions_mm.size() == 264);
    check(skirt.seams.size() == 1 && skirt.seams.front().particles.size() == 11);
    check(skirt.max_strain < 1e-7 && std::count(skirt.pinned.begin(), skirt.pinned.end(), true) == 24);
    check(skirt.folds[0].angle * skirt.folds[10].angle < 0);
    auto deviation = [&](Garment g) {
        simulate(g, {}, 36, 4.5);
        double sum = 0;
        for (auto &fold : g.folds)
            sum += std::abs(std::remainder(fold_angle(g, fold) - fold.angle, 2 * std::acos(-1.)));
        return sum;
    };
    check(deviation(skirt) < deviation(compile_pattern(skirtSource + "0")));
    try
    {
        compile_pattern(skirtSource + "-1");
        check(false);
    }
    catch (const PatternError &e)
    {
        check(e.line == 3);
    }
    // Two disconnected sheets start within the contact shell.
    auto layers = compile_pattern("pattern 1\nstep 20\npanel a 80 80 0 0 30 front\npanel b 80 80 0 0 31 front");
    auto off = layers;
    auto unchanged = layers;
    SimulationOptions predictor;
    int predictions = 0;
    predictor.neural_step = [&](const std::vector<float> &features) {
        ++predictions;
        check(features.size() == layers.positions_mm.size() * 9);
        return std::vector<float>(features.size() / 3, 0);
    };
    check(simulate(unchanged, {}, 1, 0, {}, predictor).neural_accepted == 0 && predictions > 0);
    predictor.neural_step = [](auto &) { return std::vector<float>{}; };
    auto invalid = layers;
    try
    {
        simulate(invalid, {}, 1, 0, {}, predictor);
        check(false);
    }
    catch (const std::invalid_argument &)
    {
    }
    check(simulate(off, {}, 1, 0, {}, {0, true}).contact_projections == 0);
    check(simulate(layers, {}, 1, 0).contact_projections > 0);
    check(unchanged.positions_mm == layers.positions_mm);
    check(layers.positions_mm[37][2] - layers.positions_mm[12][2] > 3.);
    auto bent = compile_pattern("pattern 1\nstep 20\npanel a 80 80 0 0 30 front");
    for (auto &v : bent.positions_mm)
    {
        double angle = std::asin(std::clamp(v[0] * std::acos(-1.) / 80., -1., 1.));
        v[0] = angle * 80 / std::acos(-1.);
        v[2] = std::abs(v[0]) * .25;
        v[0] *= std::sqrt(1 - .25 * .25);
    }
    bent.fabric.bend = 0;
    auto rigid = bent;
    rigid.fabric.bend = 38;
    auto curvature = [](Garment g) {
        simulate(g, {}, 1, 0);
        auto left = g.faces[2].vertices;
        auto right = g.faces[5].vertices;
        return std::acos(-1.) - std::abs(fold_angle(g, {{left[1], left[2], left[0], right[1]}, 0}));
    };
    check(curvature(rigid) < curvature(bent));
    const std::string sheet = "pattern 1\nstep 10\npanel p 80 80 0 0 20 front\n";
    auto swatch = sheet + "edge top p 0 80 80 80\npin top";
    auto cloth = compile_pattern(swatch);
    auto rest = cloth.positions_mm;
    double light = 0, heavy = 0;
    for (auto material : {"cotton", "denim", "silk", "stretch"})
    {
        auto sample = cloth;
        sample.fabric = fabric_preset(material);
        int count = 0;
        auto stats = simulate(sample, {}, 42, 3, [&](const Motion &m, const Garment &state) {
            check(m.frame == count++ && std::isfinite(m.peak_strain));
            for (size_t i = 0; i < rest.size(); ++i)
                if (state.pinned[i])
                    check(state.positions_mm[i] == rest[i]);
        });
        check(count == 43 && stats.wind > 2.99 && sample.positions_mm != rest);
        check(std::abs(stats.mass_g - 0.0064 * sample.fabric.gsm) < 1e-6);
        if (sample.fabric.name == "silk")
            light = stats.hem_z_mm;
        if (sample.fabric.name == "denim")
            heavy = stats.hem_z_mm;
    }
    check(light > heavy);
    auto custom = compile_pattern(sheet + "fabric custom 165 1650 280 38 2.1 0.42 0.85");
    check(custom.fabric.gsm == 165 && custom.fabric.friction == .42);
    for (auto bad : {"fabric unknown", "fabric silk\nfabric cotton", "fabric custom -1 1650 280 38 2.1 0.42 0.85"})
    {
        bool caught = false;
        try
        {
            compile_pattern(sheet + bad);
        }
        catch (const PatternError &)
        {
            caught = true;
        }
        check(caught);
    }
    auto flare = compile_pattern(sheet + "curve p left 0 80 -10 0 0 from -20");
    check(std::find(flare.flat_mm.begin(), flare.flat_mm.end(), Garment::Point{-20, 0, 0}) != flare.flat_mm.end());
    auto curved = compile_pattern(sheet + "curve p top 0 80 20 20 0");
    check(std::find(curved.flat_mm.begin(), curved.flat_mm.end(), Garment::Point{40, 65, 0}) != curved.flat_mm.end());
    auto darted = compile_pattern(sheet + "dart p 40 10 40 70 12");
    check(darted.positions_mm.size() == 81 && darted.flat_mm.size() == 86);
    int centre = darted.darts.at(0).particles.at(3);
    std::set<double> legs;
    for (const auto &f : darted.faces)
        for (int i = 0; i < 3; ++i)
            if (f.vertices[i] == centre)
                legs.insert(darted.flat_mm.at(f.corners[i])[0]);
    check(legs == std::set<double>{34, 46});
    for (auto suffix :
         {"curve p left 10 80 0 0 0 from -10", "curve p left 0 80 0 0 0 from -80", "curve p left 0 30 8 8 2", "curve p top 0 80 10 10 0\ncurve p top 20 60 5 5 0", "dart p 0 10 30 60 4",
          "dart p 40 10 30 60 20", "dart p 40 10 30 60 8\ndart p 40 20 40 70 6",
          "cut p 30 30 20 20\ndart p 40 10 40 70 12",
          "panel q 80 80 0 0 -20 back\ncurve p top 0 80 20 20 0\nedge a p 0 80 80 80\nedge b q 0 80 80 80\nsew a b"})
    {
        bool rejected = false;
        try
        {
            compile_pattern(sheet + suffix);
        }
        catch (const PatternError &)
        {
            rejected = true;
        }
        check(rejected);
    }
    auto calc =
        compile_pattern("pattern 1\nstep 10\nlet a = 2 + 3 * 4\nlet b = up((a+8)/2)\npanel p b snap(29) 0 0 10 front");
    check(calc.values.at("a") == 14 && calc.values.at("b") == 20 && calc.faces.size() == 12);
    for (auto expr : {"3/0", "unknown", "2+3)", "1e3", "snap()", "1.2.3", "min(1)"})
    {
        bool rejected = false;
        try
        {
            compile_pattern(std::string("pattern 1\nstep 10\nlet bad = ") + expr + "\npanel p 20 20 0 0 10 front");
        }
        catch (const PatternError &e)
        {
            rejected = e.line == 3;
        }
        check(rejected);
    }
    std::string base = "pattern 1\nstep 10\npanel f 40 20 0 0 10 front\npanel b 40 20 0 0 -10 back\nedge a f 0 0 0 "
                       "20\nedge b b 0 0 0 20\n";
    auto reject = [&](std::string tail, int line) {
        try
        {
            compile_pattern(base + tail);
        }
        catch (const PatternError &e)
        {
            check(e.line == line);
            return;
        }
        check(false);
    };
    reject("path p f 0 0 10 10", 7);
    reject("path p f 0 0 0 20 0 10", 7);
    reject("path p f 0 0 0 20 40 20 40 0 0 0", 7);
    reject("slice p a 10 10", 7);
    reject("slice p a 0 30", 7);
    reject("slice p a 5 10", 7);
    reject("slice p missing 0 10", 7);
    reject("slice p a 0 10\nslice q b 0 10\nsew p q\nsew a b", 10);
    reject("sew a b unknown", 7);
    auto flipped = compile_pattern(base + "slice reversed b 20 0\nsew a reversed auto");
    check(flipped.positions_mm == compile_pattern(base + "sew a b").positions_mm);
    reject("sew a unknown", 7);
    reject("edge c b 0 20 0 0\nsew a c", 8);
    reject("edge c b 0 0 0 10\nsew a c", 8);
    reject("sew a b\nsew a b", 8);
    reject("edge c b 10 0 10 20", 7);
    reject("edge c b 0 0 0 15", 7);
    reject("pin a extra", 7);
    reject("sew a b\nanchor f 0 0 1 2 3\nanchor b 0 0 1 2 4", 9);
    auto anchored = compile_pattern(base + "anchor f 10 10 15 22 30");
    check(std::count(anchored.pinned.begin(), anchored.pinned.end(), true) == 1);
    check(std::find(anchored.positions_mm.begin(), anchored.positions_mm.end(), Garment::Point{15, 22, 30}) !=
          anchored.positions_mm.end());
    auto g = compile_pattern(base + "pin a\nsew a b\npin b");
    check(g.positions_mm.size() == 27 && g.flat_mm.size() == 30 && g.faces.size() == 32);
    check(std::count(g.pinned.begin(), g.pinned.end(), true) == 3);
    for (int i : g.seams[0].particles)
        check(g.pinned[i]);
    std::ostringstream json, obj;
    g.cloth_model(json);
    g.obj(obj);
    check(json.str().find("eve.cloth-model") != std::string::npos && obj.str().find("g f") != std::string::npos);
    auto cut = compile_pattern(
        "pattern 1\nstep 10\npanel p 30 30 0 0 10 front\ncut p 10 10 10 10\nedge hem p 10 10 20 10\npin hem");
    check(cut.faces.size() == 16);

    std::ifstream shirtFile(std::filesystem::path(argv[1]).parent_path() / "side_slit.ava");
    std::ostringstream source;
    source << shirtFile.rdbuf();
    auto shirt = compile_pattern(source.str());
    auto panels = compile_pattern(source.str(), {}, Sewing::Deferred);
    check(panels.seams.size() == 4 && panels.faces.size() == shirt.faces.size());
    std::set<int> endpoints;
    for (const auto &seam : panels.seams)
    {
        check(seam.particles.size() == seam.partners.size());
        for (size_t i = 0; i < seam.particles.size(); ++i)
            for (int v : {seam.particles[i], seam.partners[i]})
                check(v >= 0 && size_t(v) < panels.positions_mm.size() && endpoints.insert(v).second);
    }
    check(endpoints.size() == 160 && panels.positions_mm.size() == shirt.positions_mm.size() + 80);
    check(shirt.seams.size() == 4 && shirt.seams[2].particles.size() == 24);
    // Each free boundary is a cycle. Neck, two cuffs and hem including both vents.
    for (auto [style, expected] : std::map<std::string, size_t>{{"oxford", 17}, {"hoodie", 14}, {"dress", 16}, {"blazer", 13}})
    {
        std::ifstream input(std::filesystem::path(argv[1]).parent_path() / (style + ".ava"));
        std::ostringstream patternSource;
        patternSource << input.rdbuf();
        auto sample = compile_pattern(patternSource.str(), {}, Sewing::Deferred);
        check(sample.seams.size() == expected);
        auto weldedSample = compile_pattern(patternSource.str());
        check(sample.curves >= 8 && weldedSample.faces.size() == sample.faces.size());
        for (auto &seam : sample.seams)
            if (seam.a.starts_with("arm"))
            {
                double reach = 0;
                for (int v : seam.particles)
                    reach = std::max(reach, std::abs(sample.flat_mm[v][0] - sample.flat_mm[seam.particles[0]][0]));
                check(reach > 10);
            }
        check(style != "dress" || sample.darts.size() == 4);
        std::set<std::string> pieces;
        for (auto &f : sample.faces) pieces.insert(f.panel);
        check(pieces.size() == (style == "oxford" ? 7 : 8));
        for (const auto &s : sample.seams)
            check(s.particles.size() >= 2 && s.particles.size() == s.partners.size());
    }
    std::ifstream sixFile(std::filesystem::path(argv[1]).parent_path() / "six_panel.ava");
    std::ostringstream sixSource;
    sixSource << sixFile.rdbuf();
    auto six = compile_pattern(sixSource.str(), {}, Sewing::Deferred);
    auto joined = compile_pattern(sixSource.str());
    check(six.seams.size() == 12 && six.faces.size() == joined.faces.size());
    std::set<int> bodyEnds, sleeveEnds;
    for (size_t i = 0; i < six.seams.size(); ++i)
    {
        auto &ends = i < 8 ? bodyEnds : sleeveEnds;
        const auto &s = six.seams[i];
        check(s.particles.size() == s.partners.size());
        for (size_t j = 0; j < s.particles.size(); ++j)
            for (int v : {s.particles[j], s.partners[j]})
                check(ends.insert(v).second);
    }
    check(bodyEnds.size() == 232 && sleeveEnds.size() == 96);
    check(std::count_if(sleeveEnds.begin(), sleeveEnds.end(), [&](int v) { return bodyEnds.count(v); }) == 16);
    // Four closed loops of four particles each at the shoulder and underarm junctions.
    check(six.positions_mm.size() == joined.positions_mm.size() + 164 - 4);
    std::map<std::pair<int, int>, int> usage;
    for (auto &f : shirt.faces)
        for (int k = 0; k < 3; ++k)
            ++usage[std::minmax(f.vertices[k], f.vertices[(k + 1) % 3])];
    std::map<int, std::vector<int>> openEdges;
    for (auto [edge, n] : usage)
        if (n == 1)
        {
            openEdges[edge.first].push_back(edge.second);
            openEdges[edge.second].push_back(edge.first);
        }
    std::multiset<int> lengths;
    while (!openEdges.empty())
    {
        int v = openEdges.begin()->first, first = v, prev = -1, count = 0;
        do
        {
            auto adjacent = openEdges.at(v);
            check(adjacent.size() == 2);
            openEdges.erase(v);
            int next = adjacent[0] == prev ? adjacent[1] : adjacent[0];
            prev = v;
            v = next;
            ++count;
        } while (v != first);
        lengths.insert(count * 20);
    }
    check(lengths == std::multiset<int>{440, 440, 600, 1360});
    std::ostringstream guide;
    shirt.sewing_svg(guide);
    check(guide.str().find("460 mm") != std::string::npos && guide.str().find("300 mm") != std::string::npos);
}
