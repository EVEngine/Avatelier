#include "crest_guide.hpp"
#include "axial.hpp"
#include "axial_reference.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace avatelier::detail
{
namespace
{
using P = PointMm;
P plus(P a, P b, double t = 1)
{
    return {a.x + t * b.x, a.y + t * b.y, a.z + t * b.z};
}
P delta(P a, P b)
{
    return plus(a, b, -1);
}
P lerp(P a, P b, double t)
{
    return plus(a, delta(b, a), t);
}
P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
P normalized(P a)
{
    double n = std::hypot(a.x, a.y, a.z);
    if (!(n > 1e-8))
        throw std::invalid_argument("degenerate bone section");
    return {a.x / n, a.y / n, a.z / n};
}
struct Ring
{
    P p;
    double width, depth;
    double bow = 0;  // lateral bend of a plate, zero on both outer edges
    double roll = 0; // section rotation about the curve tangent, radians
};
// Swept elliptical sections. Plates use parallel horizontal slices; curved
// shafts use an axis perpendicular to the path and the reference direction.
void sweep(std::vector<AnatomyPart> &parts, std::string name, double scale, const std::vector<Ring> &rows, P ref,
           bool plate = false)
{
    AnatomyPart part{name, Tissue::bone, {}, {}};
    constexpr unsigned n = 16;
    auto vertex = [&](P p) {
        for (double d : {p.x, p.y, p.z})
            part.xyz.push_back(float(d * .001));
    };
    auto cap = [&](const Ring &r) {
        if (plate)
            return plus(r.p, normalized(cross({0, -1, 0}, ref)), scale * r.bow);
        return r.p;
    };
    vertex(cap(rows.front()));
    unsigned first = 1;
    for (size_t i = 0; i < rows.size(); i++)
    {
        auto r = rows[i];
        auto tangent =
            plate ? P{0, -1, 0} : normalized(delta(rows[i + 1 < rows.size() ? i + 1 : i].p, rows[i ? i - 1 : 0].p));
        auto v = normalized(cross(tangent, ref)), u = cross(v, tangent);
        auto across = plus(P{}, u, std::cos(r.roll));
        u = plus(across, v, std::sin(r.roll));
        v = cross(tangent, u);
        for (unsigned j = 0; j < n; j++)
        {
            double angle = 2 * std::numbers::pi * j / n;
            vertex(plus(plus(r.p, u, scale * r.width * std::cos(angle)), v,
                        scale * (r.depth * std::sin(angle) + r.bow * std::pow(std::sin(angle), 2))));
            unsigned a = first + j, b = first + (j + 1) % n;
            if (i == 0)
                part.triangles.push_back({0, b, a});
            else
            {
                part.triangles.push_back({a - n, b - n, b});
                part.triangles.push_back({a - n, b, a});
            }
        }
        first += n;
    }
    vertex(cap(rows.back()));
    for (unsigned j = 0; j < n; j++)
        part.triangles.push_back({first, first - n + j, first - n + (j + 1) % n});
    parts.push_back(std::move(part));
}
} // namespace
// Keep the shoulder solver's calibrated fascial boundary independent of
// triangulation and mesh resolution of the innominate. Never export this guide.
AnatomyPart crest_guide(const Skeleton &rig, Side side, double pelvicFlare)
{
    double s = rig.at("crown").world_mm.y / 1750.;
    double span = (rig.at("shoulder.L").world_mm.x - rig.at("shoulder.R").world_mm.x) / (414 * s);
    double frame = std::clamp(span - 1, -.12, .12);
    double crest = (reference::bi_iliac + reference::bi_iliac_sd * (.5 + 3 * frame) - 12) / 2;
    std::string tag = side == Side::left ? ".L" : ".R";
    auto hip = rig.at("hip" + tag).world_mm;
    auto h = [&](double x, double y, double z) {
        double flare = pelvicFlare * std::clamp(y / 120., 0., 1.);
        return plus(hip, {(side == Side::left ? 1 : -1) * (x - 90 + 12 * flare), y - 10 * flare, z}, s);
    };
    std::vector<AnatomyPart> guide;
    sweep(guide, "iliac_crest" + tag, s,
          {{h(42, 95, -77), 5, 6}, {h(58, 118, -66), 6, 6}, {h(79, 131, -42), 6, 7},
           {h(96, 134, -21), 6, 7}, {h(crest - 14, 126, 4), 6, 6}, {h(crest, 106, 33), 7, 6},
           {h(crest - 3, 86, 43), 6, 6}}, {0, 1, 0});
    return std::move(guide.front());
}
void axial_bones(std::vector<AnatomyPart> &parts, const Skeleton &rig, const BodyShape &shape)
{
    auto at = [&](std::string key) { return rig.at(key).world_mm; };
    double s = at("crown").y / 1750.;
    auto top = at("upper_chest"), waist = at("lumbar");
    double heightScale = (top.y - waist.y) / 330.75;
    // Keep the skeletal frame independent of soft tissue girths. The shoulder
    // span modulates the neutral reference, with bounded stylization.
    using namespace reference;
    double span = (at("shoulder.L").x - at("shoulder.R").x) / (414 * s);
    double frame = std::clamp(span - 1, -.12, .12);
    double breadth = std::lerp(rib_width_f, rib_width_m, .5 + .5 * shape.rib_size) + frame * 140;
    double depth = std::lerp(rib_depth_f, rib_depth_m, .5 + .5 * shape.rib_size) + frame * 50;
    double height = std::lerp(rib_height_f, rib_height_m, .5 + .5 * shape.rib_size);
    double crest = (bi_iliac + bi_iliac_sd * (.5 + 3 * frame) - 12) / 2;
    auto chest = [&](double x, double down, double z) { return P{x * s, top.y - down * heightScale, z * s}; };
    auto spine = [&](double d) { return chest(0, d, -51 - 22 * std::sin(d / 291 * std::numbers::pi)); };
    auto plate = [&](std::string name, std::vector<Ring> rows, P ref = P{1, 0, 0}) {
        sweep(parts, name, s, rows, ref, true);
    };
    auto rod = [&](std::string name, std::vector<Ring> rows, P ref = P{0, 1, 0}) { sweep(parts, name, s, rows, ref); };
    auto sc = at("clavicle.L");
    auto sternum = [&](double d) { return chest(0, d, 65 + .35 * (d - 21) - .001 * (d - 21) * (d - 21)); };
    plate("manubrium", {{{0, sc.y + 7 * s, sc.z}, 20, 7}, {sternum(31), 27, 9}, {sternum(61), 15, 7}});
    plate("sternum", {{sternum(60), 15, 7}, {sternum(90), 12, 6}, {sternum(158), 16, 7}, {sternum(181), 12, 6}});
    plate("xiphoid", {{sternum(180), 10, 5}, {sternum(195), 8, 4}, {sternum(211), 2, 2}});
    for (int i = 0; i < 12; i++)
    {
        double d = 23 * i;
        plate("T" + std::to_string(i + 1),
              {{spine(d), 13, 12}, {spine(d + 5), 16, 14}, {spine(d + 18), 16, 14}, {spine(d + 23), 14, 13}});
        auto root = spine(d + 9);
        rod("spinous" + std::to_string(i + 1),
            {{plus(root, {0, 0, -8}, s), 8, 7},
             {plus(root, {0, -6, -18}, s), 6, 6},
             {plus(root, {0, -17, -28}, s), 3, 3}},
            {1, 0, 0});
    }
    auto hip = at("hip.L");
    pelvic_bones(parts, hip, s, crest + 6, shape.pelvic_flare);
    auto sac = [&](double y, double z) { return P{0, hip.y + y * s, z * s}; };
    rod("coccyx", {{sac(-29, -59), 6, 5}, {sac(-39, -54), 5, 4}, {sac(-51, -44), 2, 2}}, {1, 0, 0});
    // Fit each curve between the actual end plates, including proportion changes.
    auto column = [&](std::string prefix, int count, P a, P b, double bow, double radius) {
        auto center = [&](double t) {
            return P{0, std::lerp(a.y, b.y, t), std::lerp(a.z, b.z, t) + bow * s * std::sin(t * std::numbers::pi)};
        };
        for (int i = 0; i < count; ++i)
        {
            auto name = prefix + std::to_string(i + 1);
            auto point = [&](double t) { return center((i + t) / count); };
            double r = radius * (.9 + .2 * i / (count - 1));
            plate(name, {{point(.03), r, .8*r}, {point(.5), .91*r, .76*r}, {point(.97), r, .8*r}});
            rod("spinous_" + name, {{point(.4), .42*r, .41*r},
                                    {plus(point(.6), {0, 0, -r}, s), .36*r, .35*r},
                                    {plus(point(.84), {0, 0, -1.85*r}, s), .21*r, .2*r}}, {1, 0, 0});
        }
    };
    // Seat C1 below the occipital condyles of the fitted BodyParts3D mesh.
    column("C", 7, plus(at("head"), {0, 56, -18}, s), spine(0), 10, 14);
    column("L", 5, spine(276), sac(107, -23), 17, 21);
    auto jaw = [&](double x, double y, double z) { return plus(at("head"), {x, y, z}, s); };
    rod("hyoid", {{jaw(-15, -23, 15), 3, 3}, {jaw(0, -23, 31), 4, 3}, {jaw(15, -23, 15), 3, 3}});
    for (int side : {1, -1})
    {
        std::string tag = side > 0 ? ".L" : ".R";
        auto off = [&](P p, double x, double y, double z) { return plus(p, {side * x, y, z}, s); };
        // Parameterize posterior origins by thoracic segment. The lower costal
        // margin joins the preceding cartilage, never the sternum directly.
        constexpr double widths[] = {66, 90, 109, 121, 130, 136, 140, 141, 138, 130, 116, 91};
        // Regional sweep, independent of the soft tissue girths.
        constexpr double falls[] = {18, 26, 34, 42, 50, 58, 66, 72, 77, 78, 66, 51};
        constexpr double reach[] = {2.74, 2.70, 2.64, 2.58, 2.50, 2.43, 2.35, 2.26, 2.13, 1.99, 1.48, 1.04};
        constexpr double ends[] = {32, 61, 88, 114, 139, 160, 179};
        P previous{};
        std::vector<P> wall;
        for (int i = 0; i < 12; i++)
        {
            double d = 23 * i + 10;
            // The costal margin narrows towards the waist. Preserve the
            // superior arc and leave the floating tips free below it.
            double taperAtWaist = std::clamp((i - 4.) / 4, 0., 1.);
            double w = widths[i] * (breadth - 7) / 282 * (1 - .105 * taperAtWaist);
            double drop = falls[i] + (height - 317) * std::clamp((i - 9.) / 2, 0., 1.);
            double startZ = spine(d).z / s;
            double endAngle = reach[i];
            double front = i < 6 ? 72 + 6 * i : 102 - 6 * (i - 6);
            front += (depth - 171) * std::clamp(1 - std::abs(i - 4.) / 3, 0., 1.);
            std::vector<Ring> rows;
            for (int j = 0; j <= 24; j++)
            {
                double t = j / 24., a = endAngle * t;
                double phase = std::sin(std::numbers::pi * t);
                double x = 11 + (w - 11) * std::sin(a) * (1 + .026 * std::sin(2 * a));
                double z =
                    startZ + (front - startZ) * (.5 - .5 * std::cos(a)) - 32 * std::sin(2 * a) * std::exp(-1.23 * a);
                double down = d + drop * (.5 - .5 * std::cos(std::numbers::pi * t)) + (3 + i * .65) * phase;
                double taper = (i >= 10 && j > 19) ? (25 - j) / 6. : 1;
                // Narrow neck, flattened shaft and flared costochondral end.
                double neck = std::exp(-std::pow((t - .11) / .065, 2));
                double thick = 5.6 + 1.6 * phase - 1.9 * neck + 1.3 * t * t;
                double roll = side * ((i == 0 ? .93 : .34) * (1 - t) - .26 * phase);
                rows.push_back({chest(side * x, down, z), taper * thick,
                                taper * (3.15 + 1.9 * std::exp(-9 * t) + .75 * t * t), 0, roll});
            }
            rod("rib" + std::to_string(i + 1) + tag, rows);
            if (i < 9)
            {
                const auto &xyz = parts.back().xyz;
                for (size_t j = 0; j < xyz.size(); j += 3)
                    if (xyz[j + 2] < 0)
                        wall.push_back({xyz[j] * 1000., xyz[j + 1] * 1000., xyz[j + 2] * 1000.});
            }
            if (i >= 10)
                continue;
            auto a = rows.back().p;
            auto b = i < 7 ? off(sternum(ends[i]), i ? 10 : 16, 0, 0) : previous;
            auto bend = off(lerp(a, b, .47), 0, i < 7 ? -2 : -1, 5);
            rod("cartilage" + std::to_string(i + 1) + tag, {{a, 6, 4}, {bend, 6, 4}, {b, 5, 4}});
            previous = bend;
        }

        // The blade follows the posterolateral thorax. Its lateral edge thickens
        // toward the glenoid while the spine continues into the acromion.
        auto g = shoulder_frame(rig, side > 0 ? Side::left : Side::right);
        // A rolling contact envelope spans intercostal gaps without imprinting
        // individual ribs on the blade. Bound travel on unusually wide rigs.
        auto fit = [&](P p, double clearance) {
            double target = p.z + 24 * s;
            for (auto q : wall)
            {
                auto d = delta(p, q);
                target = std::min(target, q.z + (d.x * d.x + d.y * d.y) / (72 * s) - clearance * s);
            }
            p.z = target;
            return p;
        };
        auto medial = fit(g.medial, 11), tip = fit(g.inferior, 10), ac = g.acromion;
        // Keep the superior angle aligned with the root of the scapular spine.
        medial.z = std::min(medial.z, g.medial.z + 5 * s);
        rod("clavicle" + tag, {{g.sternum, 10, 9},
                               {off(lerp(g.sternum, ac, .24), 0, 0, 13), 8, 7},
                               {off(lerp(g.sternum, ac, .52), 0, 0, 6), 6, 6},
                               {off(lerp(g.sternum, ac, .8), 0, 0, -6), 6, 8},
                               {ac, 7, 10}});
        auto socket = off(g.glenoid, -18, 0, -7);
        auto neck = off(socket, -15, 0, -18);
        double theta = scapular_internal * std::numbers::pi / 180;
        P width{side * std::cos(theta), 0, std::sin(theta)};
        plate("scapula" + tag,
              {{off(medial, 5, 20, 3), 6, 3},
               {off(medial, 23, 14, 10), 29, 4, 4. * side},
               {off(medial, 34, 10, 17), 44, 4, 6. * side},
               {lerp(medial, neck, .52), 59, 7, -4. * side},
               {off(medial, 37, -16, 19), 51, 5, -6. * side},
               {lerp(off(medial, 34, -31, 15), fit(off(medial, 34, -31, 10), 10), .4), 46, 4, -6. * side},
               {fit(off(medial, 28, -55, 4), 11), 38, 4, -7. * side},
               {fit(off(medial, 21, -78, 1), 10), 30, 4, -5. * side},
               {off(tip, 4, 28, 1), 21, 5, -3. * side},
               {off(tip, 1, 9, 0), 12, 5},
               {tip, 5, 3}},
              width);
        rod("scapular_spine" + tag, {{off(medial, 1, 0, -4), 4, 4},
                                     {off(medial, 22, -4, 2), 6, 6},
                                     {off(medial, 42, -4, 12), 8, 9},
                                     {off(neck, -22, -8, -29), 9, 10},
                                     {off(neck, -6, 0, -21), 10, 10},
                                     {off(ac, -14, -5, -21), 8, 9}});
        rod("acromion" + tag, {{off(ac, -16, -6, -22), 8, 9}, {ac, 7, 13}, {off(ac, 14, -2, 9), 6, 9}});
        rod("glenoid" + tag, {{neck, 14, 12}, {socket, 18, 14}, {off(socket, 4, 0, 1), 15, 12}});
        rod("coracoid" + tag, {{neck, 7, 8},
                               {off(neck, -6, 9, 13), 7, 8},
                               {off(neck, -5, 12, 28), 7, 7},
                               {off(g.coracoid, -5, 5, -6), 6, 7},
                               {g.coracoid, 5, 5}});
    }
}
} // namespace avatelier::detail
