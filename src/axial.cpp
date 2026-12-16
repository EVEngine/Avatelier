#include "axial.hpp"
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
    vertex(rows.front().p);
    unsigned first = 1;
    for (size_t i = 0; i < rows.size(); i++)
    {
        auto r = rows[i];
        auto tangent =
            plate ? P{0, -1, 0} : normalized(delta(rows[i + 1 < rows.size() ? i + 1 : i].p, rows[i ? i - 1 : 0].p));
        auto v = normalized(cross(tangent, ref)), u = cross(v, tangent);
        for (unsigned j = 0; j < n; j++)
        {
            double angle = 2 * std::numbers::pi * j / n;
            vertex(plus(plus(r.p, u, scale * r.width * std::cos(angle)), v, scale * r.depth * std::sin(angle)));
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
    vertex(rows.back().p);
    for (unsigned j = 0; j < n; j++)
        part.triangles.push_back({first, first - n + j, first - n + (j + 1) % n});
    parts.push_back(std::move(part));
}
} // namespace
void axial_bones(std::vector<AnatomyPart> &parts, const Skeleton &rig)
{
    auto at = [&](std::string key) { return rig.at(key).world_mm; };
    double s = at("crown").y / 1750.;
    auto top = at("upper_chest"), waist = at("lumbar");
    double heightScale = (top.y - waist.y) / 330.75;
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
    rod("thoracolumbar", {{spine(276), 16, 14}, {spine(298), 17, 15}, {plus(waist, {0, 0, -35}, s), 19, 16}},
        {1, 0, 0});
    auto pelvis = at("pelvis");
    auto sac = [&](double y, double z) { return plus(pelvis, {0, y, z}, s); };
    plate("sacrum", {{sac(34, -48), 35, 17},
                     {sac(15, -63), 52, 20},
                     {sac(-24, -80), 34, 13},
                     {sac(-57, -76), 16, 9},
                     {sac(-75, -64), 7, 5}});
    for (int side : {1, -1})
    {
        std::string tag = side > 0 ? ".L" : ".R";
        auto off = [&](P p, double x, double y, double z) { return plus(p, {side * x, y, z}, s); };
        // Parameterize posterior origins by thoracic segment. The lower costal
        // margin joins the preceding cartilage, never the sternum directly.
        constexpr double widths[] = {66, 90, 109, 121, 130, 136, 140, 141, 138, 130, 116, 91};
        constexpr double ends[] = {32, 61, 88, 114, 139, 160, 179};
        P previous{};
        for (int i = 0; i < 12; i++)
        {
            double d = 23 * i + 10, w = widths[i], drop = 19 + 5 * i;
            double startZ = spine(d).z / s;
            double endAngle = i == 11 ? 1.05 : i == 10 ? 1.59 : 2.68 - .062 * i;
            double front = i < 6 ? 72 + 6 * i : 102 - 4 * (i - 6);
            std::vector<Ring> rows;
            for (int j = 0; j <= 24; j++)
            {
                double t = j / 24., a = endAngle * t;
                double x = 11 + (w - 11) * std::sin(a);
                double z = startZ + (front - startZ) * (.5 - .5 * std::cos(a)) - 22 * std::sin(2 * a) * std::exp(-a);
                double down =
                    d + drop * (.5 - .5 * std::cos(std::numbers::pi * t)) + 5 * std::sin(std::numbers::pi * t);
                double taper = (i >= 10 && j > 19) ? (25 - j) / 6. : 1;
                rows.push_back({chest(side * x, down, z), taper * (j < 2 ? 6 : 7), taper * (j < 2 ? 5 : 3.7)});
            }
            rod("rib" + std::to_string(i + 1) + tag, rows);
            if (i >= 10)
                continue;
            auto a = rows.back().p;
            auto b = i < 7 ? off(sternum(ends[i]), i ? 10 : 16, 0, 0) : previous;
            auto bend = off(lerp(a, b, .47), 0, i < 7 ? -3 : -1, 5);
            rod("cartilage" + std::to_string(i + 1) + tag, {{a, 6, 4}, {bend, 6, 4}, {b, 5, 4}});
            previous = bend;
        }

        // Each hemipelvis bridges the sacrum and pubic symphysis. Two separate
        // rami leave the obturator foramen open below the acetabular rim.
        auto hip = at("hip" + tag);
        auto h = [&](double x, double y, double z) { return off(hip, x - 90, y, z); };
        plate("ilium" + tag,
              {{h(87, 131, -23), 14, 5},
               {h(87, 126, -21), 39, 8},
               {h(88, 117, -19), 61, 9},
               {h(84, 101, -16), 78, 12},
               {h(79, 74, -15), 83, 14},
               {h(72, 51, -17), 68, 16},
               {h(72, 29, -10), 42, 18},
               {h(73, 3, 0), 21, 17}},
              {side * .58, 0, .82});
        plate("ischium" + tag, {{h(74, 8, -11), 22, 17},
                                {h(71, -17, -21), 18, 16},
                                {h(65, -47, -30), 14, 16},
                                {h(59, -67, -28), 18, 19},
                                {h(56, -76, -21), 12, 13}});
        rod("pubis" + tag, {{h(74, 4, 5), 14, 14},
                            {h(57, 1, 35), 11, 12},
                            {h(28, -6, 62), 10, 10},
                            {h(6, -12, 72), 14, 10},
                            {h(0, -12, 72), 14, 10}});
        rod("inferior_ramus" + tag,
            {{h(58, -65, -22), 13, 11}, {h(47, -64, 9), 9, 9}, {h(25, -49, 44), 8, 8}, {h(6, -25, 70), 10, 9}},
            {1, 0, 0});
        std::vector<Ring> rim;
        for (int j = 0; j <= 20; j++)
        {
            double a = (-.28 + 1.56 * j / 20) * std::numbers::pi;
            rim.push_back({h(88, 22 * std::sin(a), 23 * std::cos(a)), 9, 7});
        }
        rod("acetabulum" + tag, rim, {1, 0, 0});
        // The blade follows the posterolateral thorax. Its lateral edge thickens
        // toward the glenoid while the spine continues into the acromion.
        auto g = shoulder_frame(rig, side > 0 ? Side::left : Side::right);
        auto medial = g.medial, tip = g.inferior, ac = g.acromion;
        rod("clavicle" + tag, {{g.sternum, 10, 9},
                               {off(lerp(g.sternum, ac, .24), 0, 0, 13), 8, 7},
                               {off(lerp(g.sternum, ac, .52), 0, 0, 6), 6, 6},
                               {off(lerp(g.sternum, ac, .8), 0, 0, -6), 6, 8},
                               {ac, 7, 10}});
        auto socket = off(g.glenoid, -18, 0, -7);
        auto neck = off(socket, -15, 0, -18);
        P width{side * .85, 0, .53};
        plate("scapula" + tag,
              {{off(medial, 5, 20, 3), 6, 3},
               {off(medial, 28, 11, 15), 37, 4},
               {lerp(medial, neck, .52), 59, 7},
               {off(medial, 37, -21, 15), 51, 6},
               {off(medial, 28, -50, 5), 38, 5},
               {off(tip, 4, 28, 1), 21, 5},
               {tip, 5, 3}},
              width);
        rod("scapular_spine" + tag, {{medial, 4, 4},
                                     {off(medial, 28, -5, 5), 8, 9},
                                     {off(neck, -6, 0, -15), 10, 10},
                                     {off(ac, -14, -5, -21), 8, 9}});
        rod("acromion" + tag, {{off(ac, -16, -6, -22), 8, 9}, {ac, 7, 13}, {off(ac, 14, -2, 9), 6, 9}});
        rod("glenoid" + tag, {{neck, 14, 12}, {socket, 18, 14}, {off(socket, 4, 0, 1), 15, 12}});
        rod("coracoid" + tag, {{neck, 7, 8}, {off(neck, 0, 11, 24), 8, 7}, {g.coracoid, 6, 6}});
    }
}
} // namespace avatelier::detail
