#include "avatelier/body/geometry.hpp"
#include "reference_tables.hpp"
#include "proportions.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
namespace avatelier
{
namespace
{
using P = PointMm;
P operator+(P a, P b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
P operator-(P a, P b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
P operator*(P a, double s)
{
    return {a.x * s, a.y * s, a.z * s};
}
P mul(P a, P b)
{
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}
P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
P unit(P p)
{
    double d = std::hypot(p.x, p.y, p.z);
    if (!(d > 1e-6))
        throw std::runtime_error("degenerate bone axis");
    return p * (1 / d);
}
struct Template
{
    std::string key;
    int vertices, faces;
    P origin, span;
    bool shaft;
    const std::array<unsigned short, 3> *points;
};
struct Box
{
    P lo{1e8, 1e8, 1e8}, hi{-1e8, -1e8, -1e8};
    void add(P p)
    {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
};
P point(const AnatomyPart &part, size_t i, double side)
{
    auto &v = part.xyz;
    return {v[i] * 1000. * side, v[i + 1] * 1000., v[i + 2] * 1000.};
}
struct DisplayFit
{
    const Template &t;
    double scale;
    P head;
    P a{}, axis{}, u{}, v{};
    Box box;
    bool ear = false, spine = false;
    double zshift = 0;
    P operator()(P q) const
    {
        P src = t.origin + mul(q, t.span);
        if (ear)
            return head + src * scale;
        if (t.shaft)
            return a + axis * q.z + u * src.x + v * src.y;
        if (spine)
            return {scale * (src.x + .6) * .91, std::lerp(box.lo.y, box.hi.y, q.y), zshift + scale * src.z * .82};
        if (std::string_view(t.key) == "coccyx")
        {
            q.x = 1 - q.x;
            q.z = 1 - q.z;
        }
        return box.lo + mul(q, box.hi - box.lo);
    }
};
} // namespace
std::vector<AnatomyPart> display_anatomy_geometry(const BodyRecipe &recipe)
{
    // Fit in the same template space as the contact meshes, then apply
    // the body proportion map exactly once to all tissues.
    if (recipe.proportions != Proportions{})
    {
        BodyRecipe base = recipe;
        base.proportions = {};
        auto result = display_anatomy_geometry(base);
        detail::ProportionMap map(recipe);
        for (auto &part : result)
            map.apply(part.xyz);
        return result;
    }
    auto parts = anatomy_geometry(recipe);
    std::map<std::string, const AnatomyPart *> refs;
    for (const auto &p : parts)
        if (p.tissue == Tissue::bone)
            refs.emplace(p.name, &p);
    auto rig = evaluate_body(recipe).skeleton;
    auto head = rig.at("head").world_mm;
    const double scale = recipe.dimensions.height_mm / 1750.;
    std::set<std::string> replaced;
    std::vector<AnatomyPart> result;
    const auto &table = detail::display_table();
    for (const auto &bone : table.bones)
    {
        Template t{bone.key,
                   bone.vertices,
                   bone.faces,
                   {bone.origin[0], bone.origin[1], bone.origin[2]},
                   {bone.span[0], bone.span[1], bone.span[2]},
                   bone.shaft,
                   table.triples.data() + bone.offset};
        const auto *cursor = t.points;
        std::string key = t.key;
        bool paired = key.ends_with(".L");
        if (paired)
            key.resize(key.size() - 2);
        for (int sign : {1, -1})
        {
            if (sign < 0 && !paired)
                continue;
            std::string suffix = paired ? (sign == 1 ? ".L" : ".R") : "";
            AnatomyPart m{key + suffix, Tissue::bone, {}, {}};
            DisplayFit fit{t, scale, head, {}, {}, {}, {}, {}};
            fit.ear = key == "malleus" || key == "incus" || key == "stapes";
            auto include = [&](const std::string &name) -> const AnatomyPart & {
                auto &p = *refs.at(name + suffix);
                replaced.insert(p.name);
                for (size_t i = 0; i < p.xyz.size(); i += 3)
                    fit.box.add(point(p, i, sign));
                return p;
            };
            if (!fit.ear)
            {
                auto &p = include(key);
                m.embedded = p.embedded;
                if (key == "scapula")
                    for (auto k : {"scapular_spine", "acromion", "glenoid", "coracoid"})
                        include(k);
                if (key == "humerus")
                    for (auto k : {"humeral_head", "humeral_trochlea", "capitulum"})
                        include(k);
                // The talus proxy spans the entire ankle-to-arch interval.
                // Share that height with the heel and midfoot in the display mesh.
                if (key == "talus" || key == "calcaneus" || key == "navicular" || key == "cuboid")
                {
                    double ankle = point(*refs.at("talus" + suffix), 0, sign).y;
                    double rise = std::max(0., ankle - 92 * scale);
                    if (key == "talus")
                        fit.box.lo.y += .56 * rise;
                    else if (key == "calcaneus")
                        fit.box.hi.y += .64 * rise;
                    else if (key == "navicular")
                    {
                        fit.box.lo.y += .20 * rise;
                        fit.box.hi.y += .43 * rise;
                    }
                    else
                        fit.box.hi.y += .27 * rise;
                }
                if (t.shaft)
                {
                    auto a = point(p, 0, sign), b = point(p, p.xyz.size() - 3, sign);
                    auto axis = unit(b - a);
                    bool toe = key.starts_with("toe_") || key.starts_with("metatarsal_");
                    auto u = unit(cross(axis, toe ? P{0, 1, 0} : P{0, 0, 1}));
                    auto v = cross(axis, u);
                    double girth = scale;
                    if (toe)
                        girth *= .78 * recipe.foot.width;
                    else if (key.starts_with("finger_") || key.starts_with("metacarpal_"))
                        girth *= .81 * recipe.hand.thickness;
                    if (key == "humerus")
                    {
                        a = a - axis * (19 * scale) + u * (10 * scale);
                        b = b + axis * (7 * scale);
                    }
                    fit.a = a;
                    fit.axis = b - a;
                    fit.u = u * girth;
                    fit.v = v * girth;
                }
                if (key.size() > 1 && key[1] >= '0' && key[1] <= '9')
                {
                    // Vertebral bodies and neural arches share a single mesh.
                    // Preserve interlocking processes by sharing one vertical map per region.
                    replaced.insert(key[0] == 'T' ? "spinous" + key.substr(1) : "spinous_" + key);
                    fit.spine = true;
                    auto level = [&](const char *id) { return point(*refs.at(id), 0, 1).y; };
                    double y0, y1, lo, hi;
                    if (key[0] == 'C')
                    {
                        y0 = 1360;
                        y1 = 1481;
                        lo = level("T1");
                        hi = level("C1");
                    }
                    else if (key[0] == 'T')
                    {
                        y0 = 1060;
                        y1 = 1360;
                        lo = level("L1");
                        hi = level("T1");
                    }
                    else
                    {
                        y0 = 907;
                        y1 = 1060;
                        lo = rig.at("hip.L").world_mm.y + 107 * scale;
                        hi = level("L1");
                    }
                    fit.box.lo.y = std::lerp(lo, hi, (t.origin.y - y0) / (y1 - y0));
                    fit.box.hi.y = std::lerp(lo, hi, (t.origin.y + t.span.y - y0) / (y1 - y0));
                    double bodyZ = (fit.box.lo.z + fit.box.hi.z) / 2;
                    fit.zshift = bodyZ - (t.origin.z + .76 * t.span.z) * .82 * scale;
                }
            }
            m.xyz.reserve(3 * t.vertices);
            m.triangles.reserve(t.faces);
            for (int i = 0; i < t.vertices; i++)
            {
                auto q = cursor[i];
                auto p = fit(P{double(q[0]), double(q[1]), double(q[2])} * (1. / 65535));
                for (double d : {sign * p.x, p.y, p.z})
                    m.xyz.push_back(float(d * .001));
            }
            for (int i = 0; i < t.faces; i++)
            {
                auto f = cursor[t.vertices + i];
                m.triangles.push_back({f[0], f[sign > 0 ? 1 : 2], f[sign > 0 ? 2 : 1]});
            }
            result.push_back(std::move(m));
        }
    }
    for (auto &p : parts)
        if (!replaced.contains(p.name))
            result.push_back(std::move(p));
    return result;
}
} // namespace avatelier
