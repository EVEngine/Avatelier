#include "field_math.hpp"
#include <stdexcept>
namespace avatelier
{
using namespace field;
namespace
{
struct Box
{
    P lo{1e30, 1e30, 1e30}, hi{-1e30, -1e30, -1e30};
    void grow(P p)
    {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    double lower(P p) const
    {
        P d = p - P{std::clamp(p.x, lo.x, hi.x), std::clamp(p.y, lo.y, hi.y), std::clamp(p.z, lo.z, hi.z)};
        return dot(d, d);
    }
};
P closest(P a, P b, P c, P p)
{
    auto u = b - a, v = c - a, w = p - a;
    auto n = cross(u, v);
    double det = dot(n, n);
    double s = dot(cross(w, v), n), t = dot(cross(u, w), n);
    if (det > 1e-20 && s >= 0 && t >= 0 && s + t <= det)
        return p - n * (dot(w, n) / det);
    auto edge = [&](P x, P y) {
        auto d = y - x;
        return x + d * std::clamp(dot(p - x, d) / std::max(1e-20, dot(d, d)), 0., 1.);
    };
    auto best = edge(a, b);
    for (auto q : {edge(b, c), edge(c, a)})
        if (dot(p - q, p - q) < dot(p - best, p - best))
            best = q;
    return best;
}
struct Tri
{
    P a, b, c;
};
struct Node
{
    Box box;
    int begin, end, left = -1, right = -1;
};
struct Surface
{
    std::vector<Tri> tri;
    std::vector<Node> nodes;
    int build(int begin, int end)
    {
        int id = int(nodes.size());
        Box box;
        for (int i = begin; i < end; ++i)
        {
            auto &f = tri[i];
            box.grow(f.a);
            box.grow(f.b);
            box.grow(f.c);
        }
        nodes.push_back({box, begin, end});
        if (end - begin > 8)
        {
            P size = box.hi - box.lo;
            auto key = [&](const Tri &t) {
                P p = t.a + t.b + t.c;
                return size.x > size.y && size.x > size.z ? p.x : size.y > size.z ? p.y : p.z;
            };
            int mid = (begin + end) / 2;
            std::nth_element(tri.begin() + begin, tri.begin() + mid, tri.begin() + end,
                             [&](auto &a, auto &b) { return key(a) < key(b); });
            nodes[id].left = build(begin, mid);
            nodes[id].right = build(mid, end);
        }
        return id;
    }
    // Odd-even ray in a skew coordinate system avoids axis-aligned loft caps.
    int hits(int idx, P p) const
    {
        auto &n = nodes[idx];
        auto a = n.box.lo - p, b = n.box.hi - p;
        constexpr double x = .137103, y = .073197;
        if (b.z <= 0 || a.x > x * b.z || a.y > y * b.z || b.x < x * std::max(a.z, 0.) || b.y < y * std::max(a.z, 0.))
            return 0;
        if (n.left >= 0)
            return hits(n.left, p) + hits(n.right, p);
        int count = 0;
        for (int i = n.begin; i < n.end; ++i)
        {
            auto &f = tri[i];
            auto u = f.b - f.a, v = f.c - f.a, w = p - f.a;
            P r{x, y, 1};
            auto h = cross(r, v);
            double det = dot(u, h);
            if (std::abs(det) < 1e-15)
                continue;
            double s = dot(w, h) / det;
            if (s < 0 || s > 1)
                continue;
            auto q = cross(w, u);
            double t = dot(r, q) / det;
            count += t >= 0 && s + t <= 1 && dot(v, q) / det > 0;
        }
        return count;
    }
    // Separating axes of two triangles. Along a fixed translation an
    // overlapping projection gives a time interval on every axis.
    static double intersect(Tri a, Tri b, P travel, bool strict)
    {
        P e[]{a.b - a.a, a.c - a.b, a.a - a.c}, f[]{b.b - b.a, b.c - b.b, b.a - b.c};
        double lo = 0, hi = 1;
        auto axis = [&](P n) {
            double n2 = dot(n, n);
            if (n2 < 1e-24)
                return true;
            double d = dot(travel, n), p = dot(a.b - a.a, n), q = dot(a.c - a.a, n);
            double x = dot(b.a - a.a, n), y = dot(b.b - a.a, n), z = dot(b.c - a.a, n);
            double eps = (strict ? 1e-7 : -1e-9) * std::sqrt(n2);
            double l = std::min({x, y, z}) - std::max({0., p, q}) + eps;
            double h = std::max({x, y, z}) - std::min({0., p, q}) - eps;
            if (std::abs(d) < 1e-14 * std::sqrt(n2))
                return l <= 0 && h >= 0;
            if (d < 0)
                std::swap(l, h);
            lo = std::max(lo, l / d);
            hi = std::min(hi, h / d);
            return lo <= hi;
        };
        auto na = cross(e[0], e[1]), nb = cross(f[0], f[1]);
        if (!axis(na) || !axis(nb))
            return 0;
        for (auto u : e)
            for (auto v : f)
                if (!axis(cross(u, v)))
                    return 0;
        if (!strict && dot(cross(na, nb), cross(na, nb)) < 1e-20 * dot(na, na) * dot(nb, nb))
        {
            for (auto u : e)
                if (!axis(cross(na, u)))
                    return 0;
            for (auto v : f)
                if (!axis(cross(nb, v)))
                    return 0;
        }
        return hi;
    }
    double trace(int idx, const Box &box, Tri a, P travel, bool strict) const
    {
        auto &n = nodes[idx];
        auto &b = n.box;
        if (box.hi.x < b.lo.x || box.lo.x > b.hi.x || box.hi.y < b.lo.y || box.lo.y > b.hi.y || box.hi.z < b.lo.z ||
            box.lo.z > b.hi.z)
            return 0;
        if (n.left >= 0)
        {
            double t = trace(n.left, box, a, travel, strict);
            return t == 1 ? t : std::max(t, trace(n.right, box, a, travel, strict));
        }
        double t = 0;
        for (int i = n.begin; i < n.end && t < 1; i++)
            t = std::max(t, intersect(a, tri[i], travel, strict));
        return t;
    }
    void nearest(int idx, P p, double &best, P &q, P &normal) const
    {
        auto &n = nodes[idx];
        if (n.box.lower(p) > best)
            return;
        if (n.left >= 0)
        {
            int a = n.left, b = n.right;
            if (nodes[b].box.lower(p) < nodes[a].box.lower(p))
                std::swap(a, b);
            nearest(a, p, best, q, normal);
            nearest(b, p, best, q, normal);
            return;
        }
        for (int i = n.begin; i < n.end; ++i)
        {
            auto &f = tri[i];
            auto r = closest(f.a, f.b, f.c, p);
            double d = dot(p - r, p - r);
            if (d < best)
            {
                best = d;
                q = r;
                normal = cross(f.b - f.a, f.c - f.a);
            }
        }
    }
};
} // namespace
namespace
{
using Facet = std::array<P, 3>;
struct Path
{
    Facet start, end;
    Box box;
    Path(Facet a, Facet b) : start(a), end(b)
    {
        for (auto v : a)
            box.grow(v);
        for (auto v : b)
            box.grow(v);
    }
    Facet middle() const
    {
        Facet m;
        for (int i = 0; i < 3; ++i)
            m[i] = (start[i] + end[i]) * .5;
        return m;
    }
};
bool apart(Box a, Box b)
{
    return a.lo.x > b.hi.x || b.lo.x > a.hi.x || a.lo.y > b.hi.y || b.lo.y > a.hi.y || a.lo.z > b.hi.z ||
           b.lo.z > a.hi.z;
}
// A fixed separating direction for the convex hulls of both endpoint
// triangles certifies separation throughout the interval, even under shear.
double impact(const Path &a, const Path &b, double t, double dt, double best)
{
    if (t >= best || apart(a.box, b.box))
        return best;
    auto x = a.middle(), y = b.middle();
    auto separates = [&](P n) {
        if (dot(n, n) < 1e-24)
            return false;
        auto bounds = [&](const Path &p) {
            double lo = 1e60, hi = -1e60;
            for (int i = 0; i < 3; ++i)
            {
                double u = dot(p.start[i] - x[0], n), v = dot(p.end[i] - x[0], n);
                lo = std::min({lo, u, v});
                hi = std::max({hi, u, v});
            }
            return std::pair{lo, hi};
        };
        auto [l, h] = bounds(a);
        auto [u, v] = bounds(b);
        return std::max(l - v, u - h) > 1e-9 * len(n);
    };
    P e[] = {x[1] - x[0], x[2] - x[1], x[0] - x[2]}, f[] = {y[1] - y[0], y[2] - y[1], y[0] - y[2]};
    auto n = cross(e[0], e[1]), m = cross(f[0], f[1]);
    if (separates(n) || separates(m))
        return best;
    for (auto u : e)
    {
        if (separates(cross(n, u)))
            return best;
        for (auto v : f)
            if (separates(cross(u, v)))
                return best;
    }
    for (auto v : f)
        if (separates(cross(m, v)))
            return best;
    if (dt <= 1. / 4096)
        return t;
    best = impact({a.start, x}, {b.start, y}, t, dt * .5, best);
    return impact({x, a.end}, {y, b.end}, t + dt * .5, dt * .5, best);
}
} // namespace
double skin_impact(const Character &start, const Character &end, const AnatomyPart &from, const AnatomyPart &to, std::vector<SkinHit> *hits)
{
    if (start.positions.size() != end.positions.size() || start.triangles != end.triangles ||
        from.xyz.size() != to.xyz.size() || from.triangles != to.triangles || from.xyz.size() % 3)
        throw std::invalid_argument("CCD topology mismatch");
    std::vector<Path> obstacles;
    Box bounds;
    for (auto f : from.triangles)
    {
        Facet a, b;
        for (int k = 0; k < 3; ++k)
        {
            if (f[k] >= from.xyz.size() / 3)
                throw std::invalid_argument("CCD muscle index");
            a[k] = read(from, f[k]);
            b[k] = read(to, f[k]);
            bounds.grow(a[k]);
            bounds.grow(b[k]);
        }
        obstacles.emplace_back(a, b);
    }
    double best = 2;
    auto point = [](Vec3 v) { return P{1000. * v[0], 1000. * v[1], 1000. * v[2]}; };
    for (auto f : start.triangles)
    {
        Facet a, b;
        for (int k = 0; k < 3; ++k)
        {
            a[k] = point(start.positions.at(f[k]));
            b[k] = point(end.positions.at(f[k]));
        }
        Path skin(a, b);
        if (apart(skin.box, bounds))
            continue;
        for (auto &part : obstacles)
        {
            double t=impact(skin,part,0,1,hits?2:best);
            if(hits && t<=1){
                // Roll the relative sweep back to the conservative impact bound.
                // Preserve tangential travel when projecting in the layer solver.
                P relative{};
                for(int k=0;k<3;++k)
                    relative=relative+(part.end[k]-part.start[k])-(b[k]-a[k]);
                hits->push_back({f,t,relative*((1-t)/3)});
            }
            best=std::min(best,t);
            if (!hits && best == 0)
                return 0;
        }
    }
    return best;
}
struct TissueField::Data
{
    std::vector<Surface> surfaces;
};
TissueField::TissueField(std::span<const AnatomyPart> parts)
{
    auto d = std::make_shared<Data>();
    for (auto &m : parts)
    {
        if (m.xyz.size() % 3 || m.triangles.empty())
            throw std::invalid_argument("invalid field mesh");
        for (float v : m.xyz)
            if (!std::isfinite(v))
                throw std::invalid_argument("nonfinite coordinate");
        auto &s = d->surfaces.emplace_back();
        for (auto f : m.triangles)
        {
            for (auto i : f)
                if (i >= m.xyz.size() / 3)
                    throw std::out_of_range("field triangle");
            s.tri.push_back({read(m, f[0]), read(m, f[1]), read(m, f[2])});
        }
        s.build(0, int(s.tri.size()));
    }
    data = d;
}
bool TissueField::crosses(P a, P b, P c) const
{
    Box box;
    for (auto v : {a, b, c})
        box.grow(v);
    for (auto &s : data->surfaces)
        if (s.trace(0, box, {a, b, c}, {}, true) > 0)
            return true;
    return false;
}
double TissueField::sweep(P a, P b, P c, P travel) const
{
    Box box;
    for (auto v : {a, b, c})
    {
        box.grow(v);
        box.grow(v + travel);
    }
    double hit = 0;
    for (auto &s : data->surfaces)
        hit = std::max(hit, s.trace(0, box, {a, b, c}, travel, false));
    return hit;
}
FieldSample TissueField::sample(PointMm p, double band) const
{
    if (!(band > 0 && std::isfinite(band) && std::isfinite(dot(p, p))))
        throw std::invalid_argument("invalid field sample");
    FieldSample out{band, {}, -1};
    int i = -1;
    for (auto &s : data->surfaces)
    {
        ++i;
        double lower = s.nodes.front().box.lower(p);
        if (lower > 0 && (out.distance_mm <= 0 || lower >= out.distance_mm * out.distance_mm))
            continue;
        bool inside = lower == 0 && (s.hits(0, p) % 2);
        if (!inside && out.distance_mm <= 0)
            continue;
        double best = inside ? 1e60 : out.distance_mm * out.distance_mm;
        P q{}, normal{};
        s.nearest(0, p, best, q, normal);
        double sd = std::sqrt(best) * (inside ? -1 : 1);
        if (sd < out.distance_mm)
            out = {sd, std::abs(sd) > 1e-9 ? (p - q) * (1 / sd) : unit(normal), i};
    }
    return out;
}
double muscle_volume_mm3(const AnatomyPart &m)
{
    if (m.xyz.empty())
        return 0;
    if (m.xyz.size() % 3)
        throw std::invalid_argument("invalid component");
    for (auto t : m.triangles)
        for (auto i : t)
            if (i >= m.xyz.size() / 3)
                throw std::out_of_range("volume index");
    auto origin = read(m, 0);
    double sum = 0;
    for (auto f : m.triangles)
        sum += dot(read(m, f[0]) - origin, cross(read(m, f[1]) - origin, read(m, f[2]) - origin));
    return sum / 6;
}
} // namespace avatelier
