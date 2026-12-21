#include "avatelier/body/character.hpp"
#include "avatelier/body/geometry.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <map>
#include <stdexcept>
using namespace avatelier;
namespace
{
using P = PointMm;
P operator-(P a, P b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
P operator+(P a, P b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
P operator*(P a, double d)
{
    return {a.x * d, a.y * d, a.z * d};
}
double dot(P a, P b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
double sq(P a)
{
    return dot(a, a);
}
P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
using Tri = std::array<P, 3>;
// Segment piercing, vertex-face and edge-edge candidates, including coplanar edges.
double directed(const Tri &a, const Tri &b, double best)
{
    P n = cross(b[1] - b[0], b[2] - b[0]);
    auto inside = [&](P p) {
        for (int i = 0; i < 3; ++i)
            if (dot(cross(b[(i + 1) % 3] - b[i], p - b[i]), n) < -1e-10)
                return false;
        return true;
    };
    for (int i = 0; i < 3; ++i)
    {
        auto p = a[i], u = a[(i + 1) % 3] - p;
        double h = dot(p - b[0], n), dh = dot(u, n);
        if (inside(p))
            best = std::min(best, h * h / sq(n));
        if (dh != 0 && -h / dh >= 0 && -h / dh <= 1 && inside(p + u * (-h / dh)))
            return 0;
        for (int j = 0; j < 3; ++j)
        {
            auto v = b[(j + 1) % 3] - b[j], w = p - b[j];
            double x = dot(u, v), y = dot(u, w), z = dot(v, w), det = sq(cross(u, v));
            best = std::min(best, sq(w - v * std::clamp(z / sq(v), 0., 1.)));
            if (det > 1e-18)
            {
                double s = (x * z - sq(v) * y) / det, t = (sq(u) * z - x * y) / det;
                if (s > 0 && s < 1 && t > 0 && t < 1)
                    best = std::min(best, sq(w + u * s - v * t));
            }
        }
    }
    return best;
}
struct Box
{
    P lo{1e6, 1e6, 1e6}, hi{-1e6, -1e6, -1e6};
    void add(P p)
    {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    double gap(const Box &b) const
    {
        P a = lo - b.hi, c = b.lo - hi;
        return sq({std::max({0., a.x, c.x}), std::max({0., a.y, c.y}), std::max({0., a.z, c.z})});
    }
};
struct Face : Box
{
    Tri p;
};
struct Mesh
{
    std::vector<Face> f;
    std::vector<Box> tree;
    void build(size_t k, size_t l, size_t r)
    {
        auto &box = tree[k];
        for (size_t i = l; i < r; ++i)
        {
            box.add(f[i].lo);
            box.add(f[i].hi);
        }
        if (r - l <= 6)
            return;
        auto d = box.hi - box.lo;
        auto middle = [&](const Face &a) {
            P v = a.lo + a.hi;
            return d.x > d.y && d.x > d.z ? v.x : d.y > d.z ? v.y : v.z;
        };
        size_t m = (l + r) / 2;
        std::nth_element(f.begin() + l, f.begin() + m, f.begin() + r,
                         [&](auto &a, auto &b) { return middle(a) < middle(b); });
        build(k * 2, l, m);
        build(k * 2 + 1, m, r);
    }
    explicit Mesh(const AnatomyPart &part) : f(part.triangles.size()), tree(2 * f.size())
    {
        if (f.empty())
            throw std::runtime_error("missing bone");
        for (size_t i = 0; i < f.size(); ++i)
            for (int j = 0; j < 3; ++j)
            {
                size_t v = 3 * part.triangles[i][j];
                f[i].add(f[i].p[j] = {1000. * part.xyz[v], 1000. * part.xyz[v + 1], 1000. * part.xyz[v + 2]});
            }
        build(1, 0, f.size());
    }
    void visit(const Face &a, size_t k, size_t l, size_t r, double &best, int &hits) const
    {
        if (tree[k].gap(a) > best)
            return;
        if (r - l > 6)
        {
            visit(a, k * 2, l, (l + r) / 2, best, hits);
            visit(a, k * 2 + 1, (l + r) / 2, r, best, hits);
            return;
        }
        for (size_t i = l; i < r; ++i)
            if (f[i].gap(a) <= best)
            {
                double distance = directed(a.p, f[i].p, 1e12);
                distance = directed(f[i].p, a.p, distance);
                if (distance < 1e-12)
                    ++hits;
                best = std::min(best, distance);
            }
    }
};
std::pair<double, int> measure(const Mesh &a, const Mesh &b)
{
    double best = 1e12;
    int hits = 0;
    for (const auto &face : a.f)
        b.visit(face, 1, 0, b.f.size(), best, hits);
    return {std::sqrt(best), hits};
}
} // namespace
int main(int argc, char **argv)
try
{
    bool csv = false;
    int step = 5;
    for (int i = 1; i < argc; ++i)
    {
        std::string option = argv[i];
        if (option == "--csv")
            csv = true;
        else if (option == "--fine")
            step = 1;
        else
            throw std::invalid_argument("leg_fit_tests [--csv] [--fine]");
    }
    if (csv)
        std::cout << "thigh,shin,hip_deg,knee_deg,bone_a,bone_b,gap_mm,intersecting_pairs\n";
    int errors = 0, total = 0;
    for (double thigh : {.85, 1., 1.15})
        for (double shin : {.85, 1., 1.15})
        {
            BodyRecipe r;
            r.legs = {thigh, shin};
            auto check = [&](const std::map<std::string, Mesh> &meshes, const std::string &a, const std::string &b,
                             int angle, double limit) {
                auto [gap, hits] = measure(meshes.at(a), meshes.at(b));
                ++total;
                bool failed = hits || !(gap > .1 && gap < limit);
                if (failed)
                    ++errors;
                if (csv || failed)
                    std::cout << thigh << "," << shin << "," << angle << "," << angle << "," << a << "," << b << ","
                              << gap << "," << hits << "\n";
            };
            auto parts = anatomy_geometry(r);
            std::map<std::string, Mesh> rest;
            for (auto &p : parts)
                if (p.tissue == Tissue::bone)
                    rest.try_emplace(p.name, p);
            // Only the bind surface is posed here. Do not compare a bent
            // limb with the standing skin.
            auto bind = build_character(r);
            AnatomyPart skin{"skin", Tissue::skin, {}, {}};
            for (auto p : bind.positions)
                skin.xyz.insert(skin.xyz.end(), p.begin(), p.end());
            for (auto [a,b,c] : bind.triangles)
                skin.triangles.push_back({unsigned(a), unsigned(b), unsigned(c)});
            rest.try_emplace("skin", skin);
            check(rest, "sacrum", "skin", 0, 100);
            check(rest, "sacrum", "L5", 0, 6);
            check(rest, "sacrum", "coccyx", 0, 6);
            for (auto side : {Side::left, Side::right})
            {
                std::string t = side == Side::left ? ".L" : ".R";
                for (auto name : {"hip_bone", "femur", "tibia", "fibula", "patella"})
                    check(rest, name + t, "skin", 0, 100);
                check(rest, "sacrum", "hip_bone" + t, 0, 6);
                check(rest, "tibia" + t, "talus" + t, 0, 6);
                check(rest, "fibula" + t, "talus" + t, 0, 6);
                for (int angle = 0; angle <= 120; angle += step)
                {
                    auto pose = leg_joint_geometry(r, side, angle, angle);
                    std::map<std::string, Mesh> g;
                    for (auto &p : pose)
                    {
                        if (!angle)
                        {
                            auto found =
                                std::find_if(parts.begin(), parts.end(), [&](auto &q) { return p.name == q.name; });
                            if (found == parts.end() || found->xyz != p.xyz || found->triangles != p.triangles)
                                throw std::runtime_error("pose does not match bind");
                        }
                        g.try_emplace(p.name, p);
                    }
                    check(g, "hip_bone" + t, "femur" + t, angle, 5);
                    check(g, "femur" + t, "tibia" + t, angle, 6);
                    check(g, "femur" + t, "fibula" + t, angle, 30);
                    check(g, "tibia" + t, "fibula" + t, angle, 6);
                    check(g, "femur" + t, "patella" + t, angle, 7);
                    check(g, "tibia" + t, "patella" + t, angle, 60);
                }
            }
        }
    std::cerr << errors << " failures in " << total << " surface pairs\n";
    return errors ? 1 : 0;
}
catch (const std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 1;
}
