#pragma once
#include "avatelier/body/character.hpp"
#include "avatelier/garment/garment.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace avatelier::detail
{
// Nearest surface queries on the exact bind mesh. Interpolated normals give
// a local sign, not a global inside test for self-intersecting characters.
class BodySurface
{
    using P = Garment::Point;
    struct Box
    {
        P lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
        int begin, end, left = -1, right = -1;
    };
    const Character &body;
    std::vector<Box> boxes;
    std::vector<int> ids;
    std::vector<P> points;
    static P add(P a, P b, double w = 1)
    {
        for (int k = 0; k < 3; ++k)
            a[k] += w * b[k];
        return a;
    }
    static double dot(P a, P b)
    {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }
    int build(int l, int r)
    {
        Box b;
        b.begin = l;
        b.end = r;
        for (int j = l; j < r; ++j)
            for (auto i : body.triangles[ids[j]])
                for (int k = 0; k < 3; ++k)
                {
                    b.lo[k] = std::min(b.lo[k], points[i][k]);
                    b.hi[k] = std::max(b.hi[k], points[i][k]);
                }
        int id = int(boxes.size());
        boxes.push_back(b);
        if (r - l > 8)
        {
            auto span = add(b.hi, b.lo, -1);
            int axis = int(std::max_element(span.begin(), span.end()) - span.begin());
            int m = (l + r) / 2;
            auto center = [&](int t) {
                auto f = body.triangles[t];
                return points[f[0]][axis] + points[f[1]][axis] + points[f[2]][axis];
            };
            std::nth_element(ids.begin() + l, ids.begin() + m, ids.begin() + r,
                             [&](int a, int b) { return center(a) < center(b); });
            int left = build(l, m), right = build(m, r);
            boxes[id].left = left;
            boxes[id].right = right;
        }
        return id;
    }
    double bound(int i, P p) const
    {
        auto &b = boxes[i];
        double sum = 0;
        for (int k = 0; k < 3; ++k)
        {
            double d = p[k] - std::clamp(p[k], b.lo[k], b.hi[k]);
            sum += d * d;
        }
        return sum;
    }
    struct Hit
    {
        double squared = 1e30;
        P delta{}, normal{}, motion{};
    };
    void visit(int i, P p, Hit &hit) const
    {
        auto &box = boxes[i];
        if (box.left >= 0)
        {
            int a = box.left, b = box.right;
            if (bound(a, p) > bound(b, p))
                std::swap(a, b);
            if (bound(a, p) < hit.squared)
                visit(a, p, hit);
            if (bound(b, p) < hit.squared)
                visit(b, p, hit);
            return;
        }
        for (int j = box.begin; j < box.end; ++j)
        {
            auto f = body.triangles[ids[j]];
            auto consider = [&](double u, double v) {
                double w[3] = {1 - u - v, u, v};
                P d = p;
                for (int k = 0; k < 3; ++k)
                    d = add(d, points[f[k]], -w[k]);
                double sq = dot(d, d);
                if (sq >= hit.squared)
                    return;
                P n{};
                for (int k = 0; k < 3; ++k)
                    for (int t = 0; t < 3; ++t)
                        n[t] += w[k] * body.normals[f[k]][t];
                hit = {sq, d, n};
                if (!movement.empty())
                    for (int k = 0; k < 3; ++k)
                        hit.motion = add(hit.motion, movement[f[k]], w[k]);
            };
            auto a = points[f[0]], ab = add(points[f[1]], a, -1), ac = add(points[f[2]], a, -1), ap = add(p, a, -1);
            double x = dot(ab, ab), y = dot(ac, ac), z = dot(ab, ac), b = dot(ab, ap), c = dot(ac, ap),
                   det = x * y - z * z;
            double u = (b * y - c * z) / det, v = (c * x - b * z) / det;
            if (det > 0 && u >= 0 && v >= 0 && u + v <= 1)
                consider(u, v);
            else
            {
                consider(std::clamp(b / x, 0., 1.), 0);
                consider(0, std::clamp(c / y, 0., 1.));
                double t = std::clamp((c - b + x - z) / (x + y - 2 * z), 0., 1.);
                consider(1 - t, t);
            }
        }
    }

  public:
    explicit BodySurface(const Character &m) : body(m), ids(m.triangles.size())
    {
        for (auto p : m.positions)
            points.push_back({1000. * p[0], 1000. * p[1], 1000. * p[2]});
        std::iota(ids.begin(), ids.end(), 0);
        build(0, int(ids.size()));
    }
    std::vector<P> movement;
    void refit()
    {
        movement.resize(points.size());
        for (size_t i = 0; i < points.size(); ++i)
            for (int k = 0; k < 3; ++k)
            {
                double value = 1000. * body.positions[i][k];
                movement[i][k] = value - points[i][k];
                points[i][k] = value;
            }
        for (auto it = boxes.rbegin(); it != boxes.rend(); ++it)
        {
            auto &b = *it;
            if (b.left >= 0)
            {
                for (int k = 0; k < 3; ++k)
                {
                    b.lo[k] = std::min(boxes[b.left].lo[k], boxes[b.right].lo[k]);
                    b.hi[k] = std::max(boxes[b.left].hi[k], boxes[b.right].hi[k]);
                }
            }
            else
            {
                b.lo = b.hi = points[body.triangles[ids[b.begin]][0]];
                for (int j = b.begin; j < b.end; ++j)
                    for (auto id : body.triangles[ids[j]])
                        for (int k = 0; k < 3; ++k)
                        {
                            b.lo[k] = std::min(b.lo[k], points[id][k]);
                            b.hi[k] = std::max(b.hi[k], points[id][k]);
                        }
            }
        }
    }
    // Cast down along Y, restricting hits to the shoulder girdle.
    double shoulder(const P &p, int line) const
    {
        double top = body.skeleton.at("neck").world_mm.y;
        double bottom = body.skeleton.at("upper_chest").world_mm.y;
        double best = -1;
        for (auto f : body.triangles)
        {
            auto a = points[f[0]], b = add(points[f[1]], a, -1), c = add(points[f[2]], a, -1), r = add(p, a, -1);
            double det = b[0] * c[2] - b[2] * c[0];
            if (std::abs(det) < 1e-10)
                continue;
            double u = (r[0] * c[2] - r[2] * c[0]) / det, v = (b[0] * r[2] - b[2] * r[0]) / det;
            if (u >= -1e-8 && v >= -1e-8 && u + v <= 1 + 1e-8)
            {
                double y = a[1] + b[1] * u + c[1] * v;
                if (y >= bottom && y <= top + 10)
                    best = std::max(best, y);
            }
        }
        if (best < 0)
            throw PatternError(line, "support misses shoulder surface");
        return best;
    }
    double project(P &p, double gap, bool movable, P *normal = nullptr, P *motion = nullptr) const
    {
        Hit h;
        visit(0, p, h);
        if (motion)
            *motion = h.motion;
        double d = std::sqrt(h.squared) * (dot(h.normal, h.delta) < 0 ? -1 : 1);
        if (normal)
        {
            double l = std::sqrt(dot(h.normal, h.normal));
            *normal = l > 1e-9 ? add({}, h.normal, 1 / l) : P{};
        }
        if (movable && d < gap)
        {
            auto n = h.normal;
            double len = std::sqrt(dot(n, n));
            if (len > 1e-8)
                p = add(add(p, h.delta, -1), n, gap / len);
        }
        return d;
    }
};
} // namespace avatelier::detail
