#pragma once
#include "muscle_belly.hpp"
#include <stdexcept>
namespace avatelier::field
{
// One welded, two-layer volume per shoulder. The fast sheet pass supplies
// an initial pose; each layer now has independent degrees of freedom.
struct TrapeziusSolid
{
    struct Cell
    {
        std::array<size_t, 4> v;
        double rest;
        size_t band;
    };
    struct Plane
    {
        std::array<size_t, 3> v;
        std::array<double, 3> weight;
        P normal;
        double offset;
    };
    size_t stride, count;
    Nodes bind, x, goal;
    std::vector<Cell> cells;
    std::vector<Plane> planes;
    std::vector<bool> pinned;
    TrapeziusSolid(size_t width, size_t n) : stride(width), count(n), bind(2 * n), x(2 * n), pinned(2 * n)
    {
    }
    void cell(std::array<size_t, 4> v)
    {
        auto [a, b, c, d] = v;
        double volume = dot(bind[b] - bind[a], cross(bind[c] - bind[a], bind[d] - bind[a]));
        if (std::abs(volume) < 1e-10)
            throw std::runtime_error("degenerate trapezius cell");
        size_t column = std::min({a % stride, b % stride, c % stride, d % stride});
        cells.push_back({v, volume, column / ((stride - 1) / 3)});
    }
    void relax(double scale, double activity)
    {
        double inv = 1 / (scale * scale);
        std::array<double, 3> reference{};
        for (auto &cell : cells)
            reference[cell.band] += std::abs(cell.rest);
        auto energy = [&](const Nodes &p, Nodes &g) {
            std::fill(g.begin(), g.end(), P{});
            double loss = 0;
            // Weight the band average by physical volume, so larger cells
            // cannot all drift together while most small cells stay fitted.
            std::array<double, 3> residual{};
            for (auto &cell : cells)
            {
                auto [a, b, c, d] = cell.v;
                double det = dot(p[b] - p[a], cross(p[c] - p[a], p[d] - p[a]));
                residual[cell.band] += (det - cell.rest) * std::copysign(1., cell.rest);
            }
            double bandWeight = double(cells.size()) * 3.;
            for (size_t band = 0; band < 3; ++band)
            {
                residual[band] /= reference[band];
                loss += bandWeight * residual[band] * residual[band];
            }
            for (auto &cell : cells)
            {
                auto [a, b, c, d] = cell.v;
                auto B = p[b] - p[a], C = p[c] - p[a], D = p[d] - p[a];
                auto u = cross(C, D), v = cross(D, B), w = cross(B, C);
                double J = dot(B, u) / cell.rest;
                // Normalize by the material volume, not the posed volume.
                double collapse = std::min(0., J - .38);
                loss += (J - 1) * (J - 1) + 250 * collapse * collapse;
                double f = (J - 1 + 250 * collapse) / cell.rest;
                f += bandWeight * residual[cell.band] * std::copysign(1., cell.rest) / reference[cell.band];
                g[a] = g[a] - (u + v + w) * f;
                g[b] = g[b] + u * f;
                g[c] = g[c] + v * f;
                g[d] = g[d] + w * f;
            }
            for (size_t i = 0; i < p.size(); ++i)
            {
                auto delta = p[i] - goal[i];
                loss += (.025 / activity) * inv * dot(delta, delta);
                g[i] = g[i] + delta * ((.025 / activity) * inv);
                if (i < count)
                {
                    auto shear = delta - (p[i + count] - goal[i + count]);
                    loss += .012 * inv * dot(shear, shear);
                    g[i] = g[i] + shear * (.012 * inv);
                    g[i + count] = g[i + count] - shear * (.012 * inv);
                }
                auto bend = [&](size_t step) {
                    double l = len(bind[i] - bind[i - step]), r = len(bind[i] - bind[i + step]);
                    double t = l / std::max(l + r, 1e-8);
                    P q = p[i - step] * (1 - t) + p[i + step] * t - p[i];
                    double stiffness = .045 * inv * activity;
                    loss += stiffness * dot(q, q);
                    g[i - step] = g[i - step] + q * (stiffness * (1 - t));
                    g[i + step] = g[i + step] + q * (stiffness * t);
                    g[i] = g[i] - q * stiffness;
                };
                if (i % stride && i % stride + 1 < stride)
                    bend(1);
                if (i % count >= stride && i % count + stride < count)
                    bend(stride);
            }
            for (auto &h : planes)
            {
                P q{};
                for (int k = 0; k < 3; ++k)
                    q = q + p[h.v[k]] * h.weight[k];
                double gap = h.offset - dot(q, h.normal);
                if (gap <= 0)
                    continue;
                loss += 5 * inv * gap * gap;
                for (int k = 0; k < 3; ++k)
                    g[h.v[k]] = g[h.v[k]] - h.normal * (5 * inv * gap * h.weight[k]);
            }
            for (size_t i = 0; i < p.size(); ++i)
                if (pinned[i])
                    g[i] = {};
            return loss * .5;
        };
        minimize(x, energy);
    }
};
} // namespace avatelier::field
