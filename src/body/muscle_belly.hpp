#pragma once
#include "field_math.hpp"

namespace avatelier::field
{
// Cross sections follow the material coordinates, not world axes. The area
// vector is translation invariant and also works for the two faces of a sheet.
struct BellySection
{
    std::vector<int> loop;
    P center(const std::vector<P> &x) const
    {
        P sum{};
        for (int i : loop)
            sum = sum + x[i];
        return sum * (1. / loop.size());
    }
    P area(const std::vector<P> &x, P origin) const
    {
        P sum{};
        int prev = loop.back();
        for (int i : loop)
        {
            sum = sum + cross(x[prev] - origin, x[i] - origin);
            prev = i;
        }
        return sum * .5;
    }
};
struct Belly
{
    std::vector<BellySection> rows;
    std::vector<double> spacing, areas;
    Belly(const std::vector<int> &ids, int width, const std::vector<P> &rest)
    {
        const int n = int(ids.size());
        if (width)
        {
            for (int i = 0; i < n / 2; i += width)
            {
                auto &ring = rows.emplace_back().loop;
                for (int j = 0; j < width; j++)
                    ring.push_back(ids[i + j]);
                for (int j = width - 1; j >= 0; j--)
                    ring.push_back(ids[i + n / 2 + j]);
            }
        }
        else
        {
            for (int i = 1; i + 24 <= n - 1; i += 24)
                rows.emplace_back().loop.assign(ids.begin() + i, ids.begin() + i + 24);
        }
        for (size_t r = 0; r < rows.size(); ++r)
        {
            auto c = rows[r].center(rest);
            areas.push_back(len(rows[r].area(rest, c)));
            if (r)
                spacing.push_back(len(c - rows[r - 1].center(rest)));
        }
    }
    // A * length is approximately constant. Smooth across neighbouring
    // sections and taper near attachments. Apply only transverse impulses.
    void relax(std::vector<P> &x, const std::vector<bool> &fixed, double stiffness) const
    {
        if (rows.size() < 3)
            return;
        std::vector<P> centers;
        for (auto &row : rows)
            centers.push_back(row.center(x));
        for (size_t i = 1; i + 1 < rows.size(); i++)
        {
            auto c = centers[i];
            auto normal = rows[i].area(x, c);
            double current = len(normal);
            double length = len(c - centers[i - 1]) + len(centers[i + 1] - c);
            if (current < 1e-8 || length < 1e-8)
                continue;
            double compression = std::clamp((spacing[i - 1] + spacing[i]) / length, .75, 1.55);
            double target = areas[i] * compression;
            double taper = std::min(1., .5 * std::min(i, rows.size() - 1 - i));
            double gain = std::clamp(std::sqrt(target / current) - 1, -.20, .20) * stiffness * taper;
            normal = normal * (1 / current);
            for (int j : rows[i].loop)
                if (!fixed[j])
                {
                    auto offset = x[j] - c;
                    x[j] = x[j] + (offset - normal * dot(normal, offset)) * gain;
                }
        }
    }
};

// Limited-memory quasi-Newton minimization. Restart the history whenever
// a new contact plane or determinant margin is introduced.
using Nodes = std::vector<P>;
template <class Energy> void minimize(Nodes &x, Energy energy)
{
    auto inner = [](const Nodes &a, const Nodes &b) {
        double total = 0;
        for (size_t i = 0; i < a.size(); i++)
            total += dot(a[i], b[i]);
        return total;
    };
    auto axpy = [](Nodes &a, const Nodes &b, double alpha) {
        for (size_t i = 0; i < a.size(); i++)
            a[i] = a[i] + b[i] * alpha;
    };
    struct Update
    {
        Nodes dx, dg;
        double rho, alpha;
    };
    std::vector<Update> history;
    Nodes g(x.size()), next(x.size()), trial;
    double value = energy(x, g), step = .15;
    for (int iter = 0; iter < 150 && value > 1e-12; iter++)
    {
        auto v = g;
        for (auto it = history.rbegin(); it != history.rend(); ++it)
        {
            it->alpha = it->rho * inner(it->dx, v);
            axpy(v, it->dg, -it->alpha);
        }
        for (auto &p : v)
            p = p * step;
        for (auto &h : history)
            axpy(v, h.dx, h.alpha - h.rho * inner(h.dg, v));
        double slope = inner(g, v);
        if (!(slope > 1e-20))
            break;
        double t = 1, loss = 0;
        for (;;)
        {
            trial = x;
            axpy(trial, v, -t);
            loss = energy(trial, next);
            if (loss <= value - .0001 * t * slope)
                break;
            if ((t *= .5) < 1e-8)
                return;
        }
        Nodes dx = trial, dg = next;
        axpy(dx, x, -1);
        axpy(dg, g, -1);
        double curvature = inner(dx, dg);
        if (curvature > 1e-16)
        {
            if (history.size() == 7)
                history.erase(history.begin());
            step = curvature / inner(dg, dg);
            history.push_back({std::move(dx), std::move(dg), 1 / curvature, 0});
        }
        value = loss;
        x.swap(trial);
        g.swap(next);
    }
}

// Refresh the local bone planes between batches. Each batch jointly
// minimizes signed-volume deficits, excessive strain and contact violations.
template <class Cells, class Edges, class Volume>
void settle(const Cells &cells, size_t probes, std::vector<P> &x, const std::vector<bool> &fixed, double scale,
            const Edges &edges, const std::vector<std::array<int, 3>> &faces, size_t surface, const TissueField &bones,
            Volume conserve, std::vector<bool> &touching, bool rebuilt = false, bool coupled = false, bool layered = false)
{
    struct Plane
    {
        std::array<int, 3> ids;
        int n, free;
        P normal;
        double offset;
    };
    std::vector<Plane> planes;
    const int batches = rebuilt ? 32 : 16;
    for (int batch = 0; batch < batches; batch++)
    {
        // If edge targets and a positive determinant compete, relax strain limits
        // and prioritize real cells over overlapping surface probes in the last passes. Never release a pin.
        bool rescue = rebuilt && batch >= 16;
        bool strict = rebuilt && batch >= 22;
        planes.clear();
        bool hit = false;
        auto add = [&](std::array<int, 3> ids, int n) {
            int free = 0;
            P sum{};
            for (int j = 0; j < n; j++)
            {
                sum = sum + x[ids[j]];
                free += !fixed[ids[j]];
            }
            if (!free)
                return;
            auto sample = bones.sample(sum * (1. / n), .4 * scale);
            if (sample.component < 0)
                return;
            hit |= sample.distance_mm < 0;
            planes.push_back(
                {ids, n, free, sample.normal, dot(sum, sample.normal) + n * (.035 * scale - sample.distance_mm)});
        };
        for (int i = 0; i < int(surface); i++)
            add({i, 0, 0}, 1);
        for (auto &e : edges)
            add({e.a, e.b, 0}, 2);
        for (auto f : faces)
            add(f, 3);
        bool ok = true;
        for (auto &cell : cells)
        {
            auto [a, b, c, d] = cell.id;
            if (dot(x[a] - x[d], cross(x[b] - x[d], x[c] - x[d])) / cell.rest < .001)
            {
                ok = false;
                break;
            }
        }
        if (ok && !hit && batch > 0)
            return;
        std::vector<double> weight;
        for (auto &cell : cells)
        {
            auto [a, b, c, d] = cell.id;
            auto A = x[a] - x[d], B = x[b] - x[d], C = x[c] - x[d];
            auto u = cross(B, C), v = cross(C, A), w = cross(A, B);
            double norm = std::max(1e-12, dot(u, u) + dot(v, v) + dot(w, w) + dot(u + v + w, u + v + w));
            double conditioning = scale * scale * norm / (cell.rest * cell.rest);
            double factor = std::clamp(std::sqrt(conditioning), .5, 20.);
            if (batch >= 10)
                factor = std::clamp(conditioning, 1., 1000.);
            if (batch >= 10 && weight.size() < probes)
                factor *= strict ? .25 : rescue ? 1. : 5.;
            weight.push_back(factor * (strict ? 30. : 1.) / norm);
        }
        auto energy = [&](const Nodes &y, Nodes &grad) {
            std::fill(grad.begin(), grad.end(), P{});
            double value = 0;
            for (size_t j = 0; j < cells.size(); j++)
            {
                auto &cell = cells[j];
                auto [a, b, c, d] = cell.id;
                auto A = y[a] - y[d], B = y[b] - y[d], C = y[c] - y[d];
                P u = cross(B, C);
                // The overlapping surface probes can conflict with the actual
                // tetrahedra in thin regions. Give the latter a positive margin.
                double margin = batch < 6 ? .075 : batch < 10 ? .022 : j < probes ? .008 : .004;
                if (rescue)
                    margin = j < probes ? .001 : .012;
                if (strict)
                    margin = j < probes ? .002 : .009;
                double delta = dot(A, u) - margin * cell.rest;
                if (delta * cell.rest >= 0)
                    continue;
                value += delta * delta * weight[j];
                double factor = delta * weight[j];
                auto v = cross(C, A), w = cross(A, B);
                grad[a] = grad[a] + u * factor;
                grad[b] = grad[b] + v * factor;
                grad[c] = grad[c] + w * factor;
                grad[d] = grad[d] - (u + v + w) * factor;
            }
            for (auto e : edges)
            {
                auto diff = y[e.b] - y[e.a];
                double l = len(diff);
                if (l < 1e-10)
                    continue;
                double delta = std::min(0., l - (strict    ? .61
                                                 : rebuilt ? (batch < 10 ? .69
                                                              : rescue   ? .62
                                                                         : .645)
                                                           : (batch < 6    ? .605
                                                              : batch < 10 ? .585
                                                                           : .57)) *
                                                    e.length);
                const bool anchor = fixed[e.a] != fixed[e.b];
                // Grade the tensile limit across the attachment transition.
                if (layered && (anchor || (e.fiber > 0 && e.blend > 0)))
                {
                    double limit = anchor ? 1.22 : 1.40 - .15*e.blend;
                    delta += std::max(0., l - limit*e.length);
                }
                else if (anchor)
                    delta += std::max(0., l - (coupled ? 1.28 : rescue ? 1.42 : 1.415) * e.length);
                if (!delta)
                    continue;
                value += delta * delta;
                grad[e.b] = grad[e.b] + diff * (delta / l);
                grad[e.a] = grad[e.a] - diff * (delta / l);
            }
            for (auto &plane : planes)
            {
                double gap = plane.offset;
                for (int k = 0; k < plane.n; k++)
                    gap -= dot(y[plane.ids[k]], plane.normal);
                if (gap <= 0)
                    continue;
                value += gap * gap / plane.free;
                for (int k = 0; k < plane.n; k++)
                {
                    int i = plane.ids[k];
                    grad[i] = grad[i] - plane.normal * (gap / plane.free);
                }
            }
            for (size_t i = 0; i < fixed.size(); i++)
                if (fixed[i])
                    grad[i] = {};
            return .5 * value;
        };
        minimize(x, energy);
        for (auto &plane : planes)
            for (int k = 0; k < plane.n; k++)
                touching[plane.ids[k]] = true;
        for (int i = 0; i < 4; i++)
            conserve();
        // The exact field may switch components at a bone seam. Recheck
        // on the last batch and displace only free barycentric samples.
        if (batch + 1 == batches)
            for (int sweep = 0; sweep < 8; sweep++)
            {
                bool moved = false;
                auto project = [&](std::array<int, 3> ids, int n) {
                    P sum{};
                    int free = 0;
                    for (int k = 0; k < n; k++)
                    {
                        sum = sum + x[ids[k]];
                        free += !fixed[ids[k]];
                    }
                    if (!free)
                        return;
                    auto sample = bones.sample(sum * (1. / n), .01 * scale);
                    if (sample.component < 0 || sample.distance_mm >= 0)
                        return;
                    moved = true;
                    for (int k = 0; k < n; k++)
                    {
                        int i = ids[k];
                        if (!fixed[i])
                        {
                            touching[i] = true;
                            x[i] = x[i] + sample.normal * ((.015 * scale - sample.distance_mm) * n / free);
                        }
                    }
                };
                for (auto e : edges)
                    project({e.a, e.b, 0}, 2);
                for (auto f : faces)
                    project(f, 3);
                for (int i = 0; i < int(surface); i++)
                    project({i, 0, 0}, 1);
                if (!moved)
                    break;
                conserve();
            }
    }
}
} // namespace avatelier::field
