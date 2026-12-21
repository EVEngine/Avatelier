#include "avatelier/body/soft_tissue.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
namespace avatelier
{
namespace
{
using P = TissuePoint;
P operator+(P a, P b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
P operator-(P a, P b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
P operator*(P a, double k)
{
    return {a.x * k, a.y * k, a.z * k};
}
double dot(P a, P b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
double norm(P a)
{
    return std::sqrt(dot(a, a));
}
P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
// Sorted indices keep the diagonal consistent across adjacent prisms.
// Tetrahedra (A,B,C,c), (A,B,c,b), (A,a,b,c). Only a,b,c move.
struct Prism
{
    double volume;
    P da, db, dc;
};
Prism measure(const std::vector<P> &base, const std::vector<P> &x, SoftTissue::Face f)
{
    auto [i, j, k] = f;
    P A = base[i], B = base[j] - A, C = base[k] - A, a = x[i] - A, b = x[j] - A, c = x[k] - A;
    P da = cross(b, c) * (1. / 6), db = cross(B, c) * (1. / 6), dc = cross(B, C) * (1. / 6);
    return {dot(a, da) + dot(b, db) + dot(c, dc), da, db + cross(c, a) * (1. / 6),
            dc + cross(b, B) * (1. / 6) + cross(a, b) * (1. / 6)};
}
} // namespace
SoftTissue::SoftTissue(std::vector<P> inner, std::vector<P> outer, std::vector<Face> mesh, std::vector<int> pinned,
                       double strain)
    : base(std::move(inner)), rest(std::move(outer)), x(rest), v(x.size()), faces(std::move(mesh)), area(x.size()),
      fixed(std::move(pinned)), prestrain(strain)
{
    if (!(strain >= 0 && strain < 1))
        throw std::invalid_argument("invalid skin prestrain");
    if (base.size() != x.size())
        throw std::invalid_argument("layer size mismatch");
    for (int i : fixed)
        if (size_t(i) >= x.size())
            throw std::invalid_argument("pin index");
    for (size_t i = 0; i < x.size(); ++i)
    {
        P n = x[i] - base[i];
        normals.push_back(n * (1 / std::max(1e-9, norm(n))));
    }
    std::map<std::pair<int, int>, int> seen;
    for (auto f : faces)
    {
        std::sort(f.begin(), f.end());
        if (f[0] < 0 || size_t(f[2]) >= x.size())
            throw std::invalid_argument("face index");
        double vol = measure(base, x, f).volume;
        if (std::abs(vol) < 1e-10)
            throw std::invalid_argument("degenerate prism");
        volumes.push_back(vol);
        double share = norm(cross(x[f[1]] - x[f[0]], x[f[2]] - x[f[0]])) / 6;
        for (int i : f)
            area[i] += share;
        for (int n = 0; n < 3; n++)
        {
            auto [i, j] = std::minmax(f[n], f[(n + 1) % 3]);
            int k = f[(n + 2) % 3];
            auto [it, added] = seen.emplace(std::pair{i, j}, k);
            if (!added)
                hinges.push_back({i, j, k, it->second});
            else
                edges.push_back({i, j, norm(x[i] - x[j])});
        }
    }
}
void SoftTissue::step(double dt, std::span<const TissueCapsule> obstacles, std::span<const TissuePair> pairs)
{
    if (!(dt > 0 && dt <= 1. / 30))
        throw std::invalid_argument("use small positive substeps");
    for (auto p : pairs)
        if (size_t(p.a) >= x.size() || size_t(p.b) >= x.size() || p.a == p.b ||
            !(std::abs(norm(p.normal) - 1) <= 1e-6 && std::abs(norm(p.normalB) - 1) <= 1e-6))
            throw std::invalid_argument("contact pair");
    // The unloaded bind state is an exact equilibrium. Avoid accumulating
    // roundoff from prestress cancellation at vertices on the midline.
    if (obstacles.empty() && pairs.empty())
    {
        bool atRest = true;
        for (size_t i = 0; i < x.size(); ++i)
            if (x[i].x != rest[i].x || x[i].y != rest[i].y || x[i].z != rest[i].z ||
                v[i].x != 0 || v[i].y != 0 || v[i].z != 0)
            {
                atRest = false;
                break;
            }
        if (atRest)
            return;
    }
    // Normalize the surrounding band by area so refinement does not amplify lift.
    std::vector<double> lift(x.size()), weight(x.size()), reaction(x.size());
    for (auto s : obstacles)
    {
        if (!(s.radius > 0 && s.friction >= 0 && s.bulge >= 0))
            throw std::invalid_argument("capsule");
        if (!s.bulge)
            continue;
        P axis = s.b - s.a;
        double lost = 0, band = 0;
        for (size_t i = 0; i < x.size(); i++)
        {
            P r =
                rest[i] - s.a - axis * std::clamp(dot(rest[i] - s.a, axis) / std::max(1e-16, dot(axis, axis)), 0., 1.);
            double gap = norm(r) - s.radius;
            lost += area[i] * std::max(0., -gap);
            double t = std::max(0., gap) / (.76 * s.radius);
            weight[i] = t * t * std::exp(-1.5 * t * t);
            band += area[i] * weight[i];
        }
        if (band > 1e-8)
            for (size_t i = 0; i < x.size(); i++)
                lift[i] += (.40 * s.radius) * std::tanh(s.bulge * lost * weight[i] / (band * .40 * s.radius));
    }
    auto previous = x;
    double inv = 1 / (dt * dt), anchor = .002 * inv, stretch = .000025 * inv, volume = .000004 * inv;
    std::vector<P> pull(x.size()), bend(hinges.size());
    std::vector<P> membrane(prestrain > 0 ? edges.size() : 0);
    std::vector<double> tension(edges.size()), pressure(faces.size());
    for (size_t i = 0; i < x.size(); i++)
        x[i] = x[i] + v[i] * (dt * std::exp(-19 * dt));
    for (int pass = 0; pass < 10; pass++)
    {
        for (size_t i = 0; i < x.size(); i++)
        {
            P d = (rest[i] - x[i] - pull[i] * anchor) * (1 / (1 + anchor));
            pull[i] = pull[i] + d;
            x[i] = x[i] + d;
        }
        for (size_t n = 0; n < edges.size(); n++)
        {
            size_t e = pass % 2 ? edges.size() - 1 - n : n;
            auto [i, j, l] = edges[e];
            P r = x[i] - x[j];
            if (prestrain > 0)
            {
                // Tension-only membrane, balanced by the traction at bind pose.
                // Solve alpha * lambda = bindForce - max(length-natural,0) * direction
                // for both endpoints together. Below natural length the fiber goes slack.
                P bindForce = (rest[i] - rest[j]) * prestrain;
                P rhs = r * stretch - membrane[e] * (2 * stretch) + bindForce * 2;
                double natural = l * (1 - prestrain), magnitude = norm(rhs);
                P next = rhs * (1 / stretch);
                if (magnitude > stretch * natural)
                    next = rhs * ((1 + 2 * natural / magnitude) / (stretch + 2));
                P d = (next - r) * .5;
                membrane[e] = membrane[e] + d;
                x[i] = x[i] + d;
                x[j] = x[j] - d;
                continue;
            }
            double len = norm(r);
            if (len < 1e-10)
                continue;
            double dl = (l - len - stretch * tension[e]) / (2 + stretch);
            tension[e] += dl;
            P d = r * (dl / len);
            x[i] = x[i] + d;
            x[j] = x[j] - d;
        }
        // Penalize changes in the midpoint offset across each shared edge in the local frame.
        double compliance = .00035 * inv;
        for (size_t n = 0; n < hinges.size(); n++)
        {
            size_t e = pass % 2 ? hinges.size() - 1 - n : n;
            auto [i, j, k, l] = hinges[e];
            auto offset = [&](const auto &q) { return q[i] + q[j] - q[k] - q[l]; };
            P d = (offset(rest) - offset(x) - bend[e] * compliance) * (1 / (4 + compliance));
            bend[e] = bend[e] + d;
            x[i] = x[i] + d;
            x[j] = x[j] + d;
            x[k] = x[k] - d;
            x[l] = x[l] - d;
        }
        for (size_t n = 0; n < faces.size(); n++)
        {
            size_t e = pass % 2 ? faces.size() - 1 - n : n;
            auto f = faces[e];
            std::sort(f.begin(), f.end());
            auto [i, j, k] = f;
            auto [vol, a, b, c] = measure(base, x, f);
            double dl = (volumes[e] - vol - volume * pressure[e]) / (dot(a, a) + dot(b, b) + dot(c, c) + volume);
            pressure[e] += dl;
            x[i] = x[i] + a * dl;
            x[j] = x[j] + b * dl;
            x[k] = x[k] + c * dl;
        }
        // Compliant normal targets allow lateral relaxation.
        for (size_t i = 0; i < x.size(); i++)
            if (lift[i] > 1e-6)
            {
                double alpha = .000016 * inv;
                double dl = (lift[i] - dot(x[i] - rest[i], normals[i]) - alpha * reaction[i]) / (1 + alpha);
                dl = std::max(-reaction[i], dl);
                reaction[i] += dl;
                x[i] = x[i] + normals[i] * dl;
            }
        // Hard unilateral constraints, projected last.
        for (auto s : obstacles)
        {
            P axis = s.b - s.a;
            for (size_t index = 0; index < x.size(); index++)
            {
                P &q = x[index];
                P r = q - s.a - axis * std::clamp(dot(q - s.a, axis) / std::max(1e-16, dot(axis, axis)), 0., 1.);
                double l = norm(r);
                if (l < s.radius && l > 1e-10 && s.friction > 0)
                {
                    P n = r * (1 / l);
                    P slip = s.motion - (q - previous[index]);
                    P tangent = slip - n * dot(n, slip);
                    q = q + tangent * std::min(1., s.friction * (s.radius - l) / std::max(1e-12, norm(tangent)));
                }
                if (l < s.radius)
                    q = q + (l > 1e-10 ? r * (s.radius / l - 1) : P{0, -s.radius, 0});
            }
        }
        for (auto [i, j, normal, gap, normalB] : pairs)
        {
            double depth = gap + dot(x[j], normalB) - dot(x[i], normal);
            if (depth > 0)
            {
                x[i] = x[i] + normal * (depth * .5);
                x[j] = x[j] - normalB * (depth * .5);
            }
        }
        for (int i : fixed)
            x[i] = rest[i];
    }
    for (size_t i = 0; i < x.size(); i++)
        v[i] = (x[i] - previous[i]) * (1 / dt);
}
} // namespace avatelier
