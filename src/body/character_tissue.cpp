#include "avatelier/body/character_tissue.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
namespace avatelier
{
CharacterPatch contact_patch(const Character &body, TissuePoint center, double radius, int subdivisions)
{
    if (subdivisions < 0 || subdivisions > 4 || radius <= 0)
        throw std::invalid_argument("patch settings");
    CharacterPatch patch;
    std::map<int, int> ids;
    auto point = [&](int i) {
        auto p = body.positions.at(i);
        return TissuePoint{100. * p[0], 100. * p[1], 100. * p[2]};
    };
    for (int t = 0; t < int(body.triangles.size()); ++t)
    {
        auto f = body.triangles[t];
        if (!std::all_of(f.begin(), f.end(), [&](int i) {
                auto p = point(i);
                return body.normals.at(i)[2] > .12 &&
                       std::hypot(p.x - center.x, p.y - center.y, p.z - center.z) < radius;
            }))
            continue;
        SoftTissue::Face face{};
        for (int k = 0; k < 3; k++)
        {
            int i = f[k];
            auto [it, added] = ids.emplace(i, int(ids.size()));
            if (added)
            {
                auto p = point(i);
                auto n = body.normals[i];
                // Include a compliant muscle backing below the fat layer.
                double h = std::clamp(1.25 + .1 * body.fat_mm.at(i), 1.4, 3.);
                patch.originals.push_back(i);
                patch.outer.push_back(p);
                patch.inner.push_back({p.x - h * n[0], p.y - h * n[1], p.z - h * n[2]});
            }
            face[k] = it->second;
        }
        patch.faces.push_back(face);
        patch.sourceFaces.push_back(t);
    }
    if (patch.faces.empty())
        throw std::invalid_argument("empty tissue patch");
    for (int level = 0; level < subdivisions; ++level)
    {
        std::map<std::pair<int, int>, int> mids;
        auto mid = [&](int i, int j) {
            auto [it, added] = mids.emplace(std::minmax(i, j), int(patch.outer.size()));
            if (added)
                for (auto v : {&patch.outer, &patch.inner})
                {
                    auto a = (*v)[i], b = (*v)[j];
                    v->push_back({(a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2});
                }
            return it->second;
        };
        std::vector<SoftTissue::Face> next;
        for (auto [i, j, k] : patch.faces)
        {
            int a = mid(i, j), b = mid(j, k), c = mid(k, i);
            next.insert(next.end(), {{i, a, c}, {a, j, b}, {b, k, c}, {a, b, c}});
        }
        patch.faces.swap(next);
    }
    std::map<std::pair<int, int>, int> use;
    for (auto f : patch.faces)
        for (int i = 0; i < 3; i++)
            ++use[std::minmax(f[i], f[(i + 1) % 3])];
    for (auto [edge, count] : use)
        if (count == 1)
            patch.boundary.push_back(edge.first), patch.boundary.push_back(edge.second);
    return patch;
}
SoftTissue CharacterPatch::solver(double prestrain) const
{
    return SoftTissue(inner, outer, faces, boundary, prestrain);
}
void CharacterPatch::apply(Character &body, const SoftTissue &state) const
{
    if (state.positions().size() != outer.size() || state.triangles() != faces)
        throw std::invalid_argument("patch size");
    for (size_t i = 0; i < originals.size(); i++)
    {
        auto p = state.positions()[i];
        body.positions.at(originals[i]) = {float(.01 * p.x), float(.01 * p.y), float(.01 * p.z)};
    }
    std::vector<Vec3> sums(body.positions.size());
    for (auto f : body.triangles)
    {
        auto a = body.positions[f[0]], b = body.positions[f[1]], c = body.positions[f[2]];
        for (int k = 0; k < 3; k++)
        {
            b[k] -= a[k];
            c[k] -= a[k];
        }
        for (int k = 0; k < 3; k++)
        {
            int u = (k + 1) % 3, v = (k + 2) % 3;
            float n = b[u] * c[v] - b[v] * c[u];
            for (auto i : f)
                sums[i][k] += n;
        }
    }
    for (int i : originals)
    {
        auto n = sums[i];
        float len = std::hypot(n[0], n[1], n[2]);
        if (len > 0)
            body.normals[i] = {n[0] / len, n[1] / len, n[2] / len};
    }
}
CharacterContact::CharacterContact(CharacterPatch region, double prestrain)
    : patch(std::move(region)), tissue(patch.solver(prestrain))
{
}
void CharacterContact::step(Character &body, double dt, std::span<const TissueCapsule> contacts, int substeps)
{
    if (substeps < 1)
        throw std::invalid_argument("invalid substeps");
    std::vector<TissueCapsule> current(contacts.begin(), contacts.end());
    for (int n = 1; n <= substeps; ++n)
    {
        for (size_t i = 0; i < contacts.size(); ++i)
        {
            auto s = contacts[i];
            auto m = s.motion;
            s.motion = {m.x / substeps, m.y / substeps, m.z / substeps};
            double t = 1. - double(n) / substeps;
            for (auto p : {&s.a, &s.b})
            {
                p->x -= t * m.x;
                p->y -= t * m.y;
                p->z -= t * m.z;
            }
            current[i] = s;
        }
        tissue.step(dt / substeps, current);
    }
    patch.apply(body, tissue);
}
} // namespace avatelier
