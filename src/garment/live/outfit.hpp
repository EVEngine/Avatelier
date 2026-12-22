#pragma once
#include "shirt.hpp"
// Combine two independently sewn patterns in the same particle and collision grid.
// Match panels in the original flat fitting pose before moving the jacket outward.
inline void addUnderShirt(Garment &outer, Pieces &pieces, const Garment &inner, const Pieces &innerPieces)
{
    if (!outer.inner_support.empty() || !inner.layer_samples.empty() || !inner.folds.empty() || !inner.darts.empty() ||
        !outer.woven || !inner.woven || outer.fabric.gsm != inner.fabric.gsm ||
        outer.fabric.stretch != inner.fabric.stretch || outer.fabric.shear != inner.fabric.shear ||
        outer.fabric.drag != inner.fabric.drag || outer.fabric.damping != inner.fabric.damping ||
        outer.fabric.friction != inner.fabric.friction)
        throw std::invalid_argument("expected compatible woven panels for the Oxford and blazer fitting");
    int base = int(outer.positions_mm.size()), flat = int(outer.flat_mm.size());
    outer.inner_bend = inner.fabric.bend;
    outer.inner_support.assign(base, -1);
    std::map<std::string, std::set<int>> panels;
    for (const auto &f : inner.faces)
        panels[f.panel].insert(f.vertices.begin(), f.vertices.end());
    std::vector<std::string> names(base);
    for (auto &f : outer.faces)
        for (int i : f.vertices)
            names[i] = f.panel;
    int matches = 0;
    for (int i = 0; i < base; i++)
    {
        auto &p = outer.positions_mm[i];
        double best = 19. * 19.;
        for (int j : panels.at(names[i] == "lining" ? "back" : names[i]))
        {
            auto &q = inner.positions_mm[j];
            double dx = q[0] - p[0], dy = q[1] - p[1], dist = dx * dx + dy * dy;
            if (dist < best)
            {
                best = dist;
                outer.inner_support[i] = base + j;
            }
        }
        matches += outer.inner_support[i] >= 0;
        p[2] += std::copysign(76., p[2]);
    }
    if (matches == 0)
        throw std::invalid_argument("no registered underlayer");
    // Allow extra room around the torso and sleeve circumference.
    // A 5 mm radial separation needs about 31 mm circumference ease.
    // The two 220 mm panels provide 44 mm, including room for folds.
    constexpr double sleeveScale = 1.10;
    std::vector<bool> sleeveCorner(outer.flat_mm.size());
    for (const auto &face : outer.faces)
        if (pieces[face.vertices[0]] == Piece::Sleeve)
            for (int corner : face.corners)
                sleeveCorner[corner] = true;
    for (size_t k = 0; k < outer.flat_mm.size(); ++k)
    {
        auto &p = outer.flat_mm[k];
        p[0] *= 1.045;
        p[1] *= sleeveCorner[k] ? sleeveScale : 1.025;
    }
    for (auto &s : outer.springs)
    {
        auto &a = outer.positions_mm[s.a], &b = outer.positions_mm[s.b];
        double x = a[0] - b[0], y = a[1] - b[1];
        const double scale = pieces[s.a] == Piece::Sleeve ? sleeveScale : 1.025;
        if (x * x + y * y > 0)
            s.length *= std::hypot(1.045 * x, scale * y) / std::hypot(x, y);
    }
    outer.positions_mm.insert(outer.positions_mm.end(), inner.positions_mm.begin(), inner.positions_mm.end());
    outer.flat_mm.insert(outer.flat_mm.end(), inner.flat_mm.begin(), inner.flat_mm.end());
    outer.pinned.insert(outer.pinned.end(), inner.pinned.begin(), inner.pinned.end());
    outer.warp_edges.insert(outer.warp_edges.end(),inner.warp_edges.begin(),inner.warp_edges.end());
    outer.band_edges.insert(outer.band_edges.end(),inner.band_edges.begin(),inner.band_edges.end());
    pieces.insert(pieces.end(), innerPieces.begin(), innerPieces.end());
    for (auto f : inner.faces)
    {
        for (int &v : f.vertices)
            v += base;
        for (int &c : f.corners)
            c += flat;
        f.panel = "shirt_" + f.panel;
        outer.faces.push_back(std::move(f));
    }
    for (auto s : inner.springs)
    {
        s.a += base;
        s.b += base;
        outer.springs.push_back(s);
    }
    for (auto s : inner.seams)
    {
        for (int &v : s.particles)
            v += base;
        for (int &v : s.partners)
            v += base;
        outer.seams.push_back(std::move(s));
    }
}
