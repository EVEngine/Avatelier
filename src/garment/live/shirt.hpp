#pragma once
// Cache shoulder skin weights once. Rotate the same rest geometry each frame.
struct ArmRig
{
    struct Point
    {
        size_t vertex;
        double weight, x, y, angle, side;
    };
    std::vector<Point> arm;
    explicit ArmRig(const Character &body)
    {
        auto &joints = body.skeleton.joints;
        for (auto suffix : {".L", ".R"})
        {
            auto &joint = body.skeleton.at(std::string("shoulder") + suffix);
            auto a = joint.world_mm, b = body.skeleton.at(std::string("elbow") + suffix).world_mm;
            double angle = std::copysign(std::atan2(a.y - b.y, std::abs(b.x - a.x)), a.x);

            int root = int(&joint - joints.data());
            for (size_t i = 0; i < body.positions.size(); i++)
            {
                double w = 0;
                for (int k = 0; k < 4; k++)
                {
                    int id = body.skin[i].joints[k];
                    while (id >= 0 && id != root)
                        id = joints[id].parent;
                    if (id == root)
                        w += body.skin[i].weights[k];
                }
                if (w == 0)
                    continue;
                arm.push_back({i, w, a.x * .001, a.y * .001, angle, std::copysign(1., a.x)});
            }
        }
    }
    void pose(const Character &source, Character &body, double drop) const
    {
        body.positions = source.positions;
        body.normals = source.normals;
        for (const auto &[i, w, x, y, angle, side] : arm)
        {
            double t = w * (angle - side * drop), c = std::cos(t), s = std::sin(t);
            auto rotate = [&](Vec3 &p, double cx, double cy) {
                double dx = p[0] - cx, dy = p[1] - cy;
                p[0] = float(cx + dx * c - dy * s);
                p[1] = float(cy + dx * s + dy * c);
            };
            rotate(body.positions[i], x, y);
            rotate(body.normals[i], 0, 0);
        }
    }
    Character make(const Character &source, double drop) const
    {
        Character body = source;
        pose(source, body, drop);
        return body;
    }
};
enum class Piece
{
    Body,
    Sleeve,
    SplitFront,
    Hood,
    Skirt,
    Pocket,
    Lining
};
using Pieces = std::vector<Piece>;
Garment arrangeShirt(std::string_view source, double shoulder, Pieces &pieces)
{
    auto g = compile_pattern(source, {}, Sewing::Deferred);
    const bool sleeves = g.seams.size() >= 12;
    if (!sleeves && g.seams.size() != 4)
        throw std::runtime_error("unsupported bodice");

    g.clearance_mm = 10;
    g.woven = true;
    std::map<std::string, double> width, height;
    for (auto &f : g.faces)
        for (int c : f.corners)
        {
            auto p = g.flat_mm[c];
            if (p[1] == 0)
                width[f.panel] = std::max(width[f.panel], p[0]);
            height[f.panel] = std::max(height[f.panel], p[1]);
        }
    if (width.contains("hood") || (height.contains("left") && height.at("left") == 620))
        g.clearance_mm = 13;
    pieces.resize(g.positions_mm.size());
    std::map<std::pair<int, int>, int> patch, chest, lining, back;
    std::map<int, std::map<double, int>> backRows;
    for (auto &f : g.faces)
        for (int k = 0; k < 3; k++)
        {
            auto p = g.flat_mm[f.corners[k]];
            auto &id = f.panel;
            int v = f.vertices[k];
            double x = p[0], y = p[1];
            auto &q = g.positions_mm[v];
            pieces[v] = id == "lining"                    ? Piece::Lining
                        : id == "hood"                    ? Piece::Hood
                        : id == "pocket"                  ? Piece::Pocket
                        : id.starts_with("skirt")         ? Piece::Skirt
                        : id.size() == 2                  ? Piece::Sleeve
                        : (id == "left" || id == "right") ? Piece::SplitFront
                                                          : Piece::Body;
            if (id == "lining")
            {
                q = {x - 180, shoulder - 520 + y, -190.};
                lining[{int(x), int(y)}] = v;
            }
            else if (id == "hood")
                q = {x - 100, shoulder + 100 + y, -310.};
            else if (id == "pocket")
            {
                q = {x - 140, shoulder - 440 + y, 310.};
                patch[{int(x), int(y)}] = v;
            }
            else if (id.starts_with("skirt"))
                q = {x - 260, shoulder - 920 + y, id == "skirtF" ? 231. : -231.};
            else if (id.size() == 2)
                q = {x + (id[0] == 'L' ? -340. - width[id] : 340.), shoulder + y - 100, id[1] == 'F' ? 230. : -230.};
            else
            {
                double offset = id == "right" ? 40. : id == "left" ? -300. : sleeves ? -260. : -400.;
                q = {x + offset, shoulder + y + 120 - height[id], id == "back" ? -230. : 230.};
                if (id == "back")
                    backRows[int(y)][x] = v;
                if (id == "front")
                    chest[{int(x) - 120, int(y) - 60}] = v;
            }
        }
    // Use grid order, since the armhole curve moves the columns in a row.
    for (auto &[y, row] : backRows)
    {
        int x = -80;
        for (auto &[flat, v] : row)
        {
            back[{x, y - 40}] = v;
            x += 20;
        }
    }
    auto layer = [&](const auto &support, int x, int y, int v) {
        g.layer_samples.push_back({v, support.at({x, y}), support.at({x + 20, y}), support.at({x, y + 20})});
    };
    if (!lining.empty())
    {
        Garment::Seam seam{"lining", "back", {}};
        for (auto [xy, v] : lining)
        {
            auto [x, y] = xy;
            if (y == 480 || x == 0 || x == 360)
            {
                seam.particles.push_back(v);
                seam.partners.push_back(back.at(xy));
            }
            else
                layer(back, x, y, v);
        }
        g.seams.push_back(std::move(seam));
    }
    if (!patch.empty())
    {
        Garment::Seam seam{"patch", "chest", {}};
        for (auto [xy, v] : patch)
        {
            auto [x, y] = xy;
            if (y == 0 || y == 160 || ((x == 0 || x == 280) && y <= 40))
            {
                seam.particles.push_back(v);
                seam.partners.push_back(chest.at(xy));
            }
            else
                layer(chest, x, y, v);
        }
        g.seams.push_back(std::move(seam));
    }
    for (auto &s : g.seams)
    {
        if (s.particles.size() < 2 || s.partners.size() != s.particles.size())
            throw std::runtime_error("expected paired edges");
        s.attachment = s.a.starts_with("arm") || s.a.starts_with("waist") || s.a.starts_with("button") ||
                       s.a == "lining" || s.a == "patch" || s.a == "neck" || s.a == "crownL";
    }
    for (auto &s : g.seams)
        for (size_t i = 0; i < s.particles.size(); i++)
            g.pinned[s.partners.at(i)] = g.pinned[s.particles[i]];
    return g;
}
Garment arrangeShirt(std::string_view source, const Character &bind, Pieces &pieces)
{
    return arrangeShirt(source,bind.skeleton.at("shoulder.L").world_mm.y,pieces);
}
void guidePanels(const Garment &g, const Pieces &pieces, int frame, std::vector<Garment::Point> &to)
{
    auto smooth = [](double x) {
        x = std::clamp(x, 0., 1.);
        return x * x * (3 - 2 * x);
    };

    const double shoulder = g.positions_mm[g.seams[0].particles[0]][1] - 120.;
    for (size_t i = 0; i < to.size(); i++)
    {
        auto p = g.positions_mm[i];
        double t = smooth((frame - 6.) / 90.);
        if (pieces[i] == Piece::Hood)
        {
            double h = p[1] - shoulder - 100.;
            p[1] -= t * .65 * h;
            p[2] += t * (160. - .52 * h);
            to[i] = p;
            continue;
        }
        bool skirt = pieces[i] == Piece::Skirt;
        if (skirt)
            p[1] += 80. * smooth(frame / 68.);
        if (pieces[i] == Piece::SplitFront)
            p[0] -= std::copysign(40. * smooth(frame / 68.), p[0]);
        if (pieces[i] == Piece::Sleeve)
            p[0] -= std::copysign(80. * smooth(frame / 68.), p[0]);
        double x = p[0];
        p[0] *= 1. - .04 * t;
        if (!g.pinned[i])
        {
            double falloff = std::clamp(std::abs(x) / 260., 0., 1.);
            double depth = 155. - 32. * falloff;
            double level = p[1] - g.positions_mm[g.seams[0].particles[0]][1] + 120.;
            double sleeve = skirt ? 0. : smooth((std::abs(x) - 140.) / 120.);
            double theta = std::clamp((level - 10.) / 110., -1., 1.) * 1.52;
            double r = 110.;
            double upper = smooth((level + 100.) / 220.);
            double tubeY = r * std::sin(theta);
            double tubeZ = r * std::cos(theta);
            double z = std::lerp(depth * (1. - .85 * std::pow(upper, 5)), tubeZ, sleeve);
            p[1] += t * sleeve * (tubeY - level);
            if (pieces[i] == Piece::Lining)
                z -= 14.;
            if (skirt)
                z += 22. * std::cos(x * .058) * smooth((shoulder - 300. - p[1]) / 400.);
            if (pieces[i] == Piece::Pocket)
                z += 18.;
            if (i < g.inner_support.size())
                z += 22.;
            p[2] = std::lerp(p[2], std::copysign(z, p[2]), t);
        }
        to[i] = p;
    }
    for (const auto &s : g.seams)
        for (size_t j = 0; j < s.particles.size(); ++j)
        {
            if (s.attachment)
                continue;
            int a = s.particles[j], b = s.partners[j];
            if (!g.pinned[a])
            {
                // Keep each side-seam midpoint outside the ribcage and below the arm
                // during take-up. The thread, not the guide, closes the z gap.
                for (int k : {a, b})
                {
                    auto pt = g.positions_mm[k];
                    if (s.a.starts_with("hem"))
                    {
                        to[k][0] = std::copysign(195. + std::abs(pt[0]) - 260., pt[0]);
                        continue;
                    }
                    if (pieces[k] == Piece::SplitFront)
                        pt[0] -= std::copysign(40. * smooth(frame / 68.), pt[0]);
                    if (pieces[k] == Piece::Sleeve)
                        pt[0] -= std::copysign(80. * smooth(frame / 68.), pt[0]);
                    double along = std::max(0., std::abs(pt[0]) - 260.);
                    double below = g.positions_mm[g.seams[0].particles.front()][1] - 220. - pt[1];
                    to[k][0] = std::copysign(195. + along + (k < int(g.inner_support.size()) ? 15. : 0.), pt[0]);
                    to[k][1] = pt[1] -
                               (k < int(g.inner_support.size()) ? 110. : (!g.inner_support.empty() ? 90. : (g.clearance_mm > 10 ? 84. : 76.))) *
                                   smooth(1. - below / 300.) +
                               90. * smooth((along - 32.) / 130.);
                }
                continue;
            }
            double progress = smooth((frame - 32. * j / (s.particles.size() - 1)) / 82.);
            for (int k : {a, b})
            {
                to[k][2] *= 1. - progress;
                if (k < int(g.inner_support.size()))
                    to[k][1] += progress * 18.;
                to[k][1] -= progress * (14. + 30. * smooth((300. - std::abs(to[k][0])) / 85.));
            }
        }
}
