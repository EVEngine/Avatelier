#include "avatelier/garment/garment.hpp"
#include "contact.hpp"
#include "expression.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>

namespace avatelier
{
namespace
{
using P = Garment::Point;
double distance(P a, P b)
{
    return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}
struct Curve
{
    std::string side;
    int begin, end, c1, c2, finish, start = 0;
    double offset(double x) const
    {
        if (x < begin || x > end)
            return 0;
        double t = (x - begin) / (end - begin), u = 1 - t;
        return u * u * u * start + 3 * u * u * t * c1 + 3 * u * t * t * c2 + t * t * t * finish;
    }
};
struct Dart
{
    int col, lo, peak, hi, width;
    double intake(int row) const
    {
        if (row <= lo || row >= hi)
            return 0;
        return width * (row <= peak ? double(row - lo) / (peak - lo) : double(hi - row) / (hi - peak));
    }
};
struct Panel
{
    int w, h, x, y, z, sign;
    std::vector<bool> cells;
    std::map<std::pair<int, int>, int> ids;
    int taper = -1;
    std::vector<Curve> curves;
    std::vector<Dart> darts;
    P flat(int i, int j, int step) const
    {
        double x = i * step, y = j * step;
        for (auto &c : curves)
        {
            if (c.side == "top")
                y -= c.offset(i * step) * (taper < 0 ? double(j) / h : double(std::max(0, j - taper)) / (h - taper));
            if (c.side == "bottom")
                y += c.offset(i * step) * (h - j) / h;
        }
        for (auto &c : curves)
        {
            if (c.side == "left")
                x += c.offset(y) * (w - i) / w;
            if (c.side == "right")
                x -= c.offset(y) * i / w;
        }
        return {x, y, 0};
    }
    bool at(int i, int j) const
    {
        return i >= 0 && j >= 0 && i < w && j < h && cells[j * w + i];
    }
};
struct Edge
{
    std::vector<int> ids;
    int side = 0;
};
using Pair = std::pair<int, int>;
Pair key(int a, int b)
{
    return {std::min(a, b), std::max(a, b)};
}
} // namespace

Garment compile_pattern(std::string_view source, const BodyRecipe &recipe, Sewing sewing)
{
    Garment out;
    bool skirt = false, weave = false;
    int bandRows = 0;
    bool eased = false;
    int frontExtra = 0, backExtra = 0, sweepExtra = 0;
    bool fabricSet = false;
    std::optional<Character> body;
    std::optional<detail::BodySurface> surface;
    auto measure = [&]() {
        if (body)
            return;
        body = build_character(recipe);
        auto girths = measure_girths(*body);
        auto &d = recipe.dimensions;
        out.values.insert({{"body.height", d.height_mm},
                           {"body.shoulder", d.shoulder_mm},
                           {"body.chest", girths[0]},
                           {"body.waist", girths[1]},
                           {"body.hip", girths[2]}});
        for (auto id : {"lumbar", "chest", "pelvis", "neck", "upper_chest"})
            out.values[std::string("body.") + id + "_y"] = body->skeleton.at(id).world_mm.y;
    };
    int line = 0, step = 0, total = 0, phase = 0;
    auto require = [&](bool ok, const char *msg) {
        if (!ok)
            throw PatternError(line, msg);
    };
    require(source.size() <= 262144, "source exceeds 256 KiB");
    std::map<std::string, Panel> panels;
    std::map<std::string, Edge> edges;
    std::set<Pair> used;
    std::vector<int> parent;
    std::vector<P> placed;
    std::set<int> pins;
    std::map<int, int> supports;
    struct Anchor
    {
        int particle;
        P target;
        int line;
    };
    std::vector<Anchor> anchors;
    size_t samples = 0;
    auto find = [&](int v) {
        while (parent[v] != v)
        {
            parent[v] = parent[parent[v]];
            v = parent[v];
        }
        return v;
    };
    std::vector<int> column;
    std::map<int, int> otherLeg;
    auto vertex = [&](Panel &p, int i, int j) {
        auto [it, fresh] = p.ids.emplace(Pair{i, j}, (int)placed.size());
        if (fresh)
        {
            P flat = p.flat(i, j, step);
            // Spread intake over neighbouring cells instead of shrinking one
            // cell to a sliver. Leave panel boundaries and other dart centres fixed.
            for (auto &d : p.darts)
            {
                if (i == d.col || !d.intake(j))
                    continue;
                int reach = std::min(5, i < d.col ? d.col : p.w - d.col);
                for (auto &other : p.darts)
                    if (other.intake(j) && (other.col - d.col) * (i - d.col) > 0)
                        reach = std::min(reach, std::abs(other.col - d.col) / 2);
                if (std::abs(i - d.col) < reach)
                    flat[0] += (i < d.col ? -1 : 1) * d.intake(j) * .5 * (1. - double(std::abs(i - d.col)) / reach);
            }
            double u = flat[0] / (p.w * step);
            double row = flat[1] / step;
            // Bend each panel around the vertical axis before joining its boundaries.
            double half = p.w * step / std::numbers::pi;
            double depth = std::min(half, double(std::abs(p.z)));
            double radius = std::sqrt(std::max(0., half * half - depth * depth));
            double angle = (u - .5) * std::numbers::pi;
            double offset = std::abs(p.z) - depth;
            placed.push_back({p.x + half * std::sin(angle) + radius * (u - .5) * .5, p.y + flat[1],
                              p.sign * (offset + depth * std::cos(angle))});
            if (p.taper >= 0 && row > p.taper)
            {
                // Flatten the shoulder region as it approaches the top seam.
                double t = (row - p.taper) / (p.h - p.taper);
                placed.back()[0] = std::lerp(placed.back()[0], p.x + (u - .5) * p.w * step, t);
                placed.back()[2] *= 1 - t;
                // Reserve cloth length for the turn over the shoulder.
                double rise = (p.h - p.taper) * step;
                placed.back()[1] -= t * std::min(rise * .25, depth * depth / (4 * rise));
            }
            out.flat_mm.push_back(flat);
            column.push_back(i);
            parent.push_back(it->second);
        }
        return it->second;
    };
    std::istringstream input{std::string(source)};
    for (std::string row; std::getline(input, row);)
    {
        ++line;
        std::istringstream in(row.substr(0, row.find('#')));
        std::string op;
        if (!(in >> op))
            continue;
        auto name = [&]() {
            std::string s;
            require(bool(in >> s) && s.size() <= 64 &&
                        s.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") ==
                            s.npos,
                    "expected identifier");
            return s;
        };
        auto eval = [&](std::string_view expr) {
            if (expr.find("body.") != expr.npos && !body)
            {
                measure();
            }
            return detail::Expression{expr, out.values, line, step}.eval();
        };
        auto number = [&]() {
            std::string s;
            require(bool(in >> s), "expected numeric expression");
            double n = eval(s);
            require(n == std::round(n), "expected integer mm; use snap, up or round");
            return int(n);
        };
        auto grid = [&]() {
            int n = number();
            require(n >= 0 && n % step == 0, "coordinate must be a nonnegative multiple of step");
            return n / step;
        };
        auto panel = [&]() -> Panel & {
            auto id = name();
            require(panels.contains(id), "unknown panel");
            return panels.at(id);
        };
        require(!skirt, "pleated skirt must be the final instruction");
        if (phase == 0)
        {
            require(op == "pattern" && number() == 1, "expected pattern 1");
            phase = 1;
        }
        else if (phase == 1)
        {
            require(op == "step", "expected step");
            step = number();
            require(step >= 2 && step <= 1000, "invalid step");
            phase = 2;
        }
        else if (op == "let")
        {
            auto key = name();
            require(phase == 2 && !(key.front() >= '0' && key.front() <= '9') && !out.values.contains(key),
                    "invalid or duplicate variable");
            std::string eq, expr;
            in >> eq;
            require(eq == "=", "expected =");
            std::getline(in, expr);
            double result = eval(expr);
            out.values.emplace(key, result);
        }
        else if (op == "fabric")
        {
            require(!fabricSet && phase == 2, "declare fabric once before edges");
            auto key = name();
            if (key == "custom")
            {
                auto scalar = [&]() {
                    std::string token;
                    require(bool(in >> token), "missing material parameter");
                    return eval(token);
                };
                out.fabric = {key, scalar(), scalar(), scalar(), scalar(), scalar(), scalar(), scalar()};
            }
            else
            {
                try
                {
                    out.fabric = fabric_preset(key);
                }
                catch (const std::invalid_argument &)
                {
                    throw PatternError(line, "unknown fabric");
                }
            }
            try
            {
                validate_fabric(out.fabric);
            }
            catch (const std::invalid_argument &)
            {
                throw PatternError(line, "invalid fabric parameters");
            }
            fabricSet = true;
        }
        else if (op == "fit")
        {
            require(phase == 2 && out.clearance_mm < 0, "fit must appear once before edges");
            out.clearance_mm = number();
            require(out.clearance_mm >= 0 && out.clearance_mm <= 50, "clearance outside 0..50 mm");
            if (!body)
                measure();
            surface.emplace(*body);
        }
        else if (op == "ease")
        {
            require(phase == 2 && panels.empty() && !eased, "declare ease once before skirt");
            eased = true;
            frontExtra = number();
            backExtra = number();
            sweepExtra = number();
            require(std::min({frontExtra, backExtra, sweepExtra}) >= 0 && std::max(frontExtra, backExtra) <= 60 &&
                        sweepExtra <= 45,
                    "invalid front, back or flare ease");
        }
        else if (op == "weave")
        {
            require(phase == 2 && panels.empty() && !weave, "declare weave once before skirt");
            weave = true;
            out.woven = true;
            out.warp = number() * .01;
            out.weft = number() * .01;
            out.release = number() * .01;
            require(out.warp >= .1 && out.warp <= 10 && out.weft >= .1 && out.weft <= 10 && out.release >= 0 &&
                        out.release <= 1,
                    "invalid weave percentages");
        }
        else if (op == "elastic")
        {
            require(phase == 2 && panels.empty() && !out.band_anchor, "declare elastic once before skirt");
            out.band_anchor = number();
            out.band_ratio = number() * .01;
            require(out.band_anchor >= 1 && out.band_anchor <= 5000 && out.band_ratio >= .05 && out.band_ratio <= 1,
                    "invalid elastic parameters");
        }
        else if (op == "waistband")
        {
            require(phase == 2 && !bandRows && panels.empty(), "declare one waistband before skirt");
            bandRows = grid();
            out.waistband_mm = bandRows * step;
            require(bandRows >= 1 && bandRows <= 8 && bandRows * step <= 120, "invalid waistband height");
        }
        else if (op == "pleated_skirt")
        {
            require(phase == 2 && panels.empty(), "expected a single pleated panel");
            auto id = name();
            int n = number(), h = grid(), y = number(), rx = number(), rz = number(), depth = number(),
                flare = number(), strength = number();
            require(n >= 6 && n <= 64 && h >= 2 && h <= 200 && rx >= 50 && rx <= 600 && rz >= 50 && rz <= 600 &&
                        depth >= 1 && depth <= std::min(rx, rz) / 2 && flare >= 105 && flare <= 250 && strength >= 0 &&
                        strength <= 1000,
                    "invalid pleat dimensions or crease strength");
            require(std::max(frontExtra, backExtra) <= h * step * .12 && flare + sweepExtra <= 250,
                    "ease exceeds skirt limits");
            flare += sweepExtra;
            skirt = true;
            int w = 2 * n;
            auto &p = panels.emplace(id, Panel{w, h, 0, 0, 1, 1, std::vector<bool>(w * h, true), {}}).first->second;
            out.crease_nmm = strength;
            // Unroll each planar facet about the common virtual cone apex.
            double scale = flare * .01 - 1, rise = h * step / scale, theta = 0, previous = 0;
            P last{};
            Garment::Seam seam{id + "_left", id + "_right", {}};
            for (int i = 0; i <= w; i++)
            {
                double a = (i % w) * std::numbers::pi / n, r = i % 2 ? 0 : depth;
                P top = {(rx + r) * std::sin(a), double(y), (rz + r) * std::cos(a)};
                double radius = std::hypot(top[0], rise, top[2]);
                if (i)
                {
                    double chord = distance(last, top);
                    theta += std::acos(std::clamp(
                        (radius * radius + previous * previous - chord * chord) / (2 * radius * previous), -1., 1.));
                }
                require(theta < 2 * std::numbers::pi, "flat skirt overlaps itself");
                previous = radius;
                last = top;
                for (int j = 0; j <= h; j++)
                {
                    int k = vertex(p, i, j);
                    // Grade the extra drop along each generator of the developed cone.
                    // The waist ring and the two matching seam lengths are preserved.
                    double facing = std::cos(a);
                    double extra = (facing >= 0 ? frontExtra : backExtra) * facing * facing;
                    double drop = (h - j) * (step + extra / h);
                    double t = 1 + scale * drop / (h * step);
                    placed[k] = {top[0] * t, y - drop, top[2] * t};
                    out.flat_mm[k] = {radius * t * std::sin(theta), -radius * t * std::cos(theta), 0};
                    if (j == h)
                        pins.insert(k);
                    if (i == w)
                    {
                        int left = p.ids.at({0, j});
                        parent[k] = left;
                        seam.particles.push_back(left);
                    }
                }
            }
            out.seams.push_back(seam);
            if (bandRows)
            {
                require(id != "waistband" && w * (h + bandRows) <= 30000, "invalid waistband panel or cell budget");
                auto &band =
                    panels
                        .emplace("waistband", Panel{w, bandRows, 0, y, 1, 1, std::vector<bool>(w * bandRows, true), {}})
                        .first->second;
                Garment::Seam join{id + "_waist", "waistband_bottom", {}, true},
                    closure{"waistband_left", "waistband_right", {}};
                double arc = 0;
                for (int i = 0; i <= w; i++)
                {
                    int base = p.ids.at({i, h});
                    pins.erase(base);
                    if (i)
                        arc += distance(placed[base], placed[p.ids.at({i - 1, h})]);
                    for (int j = 0; j <= bandRows; j++)
                    {
                        int k = vertex(band, i, j);
                        out.flat_mm[k] = {arc, double(j * step), 0};
                        placed[k] = placed[base];
                        placed[k][1] += j * step;
                        if (!j)
                        {
                            parent[k] = find(base);
                            if (i < w)
                                join.particles.push_back(base);
                        }
                        if (i == w)
                        {
                            parent[k] = find(band.ids.at({0, j}));
                            closure.particles.push_back(k);
                        }
                        if (j == bandRows)
                            pins.insert(k);
                    }
                }
                out.seams.push_back(join);
                out.seams.push_back(closure);
            }
        }
        else if (op == "panel")
        {
            require(phase == 2, "declare panels and cuts before edges");
            auto id = name();
            int w = grid(), h = grid(), x = number(), y = number(), z = number();
            auto side = name();
            require(w > 0 && h > 0 && w <= (30000 - total) / h, "empty panel or cell budget exceeded");
            require((side == "front" && z > 0) || (side == "back" && z < 0),
                    "expected front with positive depth or back with negative depth");
            require(panels.emplace(id, Panel{w, h, x, y, z, z > 0 ? 1 : -1, std::vector<bool>(w * h, true), {}}).second,
                    "duplicate panel");
            total += w * h;
        }
        else if (op == "taper")
        {
            require(phase == 2, "taper before edge declarations");
            auto &p = panel();
            int y = grid();
            require(y < p.h && p.taper < 0, "invalid or duplicate taper");
            p.taper = y;
        }
        else if (op == "curve")
        {
            require(phase == 2, "declare curves before edges");
            auto &p = panel();
            auto side = name();
            bool vertical = side == "left" || side == "right";
            require(vertical || side == "top" || side == "bottom", "unknown curve side");
            int a = grid() * step, b = grid() * step, c1 = number(), c2 = number(), end = number();
            int limit = (vertical ? p.h : p.w) * step, span = (vertical ? p.w : p.h) * step;
            require(b <= limit && b - a >= 2 * step && (end == 0 || b == limit), "invalid curve interval or endpoint");
            require(std::max({std::abs(c1), std::abs(c2), std::abs(end)}) < span, "curve exceeds panel");
            require(p.curves.size() < 32, "too many curves");
            for (auto &prev : p.curves)
                require(prev.side != side || prev.end <= a || prev.begin >= b, "overlapping curve intervals");
            int start = 0;
            std::string option;
            if (in >> option)
            {
                require(option == "from" && a == 0, "curve from requires start at zero");
                start = number();
                require(start > -span && start < span, "curve start exceeds panel");
            }
            p.curves.push_back({side, a, b, c1, c2, end, start});
            ++out.curves;
        }
        else if (op == "dart")
        {
            require(phase == 2, "declare darts before edges");
            auto &p = panel();
            int col = grid(), lo = grid(), peak = grid(), hi = grid(), width = number();
            require(col > 0 && col < p.w && lo < peak && peak < hi && hi <= p.h && width > 0 && width < 2 * step,
                    "invalid dart geometry");
            require(p.darts.size() < 32, "too many darts");
            for (auto &d : p.darts)
                require(std::abs(col - d.col) > 1 || hi <= d.lo || lo >= d.hi, "overlapping darts");
            p.darts.push_back({col, lo, peak, hi, width});
        }
        else if (op == "cut")
        {
            require(phase == 2, "cut before edge declarations");
            auto &p = panel();
            int x = grid(), y = grid(), w = grid(), h = grid();
            require(w && h && x + w <= p.w && y + h <= p.h, "cut outside panel");
            for (int j = y; j < y + h; ++j)
                for (int i = x; i < x + w; ++i)
                {
                    require(p.at(i, j), "overlapping cuts");
                    p.cells[j * p.w + i] = false;
                }
        }
        else if (op == "anchor")
        {
            phase = 3;
            auto &p = panel();
            int i = grid(), j = grid();
            require(p.at(i, j) || p.at(i - 1, j) || p.at(i, j - 1) || p.at(i - 1, j - 1), "anchor outside cloth");
            int v = vertex(p, i, j);
            anchors.push_back({v, {double(number()), double(number()), double(number())}, line});
            pins.insert(v);
        }
        else if (op == "edge" || op == "path")
        {
            phase = 3;
            auto id = name();
            auto &p = panel();
            int x = grid(), y = grid();
            Edge e;
            std::set<Pair> visited;
            do
            {
                int a = grid(), b = grid();
                require(x <= p.w && a <= p.w && y <= p.h && b <= p.h && ((x == a) != (y == b)),
                        "expected nonempty horizontal or vertical edge inside panel");
                int dx = (a > x) - (a < x), dy = (b > y) - (b < y);
                samples += std::abs(x - a) + std::abs(y - b) + e.ids.empty();
                require(samples <= 180000, "edge budget exceeded");
                while (x != a || y != b)
                {
                    int i = std::min(x, x + dx), j = std::min(y, y + dy);
                    int side = p.sign * (dx * (int(p.at(i, j)) - p.at(i, j - 1)) +
                                         dy * (int(p.at(i - 1, j)) - p.at(i, j)));
                    require(side && (!e.side || side == e.side), "edge must follow a continuous boundary");
                    require(visited.emplace(x, y).second, "boundary path crosses itself");
                    e.side = side;
                    e.ids.push_back(vertex(p, x, y));
                    x += dx;
                    y += dy;
                }
                in >> std::ws;
            } while (op == "path" && !in.eof());
            require(!visited.contains({x, y}), "boundary path must be open");
            e.ids.push_back(vertex(p, x, y));
            require(edges.emplace(id, std::move(e)).second, "duplicate edge");
        }
        else if (op == "slice")
        {
            auto id = name(), sourceEdge = name();
            require(edges.contains(sourceEdge), "unknown source edge");
            const auto &sourcePath = edges.at(sourceEdge);
            int a = grid(), b = grid();
            require(a != b && size_t(std::max(a, b)) < sourcePath.ids.size(), "invalid boundary interval");
            samples += std::abs(b-a)+1;
            require(samples <= 180000, "edge budget exceeded");
            int direction = a < b ? 1 : -1;
            Edge e;
            e.side = sourcePath.side * direction;
            for(int i=a; i!=b+direction; i+=direction)
                e.ids.push_back(sourcePath.ids[i]);
            require(edges.emplace(id, std::move(e)).second, "duplicate edge");
        }
        else if (op == "sew" || op == "pin" || op == "support")
        {
            auto a = name();
            require(edges.contains(a), "unknown edge");
            auto &u = edges.at(a);
            if (op == "support")
            {
                require(surface.has_value(), "support requires fit");
                for (int v : u.ids)
                {
                    supports.emplace(v, line);
                    pins.insert(v);
                }
            }
            else if (op == "pin")
                pins.insert(u.ids.begin(), u.ids.end());
            else
            {
                auto b = name();
                require(edges.contains(b), "unknown second edge");
                require(u.ids.size() == edges.at(b).ids.size(), "seam length mismatch");
                auto v = edges.at(b); // Reversal must not affect later slices or pins.
                std::string option;
                if (in >> option)
                {
                    require(option == "auto", "expected sew edgeA edgeB [auto]");
                    if (u.side == v.side)
                    {
                        std::reverse(v.ids.begin(), v.ids.end());
                        v.side = -v.side;
                    }
                }
                require(u.side == -v.side, "incompatible seam direction; reverse one edge");
                for (size_t i = 0; i < u.ids.size(); ++i)
                {
                    if (i)
                        for (auto e : {&u, &v})
                            require(used.insert(key(e->ids[i - 1], e->ids[i])).second, "boundary segment sewn twice");
                    if (i)
                        require(std::abs(distance(out.flat_mm[u.ids[i - 1]], out.flat_mm[u.ids[i]]) -
                                         distance(out.flat_mm[v.ids[i - 1]], out.flat_mm[v.ids[i]])) < 1e-5,
                                "curved seam segment length mismatch");
                    require(u.ids[i] != v.ids[i], "cannot stitch a point to itself");
                    if (sewing == Sewing::Weld) parent[find(v.ids[i])] = find(u.ids[i]);
                }
                out.seams.push_back({a, b, u.ids});
                if(sewing==Sewing::Deferred) out.seams.back().partners = v.ids;
            }
        }
        else
            throw PatternError(line, "unknown instruction");
        std::string extra;
        require(!(in >> extra), "unexpected argument");
    }
    require(!eased || skirt, "ease requires pleated_skirt");
    require(!weave || skirt, "weave requires pleated_skirt");
    require(!out.band_anchor || bandRows, "elastic requires waistband");
    require(!bandRows || skirt, "waistband requires pleated_skirt");
    require(!panels.empty(), "missing panel");
    for (auto &[id, p] : panels)
    {
        auto start = out.faces.size();
        for (int j = 0; j < p.h; ++j)
            for (int i = 0; i < p.w; ++i)
                if (p.at(i, j))
                {
                    int a = vertex(p, i, j), b = vertex(p, i + 1, j), c = vertex(p, i + 1, j + 1),
                        d = vertex(p, i, j + 1);
                    if (p.sign < 0)
                        std::swap(b, d);
                    out.faces.push_back({id, {a, b, c}, {a, b, c}});
                    out.faces.push_back({id, {a, c, d}, {a, c, d}});
                }
        require(start != out.faces.size(), "panel removed entirely");
    }
    // Keep one physical particle per sewn row and two independent flat corners.
    // Right-hand cells use the second leg in UV space.
    for (auto &[id, p] : panels)
        for (auto &d : p.darts)
        {
            Garment::DartLine lineInfo{id, d.width, {}};
            for (int j = d.lo; j <= d.hi; ++j)
            {
                if (j < d.hi)
                    require(p.at(d.col - 1, j) && p.at(d.col, j), "dart crosses an opening");
                int v = p.ids.at({d.col, j});
                lineInfo.particles.push_back(v);
                if (j == d.lo || j == d.hi)
                    continue;
                auto q = out.flat_mm[v];
                double half = d.intake(j) * .5;
                out.flat_mm[v][0] -= half;
                q[0] += half;
                otherLeg.emplace(v, int(out.flat_mm.size()));
                out.flat_mm.push_back(q);
            }
            out.darts.push_back(std::move(lineInfo));
        }
    for (auto &f : out.faces)
    {
        for (int j = 0; j < 3; ++j)
        {
            int a = f.vertices[j];
            if (!otherLeg.contains(a))
                continue;

            for (auto b : f.vertices)
                if (column[b] > column[a])
                    f.corners[j] = otherLeg.at(a);
        }
        auto a = out.flat_mm[f.corners[0]], b = out.flat_mm[f.corners[1]], c = out.flat_mm[f.corners[2]];
        double area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        require(area * panels.at(f.panel).sign > 1.01, "folded or degenerate flat triangle");
    }
    std::map<int, int> compact;
    std::vector<int> count, remap;
    for (int i = 0; i < (int)placed.size(); ++i)
    {
        auto [it, fresh] = compact.emplace(find(i), (int)compact.size());
        if (fresh)
        {
            out.positions_mm.push_back({});
            out.pinned.push_back(false);
            count.push_back(0);
        }
        int k = it->second;
        remap.push_back(k);
        ++count[k];
        for (int d = 0; d < 3; ++d)
            out.positions_mm[k][d] += placed[i][d];
        if (pins.contains(i))
            out.pinned[k] = true;
    }
    for (int k = 0; k < (int)count.size(); ++k)
        for (auto &x : out.positions_mm[k])
            x /= count[k];
    std::set<int> fixed;
    for (auto [id, sourceLine] : supports)
    {
        int k = remap[id];
        if (!fixed.insert(k).second)
            continue;
        auto &point = out.positions_mm[k];
        point[1] = surface->shoulder(point, sourceLine) + out.clearance_mm;
    }
    // Seed the cloth along a quarter circle over each supported shoulder.
    // A straight interpolation through the shoulder would start inside the body.
    if (!supports.empty())
        for (auto &[name, p] : panels)
        {
            if (p.taper < 0)
                continue;
            for (auto [coord, index] : p.ids)
            {
                auto [i, j] = coord;
                if (j <= p.taper || j == p.h || out.pinned[remap[index]])
                    continue;
                auto top = p.ids.find({i, p.h});
                if (top == p.ids.end() || !fixed.contains(remap[top->second]))
                    continue;
                auto origin = out.positions_mm[remap[top->second]];
                double s = (p.h - j) * step, r = std::abs(p.z) * .68, angle = std::min(s / r, std::numbers::pi / 2);
                double blend = std::min(1., 2. * (j - p.taper) / (p.h - p.taper));
                auto &pos = out.positions_mm[remap[index]];
                pos[0] = std::lerp(pos[0], origin[0], blend);
                pos[1] = std::lerp(pos[1], origin[1] - r * (1 - std::cos(angle)) - (s - angle * r), blend);
                pos[2] = std::lerp(pos[2], origin[2] + p.sign * r * std::sin(angle), blend);
            }
        }
    for (auto &anchor : anchors)
    {
        int k = remap[anchor.particle];
        if (!fixed.insert(k).second && out.positions_mm[k] != anchor.target)
            throw PatternError(anchor.line, "conflicting anchors on shared particle");
        out.positions_mm[k] = anchor.target;
    }
    for (auto &dart : out.darts)
        for (auto &i : dart.particles)
            i = remap[i];
    for (auto &seam : out.seams)
    {
        for (auto &i : seam.particles) i = remap[i];
        for (auto &i : seam.partners) i = remap[i];
    }
    std::map<Pair, double> rest;
    std::set<Pair> directed;
    for (auto &f : out.faces)
    {
        for (auto &i : f.vertices)
            i = remap[i];
        for (int j = 0; j < 3; ++j)
        {
            int k = (j + 1) % 3, a = f.vertices[j], b = f.vertices[k];
            require(a != b && directed.emplace(a, b).second, "collapsed or non-manifold seam");
            double length = distance(out.flat_mm[f.corners[j]], out.flat_mm[f.corners[k]]);
            auto [it, fresh] = rest.emplace(key(a, b), length);
            require(fresh || std::abs(it->second - length) < 1e-6, "conflicting rest lengths");
        }
    }
    // Add the second diagonal for shear and weak two-hop springs for bending.
    // Keep these auxiliary springs separate from the exported triangle edges.
    auto &springs = out.springs;
    using Kind = Garment::Kind;
    for (auto &[name, p] : panels)
    {
        for (auto [coord, v] : p.ids)
        {
            auto [i, j] = coord;
            auto link = [&](int x, int y, double length, double weight) {
                int dest = p.ids.at({x, y});
                int a = remap[v], b = remap[dest];
                if (skirt || !p.curves.empty() || !p.darts.empty())
                {
                    int start = otherLeg.contains(v) && x > i ? otherLeg.at(v) : v;
                    if (x > i + 1 && otherLeg.contains(p.ids.at({i + 1, j})))
                        return;
                    length = distance(out.flat_mm[start], out.flat_mm[dest]);
                }
                if (a != b)
                    springs.push_back({a, b, length, weight, y == j - 1 ? Kind::Shear : Kind::Bend});
            };
            if (p.at(i, j - 1))
                link(i + 1, j - 1, step * std::sqrt(2.), .5);
            if (!skirt && ((p.at(i, j) && p.at(i + 1, j)) || (p.at(i, j - 1) && p.at(i + 1, j - 1))))
                link(i + 2, j, 2. * step, .2);
            if ((p.at(i, j) && p.at(i, j + 1)) || (p.at(i - 1, j) && p.at(i - 1, j + 1)))
                link(i, j + 2, 2. * step, .2);
        }
    }
    for (auto [pair, length] : rest)
    {
        springs.push_back({pair.first, pair.second, length, 1, Kind::Stretch});
    }
    // A triangulation diagonal is the other shear link in each grid cell.
    std::map<Pair, size_t> index;
    for (size_t i = 0; i < springs.size(); ++i)
        index[key(springs[i].a, springs[i].b)] = i;
    for (size_t i = 0; i < out.faces.size(); i += 2)
    {
        auto &v = out.faces[i].vertices;
        springs[index.at(key(v[0], v[2]))].kind = Kind::Shear;
    }
    out.warp_edges.resize(springs.size());
    out.band_edges.resize(springs.size());
    if (skirt)
        for (auto &[panelName, p] : panels)
        {
            auto at = [&](int i, int j) { return remap[p.ids.at({(i + p.w) % p.w, j})]; };
            for (int i = 0; i < p.w; i++)
                for (int j = 0; j < p.h; j++)
                {
                    auto warp = index.at(key(at(i, j), at(i, j + 1)));
                    out.warp_edges[warp] = true;
                    if (panelName == "waistband" && bandRows)
                    {
                        out.band_edges[index.at(key(at(i, j + 1), at(i + 1, j + 1)))] = true;
                        if (j == 0)
                            out.band_edges[index.at(key(at(i, j), at(i + 1, j)))] = true;
                    }
                    Garment::Fold fold{{at(i, j), at(i, j + 1), at(i - 1, j), at(i + 1, j + 1)}, 0};
                    fold.angle = fold_angle(out, fold);
                    out.folds.push_back(fold);
                }
        }
    // Project stretch against flat lengths. Pins refer to the assembled position.
    std::vector<double> gaps(out.positions_mm.size());
    for (int pass = 0; pass < ((!out.darts.empty() || out.curves) ? 480 : 240); ++pass)
    {
        for (auto [a, b, length, weight, kind] : springs)
        {
            auto &x = out.positions_mm[a];
            auto &y = out.positions_mm[b];
            double l = distance(x, y);
            int free = !out.pinned[a] + !out.pinned[b];
            if (!free || l < 1e-9)
                continue;
            for (int d = 0; d < 3; ++d)
            {
                double change = weight * (y[d] - x[d]) * (l - length) / (l * free);
                if (!out.pinned[a])
                    x[d] += change;
                if (!out.pinned[b])
                    y[d] -= change;
            }
        }
        if (surface)
            for (size_t i = 0; i < out.positions_mm.size(); ++i)
                if (!out.pinned[i] && (pass % 8 == 7 || gaps[i] < out.clearance_mm + 2))
                    gaps[i] = surface->project(out.positions_mm[i], out.clearance_mm, true);
    }
    if (surface)
    {
        out.min_gap_mm = 1e9;
        auto sample = [&](P p) {
            double gap = surface->project(p, 0, false);
            out.min_gap_mm = std::min(out.min_gap_mm, gap);
            ++out.sample_count;
            if (gap < 0)
                ++out.inside_samples;
        };
        for (auto p : out.positions_mm)
            sample(p);
        for (auto &[pair, length] : rest)
        {
            P p{};
            for (int k = 0; k < 3; ++k)
                p[k] = (out.positions_mm[pair.first][k] + out.positions_mm[pair.second][k]) * .5;
            sample(p);
        }
        for (auto &face : out.faces)
        {
            P p{};
            for (auto i : face.vertices)
                for (int k = 0; k < 3; ++k)
                    p[k] += out.positions_mm[i][k] / 3;
            sample(p);
        }
    }
    for (auto &[pair, length] : rest)
    {
        double l = distance(out.positions_mm[pair.first], out.positions_mm[pair.second]);
        require(l > 1e-6, "coincident particles");
        out.max_strain = std::max(out.max_strain, std::abs(l / length - 1));
    }
    for (const auto &f : out.faces)
    {
        auto a = out.positions_mm[f.vertices[0]], b = out.positions_mm[f.vertices[1]],
             c = out.positions_mm[f.vertices[2]];
        for (int i = 0; i < 3; ++i)
        {
            b[i] -= a[i];
            c[i] -= a[i];
        }
        require(std::hypot(b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]) > 1.01,
                "triangle below cloth area threshold");
    }
    return out;
}

void Garment::obj(std::ostream &o) const
{
    o << std::setprecision(12);
    for (auto p : positions_mm)
        o << "v " << p[0] / 1000 << " " << p[1] / 1000 << " " << p[2] / 1000 << "\n";
    for (auto p : flat_mm)
        o << "vt " << p[0] / 1000 << " " << p[1] / 1000 << "\n";
    std::string current;
    for (auto &f : faces)
    {
        if (current != f.panel)
        {
            current = f.panel;
            o << "g " << current << "\n";
        }
        o << "f";
        for (int j = 0; j < 3; ++j)
            o << " " << f.vertices[j] + 1 << "/" << f.corners[j] + 1;
        o << "\n";
    }
}
void Garment::cloth_model(std::ostream &o) const
{
    o << std::setprecision(12) << R"({"schema":"eve.cloth-model","schemaVersion":1,"grid":null,"positions":[)";
    bool comma = false;
    for (auto p : positions_mm)
        for (auto x : p)
        {
            if (comma)
                o << ',';
            o << x / 1000;
            comma = true;
        }
    o << R"(],"inverseMasses":[)";
    for (size_t i = 0; i < pinned.size(); ++i)
        o << (i ? "," : "") << (pinned[i] ? 0 : 1);
    o << R"(],"triangles":[)";
    comma = false;
    for (auto &f : faces)
        for (int i : f.vertices)
        {
            if (comma)
                o << ',';
            o << i;
            comma = true;
        }
    o << "]}\n";
}
void Garment::report(std::ostream &o) const
{
    o << std::setprecision(10) << R"({"ok":true,"fabric":")" << fabric.name << R"(","fold_segments":)" << folds.size()
      << R"(,"waistband_mm":)" << waistband_mm << R"(,"crease_nmm":)" << crease_nmm << R"(,"values":{)";
    bool first = true;
    for (auto &[name, value] : values)
    {
        if (!first)
            o << ',';
        first = false;
        o << '"' << name << R"(":)" << value;
    }
    o << "},";
    if (clearance_mm >= 0)
        o << R"("clearance_mm":)" << clearance_mm << R"(,"min_gap_mm":)" << min_gap_mm << R"(,"inside_samples":)"
          << inside_samples << R"(,"sample_count":)" << sample_count << ',';
    o << R"("curves":)" << curves << R"(,"darts":[)";
    for (size_t k = 0; k < darts.size(); ++k)
    {
        const auto &dart = darts[k];
        if (k)
            o << ',';
        o << R"({"panel":")" << dart.panel << R"(","intake_mm":)" << dart.intake_mm << R"(,"particles":[)";
        for (size_t i = 0; i < dart.particles.size(); ++i)
            o << (i ? "," : "") << dart.particles[i];
        o << "]}";
    }
    o << "],";
    o << R"("particles":)" << positions_mm.size() << R"(,"triangles":)" << faces.size() << R"(,"max_abs_strain":)"
      << max_strain << R"(,"pins":[)";
    bool comma = false;
    for (size_t i = 0; i < pinned.size(); ++i)
        if (pinned[i])
        {
            if (comma)
                o << ',';
            o << i;
            comma = true;
        }
    o << R"(],"seams":[)";
    comma = false;
    for (auto &s : seams)
    {
        if (comma)
            o << ',';
        o << R"({"a":")" << s.a << R"(","b":")" << s.b << R"(","particles":[)";
        for (size_t i = 0; i < s.particles.size(); ++i)
            o << (i ? "," : "") << s.particles[i];
        o << "]}";
        comma = true;
    }
    o << "]}\n";
}
} // namespace avatelier
