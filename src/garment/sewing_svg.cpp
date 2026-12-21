#include "avatelier/garment/garment.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>

namespace avatelier
{
void Garment::sewing_svg(std::ostream &out) const
{
    using Key = std::pair<int, int>;
    struct Line
    {
        int a, b, from, to;
    };
    struct Piece
    {
        std::map<Key, Line> boundary;
        double left = 1e12, right = -1e12, bottom = 1e12, top = -1e12, x = 0;
    };
    std::map<std::string, Piece> pieces;
    auto key = [](int a, int b) -> Key { return std::minmax(a, b); };
    // Cancel internal edges in paper coordinates, before looking up welded particles.
    for (const auto &f : faces)
    {
        auto &piece = pieces[f.panel];
        for (int i = 0; i < 3; ++i)
        {
            int j = (i + 1) % 3, a = f.corners[i], b = f.corners[j];
            auto p = flat_mm[a];
            piece.left = std::min(piece.left, p[0]);
            piece.right = std::max(piece.right, p[0]);
            piece.bottom = std::min(piece.bottom, p[1]);
            piece.top = std::max(piece.top, p[1]);
            if (!piece.boundary.erase(key(a, b)))
                piece.boundary.emplace(key(a, b), Line{a, b, f.vertices[i], f.vertices[j]});
        }
    }
    struct Stitch
    {
        size_t seam, index;
        int start;
    };
    std::map<Key, Stitch> stitches;
    std::vector<double> length(seams.size());
    for (size_t i = 0; i < seams.size(); ++i)
    {
        const auto &s = seams[i];
        auto &ids = s.particles;
        for (size_t j = 1; j < ids.size(); ++j)
            stitches.emplace(key(ids[j - 1], ids[j]), Stitch{i, j - 1, ids[j - 1]});
        for(size_t j=1;j<s.partners.size();++j)
            stitches.emplace(key(s.partners[j-1],s.partners[j]),Stitch{i,j-1,s.partners[j-1]});
        if (s.closed && !ids.empty())
            stitches.emplace(key(ids.back(), ids.front()), Stitch{i, ids.size() - 1, ids.back()});
    }
    std::set<Key> dartsByEdge;
    for (auto &dart : darts)
        for (size_t j = 1; j < dart.particles.size(); ++j)
            dartsByEdge.insert(key(dart.particles[j - 1], dart.particles[j]));
    const char *palette[] = {"#007f80", "#c64c20", "#6448ad", "#2162ac", "#aa3864", "#737419"};
    double cursor = 48, height = 0;
    for (auto &[name, p] : pieces)
    {
        p.x = cursor - p.left;
        cursor += std::max(p.right - p.left, 16. * name.size()) + 80;
        height = std::max(height, p.top - p.bottom);
    }
    double width = std::max(1050., cursor - 32), legend = height + 215;
    for (auto &s : seams)
        width = std::max(width, 360. + 15. * (s.a.size() + s.b.size()));
    double page = legend + 44 * seams.size() + 46;
    std::ostringstream o;
    o << std::setprecision(12) << "<svg xmlns='http://www.w3.org/2000/svg' width='" << width << "mm' height='" << page
      << "mm' viewBox='0 0 " << width << " " << page << "' font-family='Arial,sans-serif' fill='#192e41'>\n"
      << "<rect width='100%' height='100%' fill='#fcfbf7'/>"
      << "<text x='48' y='52' font-weight='bold' font-size='31'>AVATELIER   /   SEWING MAP</text>"
      << "<text x='48' y='89' font-size='20'>1:1 mm   /   Net pattern, no allowance   /   Dark edges stay open   /   "
         "Match start numbers and dots</text>"
      << "<path d='M" << width - 156 << " 47h100m0 -7v14m-100 0v-14' stroke='#192e41' stroke-width='2'/>"
      << "<text x='" << width - 106 << "' y='36' text-anchor='middle' font-size='17'>100 mm</text>";
    for (auto &[name, p] : pieces)
    {
        std::ostringstream marks;
        marks << std::setprecision(12);
        o << "<g transform='translate(" << p.x << " " << 150 + p.top << ")'>\n"
          << "<text x='" << p.left << "' y='" << -p.top - 25 << "' font-size='23' font-weight='bold'>" << name
          << "</text>";
        std::set<int> numbered;
        for (auto &[_, line] : p.boundary)
        {
            auto a = flat_mm[line.a], b = flat_mm[line.b];
            auto pair = key(line.from, line.to);
            auto it = stitches.find(pair);
            bool dart = dartsByEdge.contains(pair);
            const char *color = dart ? "#ab5371" : "#263f53";
            if (it != stitches.end())
            {
                auto [id, j, start] = it->second;
                color = palette[id % 6];
                if (line.from != start)
                    std::swap(a, b);
                // Both paper edges contribute the same flat length.
                length[id] += .5 * std::hypot(b[0] - a[0], b[1] - a[1]);
                if (j == 0)
                {
                    // A second seam can start at the same pattern corner.
                    int corner = line.from == start ? line.a : line.b;
                    double x = a[0], y = -a[1];
                    if (!numbered.insert(corner).second)
                    {
                        double scale = 32. / std::hypot(b[0] - a[0], b[1] - a[1]);
                        x += (a[1] - b[1]) * scale;
                        y += (a[0] - b[0]) * scale;
                        marks << "<path d='M" << a[0] << " " << -a[1] << "L" << x << " " << y << "' stroke='" << color
                              << "' stroke-width='2'/>";
                    }
                    marks << "<circle cx='" << x << "' cy='" << y << "' r='13' fill='" << color << "'/>"
                          << "<text x='" << x << "' y='" << y + 6
                          << "' fill='white' text-anchor='middle' font-size='17'>" << id + 1 << "</text>";
                }
                else if (j == seams[id].particles.size() / 2)
                    marks << "<circle cx='" << a[0] << "' cy='" << -a[1] << "' r='6' stroke='" << color
                          << "' stroke-width='3' fill='white'/>";
            }
            o << "<path d='M" << a[0] << " " << -a[1] << "L" << b[0] << " " << -b[1] << "' stroke='" << color
              << "' stroke-linecap='round' stroke-width='" << (it == stitches.end() ? 1.6 : 4) << "'/>\n";
        }
        o << marks.str() << "</g>\n";
    }
    o << "<path d='M48 " << legend - 30 << "H" << width - 48 << "' stroke='#aabcc3'/>";
    for (size_t i = 0; i < seams.size(); ++i)
    {
        auto &s = seams[i];
        o << "<text x='48' y='" << legend + i * 44 << "' font-size='23' fill='" << palette[i % 6] << "'>" << i + 1
          << "  &#160; " << s.a << "  &#8596;  " << s.b << "</text>"
          << "<text x='" << width - 48 << "' y='" << legend + i * 44 << "' text-anchor='end' font-size='23'>"
          << std::round(length[i] * 10.) / 10. << " mm</text>";
    }
    if (!darts.empty())
        o << "<text x='48' y='" << page - 28 << "' font-size='19' fill='#ab5371'>Rose lines mark dart legs.</text>";
    out << o.str() << "</svg>\n";
}
} // namespace avatelier
