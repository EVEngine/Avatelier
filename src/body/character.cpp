#include "hand_frame.hpp"
#include "foot_frame.hpp"
#include "proportions.hpp"
#include "avatelier/body/character.hpp"
#include "avatelier/body/shoulder.hpp"
#include "axial.hpp"
#include "relief.hpp"
#include "surface_detail.hpp"
#include "face_shape.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace avatelier
{
namespace
{
using Id = std::uint32_t;
using RingIds = std::vector<Id>;
using P = PointMm;
P plus(P a, P b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
P mul(P a, double k)
{
    return {a.x * k, a.y * k, a.z * k};
}
P sub(P a, P b)
{
    return plus(a, mul(b, -1));
}
P mix(P a, P b, double t)
{
    return plus(a, mul(sub(b, a), t));
}
double dot(P a, P b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
P unit(P a)
{
    auto l = std::sqrt(dot(a, a));
    if (!(l > 1e-9))
        throw std::runtime_error("invalid normal");
    return mul(a, 1 / l);
}
Vec3 vec(P p)
{
    return {float(p.x), float(p.y), float(p.z)};
}
constexpr double tau = 2 * std::numbers::pi;
struct Vertex
{
    P p;
    std::array<double, 25 + 30 + 28> w{};
    double lining = 0, oral = 0, nasalDepth = 0;
};
struct Cage
{
    Character out;
    struct EyePatch { size_t first, end; Id corner; };
    std::vector<EyePatch> eyes;
    std::vector<Vertex> v;
    std::map<std::string, int> ids;
    explicit Cage(const Skeleton &skeleton)
    {
        out.skeleton = skeleton;
        if (skeleton.joints.size() > Vertex{}.w.size() || skeleton.joints.size() < 25)
            throw std::logic_error("unexpected template");
        for (int i = 0; i < int(skeleton.joints.size()); i++)
            ids.emplace(skeleton.joints[i].name, i);
    }
    P pos(const std::string &name) const
    {
        return out.skeleton.at(name).world_mm;
    }
    Id point(P p, const std::string &name)
    {
        Vertex x{p};
        x.w.at(ids.at(name)) = 1;
        v.push_back(x);
        return Id(v.size() - 1);
    }
    void join(const RingIds &low, const RingIds &high)
    {
        for (unsigned j = 0; j < low.size(); j++)
        {
            unsigned k = (j + 1) % low.size();
            if (low[j] == skip || low[k] == skip || high[j] == skip || high[k] == skip)
                continue;
            out.quads.push_back({low[j], high[j], high[k], low[k]});
        }
    }
    static constexpr Id skip = ~Id(0);
    RingIds ring(P center, double rx, double rz, const std::string &bone, double angle = 0, double tilt = 0)
    {
        RingIds r;
        for (int j = 0; j < 24; j++)
        {
            double a = angle + tau * j / 24;
            r.push_back(point(plus(center, {rx * std::cos(a), tilt * std::cos(a), rz * std::sin(a)}), bone));
        }
        return r;
    }
    // Map an even square grid to the circular boundary. The four corners
    // carry the valence change instead of a high-valence central fan.
    void close(const RingIds &r, Id center, bool top, int phase)
    {
        if (r.empty() || r.size() % 8)
            throw std::logic_error("cap needs four even sides");
        const int n = int(r.size()) / 4;
        auto rim = [&](int i) { return r[(i + phase + 4*n) % (4*n)]; };
        std::vector<RingIds> grid(n+1, RingIds(n+1));
        P mean{};
        for (auto id : r)
            mean = plus(mean, mul(v[id].p, 1. / r.size()));
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i)
            {
                int x = 2*i-n, y = 2*j-n;
                int radius = std::max(std::abs(x), std::abs(y));
                Id &id = grid[j][i];
                if (!radius)
                {
                    id = center;
                    continue;
                }
                double t = double(radius)/n;
                double arc = y == -radius ? .5*(n+x/t) :
                             x == radius ? n+.5*(n+y/t) :
                             y == radius ? 2*n+.5*(n-x/t) : 3*n+.5*(n-y/t);
                int k = int(arc);
                if (radius == n)
                    id = rim(k);
                else
                {
                    P edge = mix(v[rim(k)].p, v[rim(k+1)].p, arc-k);
                    Vertex m = v[center];
                    m.p = plus(mix(m.p,mean,t*t),mul(sub(edge,mean),t));
                    id = Id(v.size());
                    v.push_back(m);
                }
            }
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
            {
                std::array<Id,4> q{grid[j][i],grid[j][i+1],grid[j+1][i+1],grid[j+1][i]};
                if (top)
                    std::reverse(q.begin(),q.end());
                out.quads.push_back(q);
            }
    }
    // Replace a two-band opening with concentric quad strips. The two
    // commissures terminate a transverse strip through the centre.
    void facial_loops(const std::vector<RingIds> &rows, size_t bottom, int first, int columns,
                      double cx, double down, double scale)
    {
        RingIds rim{rows[bottom][first], rows[bottom + 1][first]};
        for (int i = 0; i <= columns; ++i)
            rim.push_back(rows[bottom + 2][first + i]);
        rim.push_back(rows[bottom + 1][first + columns]);
        for (int i = columns; i > 0; --i)
            rim.push_back(rows[bottom][first + i]);
        const bool eye = cx != 0;
        auto landmark = [&](double dx, double dy, double offset) {
            double x = cx + dx;
            double y = down - dy - (eye ? .09 * (std::abs(x) - 32) : .003 * x * x);
            double depth = (eye ? 111. : 110.) - .0068 * x * x + offset;
            return point({x * scale, pos("crown").y - y * scale, depth * scale}, "head");
        };
        auto loop = [&](double rx, double ry, double depth) {
            RingIds next;
            for (size_t i = 0; i < rim.size(); ++i)
            {
                double a = tau * (double(i) - 1) / rim.size();
                double u = std::cos(a), h = std::sin(a);
                double dy = ry * h * (eye ? (h > 0 ? 1.06 : .84) : 1.);
                next.push_back(landmark(rx * u, dy, depth * h * h));
            }
            join(next, rim);
            rim = std::move(next);
        };
        if (eye)
        {
            loop(24, 15, -1);
            loop(20, 10, -2);
            eyes.push_back({out.quads.size(), 0, rim[1]});
            loop(17, 7, -1);
            loop(15, 5, -1);
        }
        else
        {
            loop(31, 12, 0);
            loop(27, 8, 1);
            loop(24, 5, 1);
            loop(22, 2, 0);
            // Roll the vermilion inward, then widen the oral vestibule
            // behind the lip seal. Each strip shares the previous boundary.
            auto lining = [&](double width, double height, double depth, double inside, double station, double drop) {
                RingIds next;
                for (size_t i = 0; i < rim.size(); ++i)
                {
                    double a = tau * (double(i) - 1) / rim.size();
                    double u = std::cos(a), h = std::sin(a);
                    double arch = std::clamp(station / 4., 0., 1.);
                    auto id = landmark(width * u, height * h - drop, -depth - arch * 4 * u * u);
                    v[id].oral = station;
                    v[id].lining = inside;
                    next.push_back(id);
                }
                join(next, rim);
                rim = std::move(next);
            };
            // Stations run from the wet lip through the gingival sulcus,
            // over the incisal edge, then to the palate and floor of mouth.
            lining(21, .65, 2, .15, 0, 0);
            lining(20, .55, 5, .7, 0, 0);
            lining(19.8, 3, 6, 1, 1, 0);
            lining(19.6, 9, 6.5, 1, 2, 1);
            lining(19.4, 10, 8, 1, 3, 1.8);
            lining(19.2, 8, 10, 1, 4, 2.5);
            lining(19, 5, 10.5, 1, 5, 3);
            lining(18.8, 1, 11, 1, 6, 3.5);
            lining(18.6, .65, 12, 1, 7, 3.5);
            lining(18.4, 1, 14, 1, 8, 3.5);
            lining(18, 6, 16, 1, 9, 3);
            lining(17.5, 9, 18, 1, 10, 2);
            lining(17, 10, 22, 1, 11, 2);
            lining(16, 8, 26, 1, 12, 1);
            lining(13, 5, 30, 1, 13, 1);
        }
        RingIds middle{rim[1]};
        for (int i = 1; i < columns; ++i)
        {
            double u = std::cos(tau * (i + 1) / rim.size());
            auto id = landmark((eye ? 15 : 13) * u, 0, eye ? 2 : -32);
            v[id].lining = eye ? 0 : 1;
            v[id].oral = eye ? 0 : 14;
            middle.push_back(id);
        }
        middle.push_back(rim[columns + 3]);
        for (int i = 0; i < columns; ++i)
        {
            auto lower = [&](int j) { return rim[(rim.size() - j) % rim.size()]; };
            out.quads.push_back({lower(i), middle[i], middle[i+1], lower(i+1)});
            out.quads.push_back({middle[i], rim[i+2], rim[i+3], middle[i+1]});
        }
        if (eye)
            eyes.back().end = out.quads.size();
    }
    // Eight-sided alar patches share the midline and support an inset
    // nostril surrounded by a raised rim. The centre is a closed quad fan.
    void nasal_loops(const std::vector<RingIds> &rows, size_t bottom, int first, double s)
    {
        const auto &lower = rows[bottom], &mid = rows[bottom + 1], &upper = rows[bottom + 2];
        RingIds rim{lower[first],     mid[first],     upper[first],     upper[first + 1],
                    upper[first + 2], mid[first + 2], lower[first + 2], lower[first + 1]};
        double sign = first < 8 ? 1 : -1;
        auto nose = [&](double lateral, double down, double projection) {
            return point({sign * lateral * s, pos("crown").y - down * s, projection * s}, "head");
        };
        auto loop = [&](double cx, double cy, double rx, double ry, double depth, double roll, double inset) {
            RingIds next;
            for (int j = 0; j < 8; ++j)
            {
                double angle = (j - 1) * tau / 8;
                double u = sign * std::cos(angle), h = std::sin(angle);
                double x = cx + rx * u;
                next.push_back(nose(x, cy - ry * h + .52 * u, depth - .008 * x * x + roll * h));
                // The superior rim rolls forward into the exposed tip.
                v[next.back()].nasalDepth = inset * (1 - .72 * (1 - inset) * (1 + h) * .5);
            }
            join(next, rim);
            rim = std::move(next);
        };
        // The lower alar edge turns under the tip. Recess the last ring
        // upward and backward along the opening's tilted normal.
        loop(11, 157, 10, 11, 113, 2, 0);
        loop(10, 161, 7.5, 5.8, 114, 3, 0);
        loop(9, 164, 4.7, 1.65, 112.8, 3.2, .34);
        loop(9, 162.6, 3.1, 1.05, 111.2, 1.8, .88);
        Id center = nose(9, 161.4, 110);
        v[center].nasalDepth = 1;
        for (int j = 0; j < 8; j += 2)
            out.quads.push_back({center, rim[j], rim[j + 1], rim[(j + 2) % 8]});
    }
    // A four-band temporal opening wraps over the helix and back into
    // the concha. Both sides follow the existing winding of the head.
    void ear_loops(const std::vector<RingIds> &rows, size_t bottom, int side, double s)
    {
        int center = side > 0 ? 0 : 16;
        RingIds rim;
        for (int i = 0; i <= 4; ++i)
            rim.push_back(rows[bottom + i][(center + 31) % 32]);
        rim.push_back(rows[bottom + 4][center]);
        for (int i = 4; i >= 0; --i)
            rim.push_back(rows[bottom + i][center + 1]);
        rim.push_back(rows[bottom][center]);
        auto ear = [&](double x, double dy, double dz) {
            return point({side * x * s, pos("crown").y - (135 - dy) * s, (10 + dz - .13 * dy) * s}, "head");
        };
        auto loop = [&](double width, double height, double projection) {
            RingIds row;
            for (int j = 0; j < 12; ++j)
            {
                double a = (j - 2) * tau / 12;
                double h = std::sin(a), u = -side * std::cos(a);
                // Let the rolled rim dissolve into a solid lobule below the concha.
                double lower = std::max(0., -h);
                double lobe = lower * lower * std::min(1., height / 23.);
                double x = projection + (87 - projection) * lobe + 2 * h - 2 * u;
                double anterior = std::max(0., u);
                double notch = anterior * anterior * (1 - h * h);
                row.push_back(ear(x - 3 * notch, height * h,
                                  width * u * (1 + .26 * h) - 3 * notch + 2 * lobe));
            }
            join(row, rim);
            rim = std::move(row);
        };
        loop(17, 32, 80);
        loop(15, 30, 88);
        loop(13, 28, 90);
        loop(11, 25, 85);
        loop(9, 21, 86);
        loop(7, 17, 88);
        loop(5, 12, 83);
        RingIds mid{rim[11], ear(81, -7, 1), ear(79, 0, 1), ear(82, 7, 1), rim[5]};
        for (int i = 0; i < 4; ++i)
        {
            out.quads.push_back({rim[i], rim[i + 1], mid[i + 1], mid[i]});
            out.quads.push_back({mid[i], mid[i + 1], rim[9 - i], rim[10 - i]});
        }
    }
    void make_hand(RingIds wrist, P base, P tip, int side, double s, const std::string &tag, HandControls controls)
    {
        const std::string bone = "hand" + tag;
        detail::HandFrame frame{base, tip, side, s, controls};
        auto digit_point = [&](int k, double t, double x = 0., double z = 0.) {
            Id id = point(frame.digit(k, t, x, z), bone);
            if (ids.contains(frame.joint(k, 0, tag)))
            {
                auto &w = v[id].w;
                auto blend = [&](double pivot, double width) {
                    double u = std::clamp(.5 + .5 * (t - pivot) / width, 0., 1.);
                    return u * u * (3 - 2 * u);
                };
                // Keep a comparable physical blend width on the shorter
                // little finger. The palmar side compresses under flexion.
                double root = blend(0., .19), proximal = blend(.46, .16), distal = blend(.73, .11);
                if (k != 4)
                {
                    const double palm = std::clamp(-side * x / 7., 0., 1.);
                    const double span = (k == 0 ? 1.24 : 1.) * (1 + .25 * palm);
                    root = blend(0., .22 * span);
                    proximal = std::min(root, blend(.46, .22 * span));
                    distal = std::min(proximal, blend(.73, .15 * span));
                }
                w[ids.at(bone)] = 1 - root;
                w[ids.at(frame.joint(k, 0, tag))] = root - proximal;
                w[ids.at(frame.joint(k, 1, tag))] = proximal - distal;
                w[ids.at(frame.joint(k, 2, tag))] = distal;
            }
            return id;
        };
        // Replace a two-by-two patch on the dorsal tip with concentric
        // nail folds. All vertices inherit the same distal joint as the tip.
        auto nail = [&](int k, const RingIds &root, const RingIds &mid, const RingIds &tip, int j, double radius) {
            int prev = (j + int(root.size()) - 1) % int(root.size());
            int next = (j + 1) % int(root.size());
            RingIds rim{root[prev], root[j], root[next], mid[next], tip[next], tip[j], tip[prev], mid[prev]};
            const double half = radius * (k == 4 ? .62 : .47);
            auto plate = [&](double extent, double height) {
                RingIds row;
                for (int i = 0; i < 8; ++i)
                {
                    double u = (i == 1 || i == 5) ? 0. : (i >= 2 && i <= 4 ? 1. : -1.);
                    double h = i < 3 ? -1. : i == 3 || i == 7 ? 0. : 1.;
                    double t = .87 + extent * .08 * h;
                    double z = side * u * half * extent * (h == 0 ? 1 : .90);
                    double x = radius * (1 - .04 * h * extent - .09 * u * u) + height;
                    row.push_back(digit_point(k, t, side * x, z));
                }
                join(row, rim);
                rim = std::move(row);
            };
            plate(.88, -.62);
            plate(.76, .09);
            close(rim, digit_point(k, .87, side * (radius + .42)), false, 0);
        };
        // Match the forearm winding to a four-by-eight palmar grid.
        std::rotate(wrist.begin(), wrist.begin() + (side > 0 ? 7 : 19), wrist.end());
        auto place = [&](double t, double x, double z) { return frame.place(t, x, z); };
        auto palm = [&](double t, double thick, double span, double rounding, bool socket) {
            RingIds ring;
            for (int k = 0; k < 24; ++k)
            {
                if (socket && k == 14)
                {
                    ring.push_back(skip);
                    continue;
                }
                double a = k < 4 ? .5 * k - 1 : k < 12 ? 1 : k < 16 ? 7 - .5 * k : -1;
                double b = k < 4 ? -1 : k < 12 ? .25 * k - 2 : k < 16 ? 1 : 5 - .25 * k;
                double x = thick * a * (1 - rounding * b * b) + side * (3 - 4 * b * b);
                double z = span * b * (1 - rounding * .55 * a * a);
                ring.push_back(point(place(t - .05 * std::pow(std::min(0., b), 2), x, z), bone));
            }
            join(ring, wrist);
            wrist = ring;
            return ring;
        };
        auto proximal = palm(.16, 22, 35, .25, false);
        auto middle = palm(.30, 22, 40, .18, true);
        auto distal = palm(.44, 17, 42, .11, false);
        auto roots = palm(.55, 13, 42, .04, false);
        RingIds thumb{distal[13],   middle[13], proximal[13], proximal[14],
                      proximal[15], middle[15], distal[15],   distal[14]};
        RingIds nailRoot;
        for (double t : {.13, .29, .43, .54, .71, .79, .87, .95})
        {
            RingIds row;
            double r = 13 - 4 * t - 3 * std::max(0., (t - .85) / .1);
            for (int j = 0; j < 8; ++j)
            {
                double a = tau * (j - 1) / 8;
                double h = r * std::sin(a);
                if (t == .87 && j == (side > 0 ? 1 : 5))
                    row.push_back(skip);
                else
                    row.push_back(digit_point(4, t, r * std::cos(a), h));
            }
            join(row, thumb);
            if (t == .79)
                nailRoot = row;
            if (t == .95)
                nail(4, nailRoot, thumb, row, side > 0 ? 1 : 5, 9.);
            thumb = row;
        }
        close(thumb, digit_point(4, 1), false, 0);

        // Each web is a single shared row from palm to dorsum.
        std::array<std::array<Id, 5>, 5> webs{};
        for (int k = 0; k <= 4; ++k)
            for (int i = 0; i <= 4; ++i)
            {
                double b = .5 * k - 1;
                webs[k][i] = k == 0   ? roots[i]
                             : k == 4 ? roots[16 - i]
                             : i == 0 ? roots[24 - 2 * k]
                             : i == 4 ? roots[4 + 2 * k]
                                      : point(place(.57 - .05 * std::pow(std::min(0., b), 2),
                                                    6 * (i - 2) + side * (3 - 4 * b * b), 42 * b),
                                              bone);
            }
        constexpr double radii[]{8.3, 9.2, 9.8, 9.4};
        for (int k = 0; k < 4; ++k)
        {
            RingIds last(webs[k].begin(), webs[k].end());
            last.push_back(roots[5 + 2 * k]);
            for (int i = 4; i >= 0; --i)
                last.push_back(webs[k + 1][i]);
            last.push_back(roots[23 - 2 * k]);
            for (double t : {.12, .26, .39, .43, .46, .49, .53, .65, .70, .73, .76, .79, .87, .95})
            {
                double radius =
                    radii[k] * (1 - .19 * t + .065 * std::exp(-std::pow((t - .46) / .08, 2)) +
                                .055 * std::exp(-std::pow((t - .73) / .065, 2)) - .26 * std::max(0., (t - .89) / .07));
                RingIds row;
                for (int j = 0; j < 12; ++j)
                {
                    double a = tau * (j - 2) / 12 - tau / 4;
                    const double dorsal = side * std::cos(a);
                    const double axis = std::min(std::abs(t - .46), std::abs(t - .73));
                    // The palmar crease lies opposite the rounded knuckle.
                    double depth = 1.08 * radius;
                    if (axis < .01)
                        depth += dorsal > 0 ? .26 * dorsal : .92 * dorsal;
                    else if (axis < .035 && dorsal > 0)
                        depth -= .12 * dorsal;
                    if (t == .87 && j == (side > 0 ? 5 : 11))
                        row.push_back(skip);
                    else
                        row.push_back(digit_point(k, t, depth * std::cos(a), radius * std::sin(a)));
                }
                join(row, last);
                if (t == .79)
                    nailRoot = row;
                if (t == .95)
                    nail(k, nailRoot, last, row, side > 0 ? 5 : 11, .89 * radii[k]);
                last = row;
            }
            Id end = digit_point(k, 1);
            for (int j = 0; j < 12; j += 2)
                out.quads.push_back({end, last[j], last[j + 1], last[(j + 2) % 12]});
        }
    }

    // Turn the ankle cross section forward, then partition its perimeter
    // into five shared toe sockets. Units are template millimetres.
    void make_foot(RingIds last, P ankle, int side, double s, const std::string &tag, const FootControls &foot)
    {
        const std::string bone = "ankle" + tag;
        const detail::FootFrame frame(foot);
        std::rotate(last.begin(), last.begin() + (side > 0 ? 8 : 20), last.end());
        auto vertex = [&](double x, double y, double z) {
            return point({ankle.x + x * s * frame.breadth(z), y * s, frame.forward(z) * s}, bone);
        };
        auto section = [&](double width, double top, double front, double bottom, double rear, double flatten) {
            RingIds row;
            for (int i = 0; i < 24; ++i)
            {
                double a = tau * i / 24;
                double x = std::cos(a), y = std::sin(a);
                double lateral = side * x;
                double u = .5 + .5 * y;
                double z = rear + (front - rear) * u;
                double height = bottom + (top - bottom) * u;
                // Broaden the contact surface under the heel and metatarsals.
                if (y < 0)
                    height -= flatten * (top - bottom) * u * std::min(1., -y * 3);
                double arch = std::max(0., 1 - std::pow((z - 57) / 59, 2));
                height += foot.arch * arch * arch * (12 - 12 * lateral) * std::max(0., -y);
                double medial = std::max(0., -lateral);
                double px = width * x + side * arch * medial * 7 * foot.arch;
                row.push_back(vertex(px, height, z));
            }
            join(row, last);
            last = std::move(row);
        };
        section(34, 109, 50, 96, -46, 0);
        section(33, 95, 69, 56, -61, 0);
        section(35, 81, 87, 23, -62, .14);
        section(37, 69, 98, 4, -48, .54);
        section(38, 61, 105, 0, -22, .89);
        section(40, 55, 112, 0, 3, 1);
        section(42, 53, 115, 0, 32, .96);
        section(44, 49, 119, 0, 51, 1);
        section(47, 46, 124, 0, 73, .95);
        section(50, 43, 127, 0, 97, 1);
        section(54, 38, 135, 0, 116, 1);

        // Anatomical order from hallux to little toe, mirrored on the right.
        auto boundary = [&](int i) { return side * frame.bounds[side > 0 ? 5 - i : i]; };
        auto base = [&](double x) { return frame.base(side * x); };
        const bool articulated = ids.contains(frame.joint(0, 0, tag));
        RingIds rim(24);
        std::array<Id, 6> web{};
        for (int i = 0; i <= 10; ++i)
        {
            double x = .5 * (boundary(i / 2) + boundary((i + 1) / 2));
            double h = 28 - .075 * side * x;
            rim[1 + i] = vertex(x, h, base(x));
            rim[23 - i] = vertex(x, 1, base(x));
            if (i % 2 == 0)
                web[i / 2] = vertex(x, h * .5, base(x));
        }
        rim[0] = web[0];
        rim[12] = web[5];
        join(rim, last);
        for (int i = 0; i < 5; ++i)
        {
            int k = side > 0 ? 4 - i : i;
            double center = .5 * (boundary(i) + boundary(i + 1));
            double radius = .5 * (boundary(i) - boundary(i + 1)) - .45;
            RingIds toe{web[i],     rim[1 + 2 * i],  rim[2 + 2 * i],  rim[3 + 2 * i],
                        web[i + 1], rim[21 - 2 * i], rim[22 - 2 * i], rim[23 - 2 * i]};
            auto pad = [&](double t, double x, double y) {
                double z = base(center) + frame.lengths[k] * t;
                double px = center * (1 + .012 * t) + radius * x;
                double height = frame.heights[k] * (1 + y) + 1 + t * t;
                // Proximal pad, interphalangeal crease and flattened nail bed.
                if (y > 0)
                {
                    double level = std::max(0., 1 - std::abs(t - .50) / .14);
                    height += y * (1.6 - 3 * level);
                    if (t >= .64)
                        height -= 2.2 * y * y;
                }
                else if (t < .9)
                    height = std::max(0., height + 3.5 * y * y * y);
                Id id = vertex(px, height, z);
                if (articulated)
                {
                    // Shared web vertices remain on the foot. Only the
                    // private quad rings transfer to a digit's chain.
                    auto &weights = v[id].w;
                    int previous = ids.at(bone);
                    for (int j = 0; j < frame.segments(k); ++j)
                    {
                        const int next = ids.at(frame.joint(k, j, tag));
                        const double a = std::clamp(.5 + (t - frame.pivot(k, j)) / .34, 0., 1.);
                        weights[next] = weights[previous] * a * a * (3 - 2 * a);
                        weights[previous] -= weights[next];
                        previous = next;
                    }
                }
                return id;
            };
            RingIds bed;
            for (double t : {.18, .35, .50, .64, .8, .94})
            {
                double width = t > .9 ? .76 : t > .7 ? 1.075 : t > .55 ? 1.02 : 1.04;
                RingIds row;
                for (int j = 0; j < 8; ++j)
                    row.push_back(t == .8 && j == 2 ? skip :
                                  pad(t, width * std::cos(tau * j / 8),
                                      (t > .9 ? .64 : t > .7 ? 1.02 : t > .55 ? .91 : 1.) * std::sin(tau * j / 8)));
                join(row, toe);
                if (t == .64)
                    bed = row;
                if (t == .94)
                {
                    // Replace the dorsal patch with a recessed nail fold and
                    // a convex plate, retaining the toe's own joint weights.
                    RingIds edge{bed[1], bed[2], bed[3], toe[3], row[3], row[2], row[1], toe[1]};
                    auto plate = [&](double extent, double relief) {
                        RingIds loop;
                        for (int j = 0; j < 8; ++j)
                        {
                            double u = j == 1 || j == 5 ? 0. : j < 2 || j > 5 ? 1. : -1.;
                            double along = j < 3 ? -1. : j > 3 && j < 7 ? 1. : 0.;
                            double x = u * extent * (.58 - .07 * along);
                            double y = .975 - .34 * x * x - .085 * along * along - .06 * along;
                            Id id = pad(.79 + .14 * extent * along, x, y);
                            v[id].p.y += relief * s;
                            loop.push_back(id);
                        }
                        join(loop, edge);
                        edge = std::move(loop);
                    };
                    plate(.94, -.82);
                    plate(.79, .12);
                    close(edge, pad(.79, 0, .99), false, 0);
                }
                toe = std::move(row);
            }
            close(toe, pad(1, 0, 0), false, 1);
        }
    }
    void construct(const BodyRecipe &recipe)
    {
        const auto &d = recipe.dimensions;
        double s = d.height_mm / 1750., pel = d.hip_mm / 980., w = d.waist_mm / 800., c = d.chest_mm / 960.;
        double hip = pos("hip.L").y, waist = pos("lumbar").y, chest = pos("chest").y, shoulder = pos("upper_chest").y;
        double span = d.shoulder_mm / 2;
        const auto &shape = recipe.shape;
        std::vector<RingIds> trunk;
        auto row = [&](double y, double rx, double rz, double z, std::string joint, bool hole = false, int opening = 0) {
            RingIds r;
            for (int i = 0; i < 32; i++)
            {
                int dist = std::abs(i % 16 - 8);
                if ((hole && dist > 4) || (opening == 1 && i > 5 && i < 11) ||
                    (opening == 2 && i > 4 && i < 12 && i != 8) ||
                    (opening == 3 && (i == 7 || i == 9)) ||
                    ((opening == 2 || opening == 3 || opening == 4) && i % 16 == 0))
                {
                    r.push_back(skip);
                    continue;
                }
                double a = i * tau / 32;
                double x = rx * std::cos(a), depth = rz * std::sin(a), py = y;
                if (joint == "pelvis" && depth < 0)
                {
                    double lobe = std::sin(2 * a);
                    depth += s * (14 * std::pow(std::sin(a), 30) - 24 * lobe * lobe);
                }
                if (joint == "head" && depth > 0 && y < .94 * d.height_mm)
                {
                    double front = std::sin(a);
                    depth += std::pow(front, 22) * (y < .90 * d.height_mm ? 1 : 4) * s;
                }
                if (joint == "upper_chest" && y > shoulder)
                    py += s * (10 - 11 * std::abs(std::cos(a)));
                if (joint == "upper_chest")
                    py -= 15 * s * shape.shoulder_slope * std::pow(std::abs(x) / span, 2);
                if (joint == "pelvis" || joint == "lumbar" || joint == "chest")
                {
                    // Redistribute lateral breadth and depth before fitting the landmark loops.
                    double t = (y - waist) / (y < waist ? waist - hip : chest - waist);
                    double taper = std::exp(-5 * t * t);
                    double flare = std::clamp(-t, 0., 1.) * shape.pelvic_flare;
                    double rib = std::clamp(t, 0., 1.) * shape.rib_size;
                    x *= 1 + .075 * flare + .045 * rib - .09 * taper * shape.waist_curve;
                    depth *= 1 - .035 * flare + .025 * rib + .045 * taper * shape.waist_curve;
                }
                r.push_back(point({x, py, z + depth}, joint));
            }
            if (!trunk.empty())
                join(trunk.back(), r);
            trunk.push_back(r);
        };
        row(hip - 23 * s, 164 * pel, 112 * pel, -5, "pelvis");
        row(pos("pelvis").y, 176 * pel, 133 * pel, -9, "pelvis");
        row((pos("pelvis").y + waist) / 2, 83 * pel + 69 * w, 62 * pel + 53 * w, -3, "lumbar");
        row(waist, 132 * w, 105 * w, 10 * s, "lumbar");
        row((waist + chest) / 2, std::min(61 * w + 84 * c, span * .78), 48 * w + 71 * c, 7 * s, "chest");
        row(chest, std::min(173 * c, span * .81), 132 * c, 7 * s, "chest");
        const int port = int(trunk.size());
        // Each shoulder socket removes eight columns over four bands.
        for (int k = 0; k <= 4; k++)
        {
            double t = k / 4.;
            row(chest + (shoulder - chest) * (.245 + .91 * t),
                span * (.72 + .21 * t + .08 * std::sin(t * std::numbers::pi)), (124 - 46 * t) * (.65 * s + .35 * c), 0,
                "upper_chest", k > 0 && k < 4);
        }
        row(.828 * d.height_mm, 84 * s, 66 * s, -3 * s, "neck");
        row(.845 * d.height_mm, 53 * s, 57 * s, -5 * s, "neck");
        row(.866 * d.height_mm, 49 * s, 51 * s, 0, "neck");
        row(d.height_mm - 226 * s, 52 * s, 68 * s, 21 * s, "head");
        size_t chin = trunk.size();
        row(d.height_mm - 215 * s, 62 * s, 80 * s, 22 * s, "head");
        row(d.height_mm - 184 * s, 70 * s, 92 * s, 18 * s, "head", false, 1);
        row(d.height_mm - 171 * s, 73 * s, 95 * s, 15 * s, "head");
        row(d.height_mm - 156 * s, 76 * s, 97 * s, 13 * s, "head", false, 3);
        row(d.height_mm - 141 * s, 79 * s, 99 * s, 12 * s, "head", false, 4);
        row(d.height_mm - 122 * s, 82 * s, 103 * s, 8 * s, "head", false, 2);
        row(d.height_mm - 91 * s, 83 * s, 104 * s, 7 * s, "head");
        facial_loops(trunk, chin, 5, 6, 0, 184, s);
        ear_loops(trunk, chin + 2, 1, s);
        ear_loops(trunk, chin + 2, -1, s);
        nasal_loops(trunk, chin + 2, 6, s);
        nasal_loops(trunk, chin + 2, 8, s);
        facial_loops(trunk, chin + 4, 4, 4, 32, 122, s);
        facial_loops(trunk, chin + 4, 8, 4, -32, 122, s);
        row(.967 * d.height_mm, 79 * s, 97 * s, 0, "head");
        row(.984 * d.height_mm, 66 * s, 81 * s, 0, "head");
        row(.994 * d.height_mm, 43 * s, 55 * s, 0, "head");
        row(.999 * d.height_mm, 18 * s, 23 * s, 0, "head");
        close(trunk.back(), point(pos("crown"), "head"), true, -4);
        // A single sagittal seam separates the two leg openings.
        RingIds seam;
        for (int i = 1; i < 8; i++)
        {
            double t = i / 8.;
            seam.push_back(
                point({0, hip - s * (23 + 51 * std::sin(t * std::numbers::pi)), pel * (107 - 224 * t)}, "pelvis"));
        }
        for (int side : {1, -1})
        {
            std::string tag = side > 0 ? ".L" : ".R";
            auto at = [&](std::string name) { return pos(name + tag); };
            int center = side > 0 ? 0 : 16;
            RingIds opening;
            for (int j = -8; j <= 8; j++)
                opening.push_back(trunk.front()[(center + 32 + j) % 32]);
            if (side > 0)
                opening.insert(opening.end(), seam.begin(), seam.end());
            else
                opening.insert(opening.end(), seam.rbegin(), seam.rend());
            auto H = at("hip"), K = at("knee"), A = at("ankle");
            RingIds last = opening;
            auto leg = [&](P p, double x, double z, std::string name) {
                auto r = ring(p, std::min(x * pel, std::abs(p.x) - 4 * s), z * pel, name + tag,
                              -tau / 3 + (side < 0 ? tau / 2 : 0));
                join(r, last);
                last = r;
            };
            leg(mix(H, K, .21), 84, 98, "hip");
            leg(plus(mix(H, K, .42), {0, 0, 11 * s}), 77, 89, "hip");
            leg(mix(H, K, .72), 64, 71, "hip");
            leg(mix(H, K, .91), 53, 59, "hip");
            // Bracket the patella with continuous loops that turn up over
            // the front of the joint and converge at the popliteal crease.
            auto kneeBand = [&](double direction) {
                leg(plus(K, {0, direction * 19 * s, 5 * s}), 51, 56, direction > 0 ? "hip" : "knee");
                for (auto id : last)
                {
                    auto &q = v[id].p;
                    const double front = (q.z - K.z - 5 * s) / (56 * pel);
                    q.y += direction * 5 * s * front;
                    q.z += 3 * s * std::pow(std::max(0., front), 6);
                }
            };
            kneeBand(1);
            leg(plus(K, {0, 0, 7 * s}), 50, 58, "knee");
            kneeBand(-1);
            leg(mix(K, A, .10), 47, 51, "knee");
            leg(plus(mix(K, A, .34), {0, 0, -10 * s}), 59, 64, "knee");
            leg(plus(mix(K, A, .55), {0, 0, -10 * s}), 52, 59, "knee");
            leg(mix(K, A, .84), 35, 42, "knee");
            leg(A, 32, 39, "ankle");
            make_foot(last, A, side, s, tag, recipe.foot);
            auto socket = [&](int y, int offset) { return trunk[port + y][(center + 32 + offset) % 32]; };
            last.clear();
            for (int i = 4; i > -4; --i)
                last.push_back(socket(0, i));
            for (int i = 0; i < 4; ++i)
                last.push_back(socket(i, -4));
            for (int i = -4; i < 4; ++i)
                last.push_back(socket(4, i));
            for (int i = 4; i > 0; --i)
                last.push_back(socket(i, 4));
            auto S = at("shoulder"), E = at("elbow"), W = at("wrist"), hand = at("hand");
            // A continuous axillary fold between the thoracic socket and
            // deltoid. Keep the deepest point above the chest measuring plane.
            int armRow = 0;
            auto arm = [&](P p, double x, double z, std::string name, double slope = .42) {
                auto r =
                    ring(p, x * s, z * s, name + tag, -16 * tau / 24 + (side < 0 ? tau / 2 : 0), side * x * s * slope);
                if (armRow < 3)
                {
                    RingIds innerFold, outerFold;
                    for (int j = 0; j < 24; ++j)
                    {
                        double a = (j - 4) * tau / 24;
                        double medial = std::max(0., std::cos(a));
                        auto &q = v[r[j]].p;
                        q.y -= s * medial * (armRow == 0 ? 36 : armRow == 1 ? 24 : 9);
                        // The central control column sits between the
                        // pectoral and latissimus insertions. Raise only
                        // this column so the two folds still cover them.
                        const bool hollowCenter = j == 4 && armRow == 0;
                        if (hollowCenter)
                            q.y += 16 * s;
                        q.z *= 1 + .16 * medial;
                        if (!armRow)
                        {
                            // Widen the anterior and posterior lips on the trunk side.
                            auto &lip = v[last[j]].p;
                            lip.x += side * 9 * s * medial;
                            lip.y -= 5 * s * medial;
                            lip.z *= 1 + (lip.z < 0 ? .19 : .08) * medial;
                            // Separate the chest insertion from the deltoid with two
                            // continuous rings. Lift the hollow between the two lips.
                            const P start = lip, end = q;
                            const double hollow = medial * medial;
                            const double ridge = 4 * hollow * (1 - hollow);
                            auto support = [&](double t, double sag, double fullness) {
                                auto bridge = mix(start, end, t);
                                bridge.y -= s * (sag * hollow + 9 * ridge);
                                if (hollowCenter)
                                    bridge.y += 14 * s;
                                bridge.z *= 1 + fullness * medial + (bridge.z < 0 ? .12 : .04) * ridge;
                                auto id = point(bridge, "upper_chest");
                                for (size_t k = 0; k < v[id].w.size(); ++k)
                                    v[id].w[k] = (1 - t) * v[last[j]].w[k] + t * v[r[j]].w[k];
                                return id;
                            };
                            innerFold.push_back(support(.34, 11, .36));
                            outerFold.push_back(support(.70, 10, .32));
                        }
                    }
                    if (!armRow)
                    {
                        join(innerFold, last);
                        join(outerFold, innerFold);
                        last = std::move(outerFold);
                    }
                }
                ++armRow;
                join(r, last);
                last = r;
            };
            arm(plus(mix(S, E, .115), {side * 15 * s, 0, 0}), 51, 56, "shoulder", 1.07);
            arm(plus(mix(S, E, .237), {side * 16 * s, 0, 0}), 57, 62, "shoulder", .59);
            arm(plus(mix(S, E, .38), {side * 11 * s, 0, 0}), 51, 56, "shoulder");
            arm(plus(mix(S, E, .59), {side * 9 * s, 0, 0}), 48, 53, "shoulder");
            arm(mix(S, E, .82), 43, 46, "shoulder");
            arm(mix(S, E, .93), 40, 42, "shoulder");
            arm(E, 38, 40, "elbow");
            arm(mix(E, W, .12), 42, 45, "elbow");
            arm(mix(E, W, .37), 44, 46, "elbow");
            arm(mix(E, W, .74), 31, 35, "elbow");
            arm(W, 21, 28, "wrist");
            make_hand(last, W, hand, side, s, tag, recipe.hand);
        }
    }
    void refine();
    void catmull_clark();
    void finish(const BodyRecipe &recipe, const Proportions &proportions);
};

// Closed quad cage. Each edge receives exactly two face contributions.
void Cage::catmull_clark()
{
    auto faces = std::move(out.quads);
    out.quads.clear();
    out.quads.reserve(4 * faces.size());
    const size_t count = v.size();
    std::vector<Vertex> sums(count);
    std::vector<unsigned> valence(count);
    std::map<std::pair<Id, Id>, Id> edges;
    auto accumulate = [](Vertex &a, const Vertex &b, double weight) {
        a.p = plus(a.p, mul(b.p, weight));
        a.lining += weight * b.lining;
        a.oral += weight * b.oral;
        a.nasalDepth += weight * b.nasalDepth;
        for (size_t k = 0; k < a.w.size(); ++k)
            a.w[k] += weight * b.w[k];
    };
    for (const auto &q : faces)
    {
        Vertex center{};
        for (auto i : q)
            accumulate(center, v[i], .25);
        Id face = Id(v.size());
        v.push_back(center);
        std::array<Id,4> boundary{};
        for (int k = 0; k < 4; ++k)
        {
            Id a = q[k], b = q[(k+1)%4];
            auto [it, inserted] = edges.emplace(std::minmax(a,b), Id(v.size()));
            if (inserted)
            {
                Vertex e{};
                accumulate(e, v[a], .25);
                accumulate(e, v[b], .25);
                v.push_back(e);
            }
            boundary[k] = it->second;
            accumulate(v[it->second], center, .25);
            accumulate(sums[a], center, 1);
            accumulate(sums[a], v[b], 1);
            ++valence[a];
        }
        for (int k = 0; k < 4; ++k)
            out.quads.push_back({q[k],boundary[k],face,boundary[(k+3)%4]});
    }
    if (edges.size() != 2 * faces.size())
        throw std::logic_error("open quad cage");
    const double crown = pos("crown").y;
    for (size_t i = 0; i < count; ++i)
    {
        double n = valence[i];
        if (n < 3)
            throw std::logic_error("invalid quad vertex");
        Vertex next{};
        accumulate(next, v[i], (n-2)/n);
        accumulate(next, sums[i], 1/(n*n));
        if (v[i].p.y == crown)
            next.p.y = v[i].p.y;
        v[i] = next;
    }
}

void Cage::refine()
{
    catmull_clark();
    std::vector<RingIds> adjacent(v.size());
    for (auto q : out.quads)
        for (int i = 0; i < 4; i++)
            adjacent[q[i]].push_back(q[(i + 1) % 4]);
    for (int pass = 0; pass < 6; pass++)
    {
        auto next = v;
        for (Id i = 0; i < v.size(); i++)
        {
            auto &ns = adjacent[i];
            if (ns.empty())
                throw std::logic_error("unreferenced cage vertex");
            double k = .5 / ns.size();
            for (auto n : ns)
            {
                if (pass < 4 && v[i].p.y < pos("crown").y)
                {
                    next[i].p = plus(next[i].p, mul(sub(v[n].p, v[i].p), k));
                    next[i].lining += k * (v[n].lining - v[i].lining);
                    next[i].oral += k * (v[n].oral - v[i].oral);
                    next[i].nasalDepth += k * (v[n].nasalDepth - v[i].nasalDepth);
                }
                for (size_t j = 0; j < ids.size(); j++)
                    next[i].w[j] += k * (v[n].w[j] - v[i].w[j]);
            }
        }
        v.swap(next);
    }
}
struct Kernel
{
    P center;
    double radius;
    double strength;
    int side;
};
// Limit the extra stretch caused by skin weights at horizontal abduction.
// A quarter turn moves a vertex by sqrt(2) times its radius. Bound the
// weight difference relative to that travel and the rest length of each
// quad edge. Use both diagonals so the result is independent of winding.
static void relax_fold(Character &mesh, PointMm pivot, int bone, double scale)
{
    struct Sample
    {
        Id id;
        int slot;
        double weight, mobility, delta = 0;
    };
    struct Edge { int a, b; double limit; };
    std::vector<Sample> samples;
    std::vector<Edge> edges;
    std::vector<int> index(mesh.positions.size(), -1);
    auto fade = [](double t) {
        t = std::clamp(t, 0., 1.);
        return t * t * (3 - 2 * t);
    };
    auto local = [&](Id i) {
        auto p = mesh.positions[i];
        return mul(sub({1000. * p[0], 1000. * p[1], 1000. * p[2]}, pivot), 1 / scale);
    };
    for (Id i = 0; i < mesh.positions.size(); ++i)
    {
        auto p = local(i);
        if (std::abs(p.x) > 110 || p.z < -10 || p.z > 90 || p.y < -185 || p.y > 0)
            continue;
        const auto &skin = mesh.skin[i];
        for (int k = 0; k < 4; ++k)
        {
            double w = skin.weights[k];
            if (skin.joints[k] != bone || w <= 0 || w >= 1)
                continue;
            double mobility = fade(w / .08) * fade((1 - w) / .08) * fade((p.z + 8) / 28) *
                              fade((p.y + 180) / 40) * fade((-p.y - 10) / 35) * fade((80 - p.z) / 25);
            index[i] = int(samples.size());
            samples.push_back({i, k, w, mobility});
            break;
        }
    }
    for (const auto &q : mesh.quads)
        for (int k = 0; k < 4; ++k)
        {
            int a = index[q[k]];
            if (a < 0)
                continue;
            for (int j = k + 1; j < 4; ++j)
            {
                int b = index[q[j]];
                if (b < 0)
                    continue;
                auto u = local(q[k]), v = local(q[j]);
                auto d = sub(u, v);
                double travel = std::hypot(u.x + v.x, u.y + v.y) / std::sqrt(2.);
                if (travel > 1)
                    edges.push_back({a, b, 1.6 * std::sqrt(dot(d, d)) / travel});
            }
        }
    for (int pass = 0; pass < 220; ++pass)
    {
        for (auto [a, b, limit] : edges)
        {
            double diff = samples[b].weight - samples[a].weight;
            double correction = .08 * (diff - std::clamp(diff, -limit, limit));
            samples[a].delta += correction;
            samples[b].delta -= correction;
        }
        for (auto &s : samples)
        {
            s.weight = std::clamp(s.weight + s.mobility * s.delta, 0., 1.);
            s.delta = 0;
        }
    }
    for (auto &s : samples)
    {
        auto &skin = mesh.skin[s.id];
        float factor = float((1 - s.weight) / (1 - skin.weights[s.slot]));
        for (auto &w : skin.weights)
            w *= factor;
        skin.weights[s.slot] = float(s.weight);
    }
}

void Cage::finish(const BodyRecipe &recipe, const Proportions &proportions)
{
    auto normals = [&]() {
        std::vector<P> values(v.size());
        for (auto t : out.quads)
        {
            auto n = cross(sub(v[t[2]].p, v[t[0]].p), sub(v[t[3]].p, v[t[1]].p));
            for (auto i : t)
                values[i] = plus(values[i], n);
        }
        for (auto &n : values)
            n = unit(n);
        return values;
    };
    auto n = normals();
    // Fit the exterior to a compact implicit field sampled from actual loft rings.
    const double scale = recipe.dimensions.height_mm / 1750.;
    std::vector<Kernel> kernels, pressure;
    auto fieldParts = anatomy_geometry(recipe);
    for (auto &e : detail::skin_envelopes(out.skeleton))
        fieldParts.push_back(std::move(e));
    for (const auto &part : fieldParts)
    {
        if (part.tissue == Tissue::bone && part.name != "ribcage" && part.name != "pelvis" && part.name != "head_envelope")
            continue;
        auto vertex = [&](unsigned i) {
            return P{part.xyz[i * 3] * 1000., part.xyz[i * 3 + 1] * 1000., part.xyz[i * 3 + 2] * 1000.};
        };
        // Deep structures transmit a small, broad change in support when
        // edited. Embedded details have their neutral volume in the cage.
        if (part.tissue == Tissue::muscle && !part.sheetColumns)
        {
            auto gain = recipe.muscles.find(part.name);
            if (gain == recipe.muscles.end() && !part.group.empty())
                gain = recipe.muscles.find(part.group);
            if (gain != recipe.muscles.end() && gain->second != 1)
            {
                unsigned count = unsigned((part.xyz.size() / 3 - 2) / 24);
                for (unsigned ring = 0; ring < count; ring++)
                {
                    unsigned start = 1 + 24 * ring;
                    P center = mul(plus(vertex(start), vertex(start + 12)), .5);
                    double width = std::sqrt(dot(sub(vertex(start), center), sub(vertex(start), center)));
                    pressure.push_back({center, scale * (part.embedded ? 58. : 145.),
                                        width * (gain->second - 1) * .17 / count, part.name.ends_with(".L") ? 1 : -1});
                }
            }
        }
        if (part.embedded)
            continue;
        if (part.sheetColumns)
        {
            // Integrate the outer sheet directly; weight each sample by
            // represented surface area and local bundle thickness.
            unsigned w = part.sheetColumns, count = unsigned(part.xyz.size() / 6);
            for (unsigned j = 0; j + w < count; j++)
                if (j % w + 1 < w)
                {
                    auto p = vertex(j), q = vertex(j + 1), r = vertex(j + w);
                    auto area = cross(sub(q, p), sub(r, p));
                    double mm = std::abs(p.z - vertex(j + count).z);
                    double radius = 46. + mm * .65;
                    kernels.push_back({mul(plus(plus(p, q), plus(r, vertex(j + w + 1))), .25), radius,
                                       std::sqrt(dot(area, area)) * mm / (radius * radius) * .57,
                                       part.name.ends_with(".L") ? 1 : -1});
                }
            continue;
        }
        for (unsigned first = 1; first + 24 < part.xyz.size() / 3; first += 24)
        {
            P p{};
            for (unsigned j = 0; j < 24; j++)
                p = plus(p, vertex(first + j));
            p = mul(p, 1. / 24);
            double r = 0;
            for (unsigned j = 0; j < 24; j++)
            {
                P delta = sub(vertex(first + j), p);
                r += dot(delta, delta) / 24;
            }
            r = std::sqrt(r);
            // Wide, thin muscle sheets should not inflate as spheres.
            // Distribute support across the major axis of the actual ring.
            if (!part.group.empty())
            {
                auto major = sub(vertex(first), p), minor = sub(vertex(first + 6), p);
                double a = dot(major, major), b = dot(minor, minor);
                if (a < b)
                {
                    std::swap(a, b);
                    std::swap(major, minor);
                }
                if (a > 2.25 * b)
                {
                    double radius = std::sqrt(b + .12 * a);
                    for (double along : {-.62, 0., .62})
                        kernels.push_back({plus(p, mul(major, along)), radius * 1.9 + 31,
                                           radius * (along == 0 ? .19 : .14), part.name.ends_with(".L") ? 1 : -1});
                    continue;
                }
            }
            if (part.tissue == Tissue::bone)
                kernels.push_back({p, r * 1.25, 2., 0});
            else
                kernels.push_back({p, r * 1.85 + (part.tissue == Tissue::tendon ? 23 : 31), r * .36,
                                   part.name.ends_with(".L") ? 1 : -1});
        }
    }
    detail::Relief relief(out.skeleton, recipe);
    auto fat = recipe.fat;
    const auto &shape = recipe.shape;
    const detail::FootFrame footFrame(recipe.foot);
    const double maturity = 1 - detail::torso_youth(proportions.age);
    fat.try_emplace("hips", shape.hips * maturity);
    fat.try_emplace("chest", shape.chest * maturity);
    fat.try_emplace("back", shape.back);
    for (std::string tag : {".L", ".R"})
    {
        fat.try_emplace("glute" + tag, shape.glute * maturity);
        fat.try_emplace("outer_thigh" + tag, shape.outer_thigh * maturity);
    }
    auto take = [&](std::string name, double fallback = 0.) {
        auto it = fat.find(name);
        if (it == fat.end())
            return fallback;
        double value = it->second;
        if (!(value >= 0 && value <= 25))
            throw std::invalid_argument("fat outside [0,25]: " + name);
        fat.erase(it);
        return value;
    };
    // Regional gains in mm. The baseline is an artistic profile, not a body-fat percentage.
    double base = take("base", 5 * scale), abdomen = take("abdomen"), upper = take("upper_abdomen"),
           lower = take("lower_abdomen"), flanks = take("flanks"), chest = take("chest"), back = take("back"),
           hips = take("hips");
    struct LimbFat
    {
        double arm, thigh, calf, outer, inner, glute;
        int shoulder, elbow, hip, knee;
    };
    auto limb = [&](std::string tag, double extra) {
        return LimbFat{take("arm" + tag) + extra, take("thigh" + tag),       take("calf" + tag),
                       take("outer_thigh" + tag), take("inner_thigh" + tag), take("glute" + tag),
                       ids.at("shoulder" + tag),  ids.at("elbow" + tag),     ids.at("hip" + tag),
                       ids.at("knee" + tag)};
    };
    auto left = limb(".L", recipe.left.fat_mm), right = limb(".R", recipe.right.fat_mm);
    if (!fat.empty())
        throw std::invalid_argument("unknown fat region: " + fat.begin()->first);
    auto bell = [](double x, double center, double radius) {
        double t = (x - center) / radius;
        double q = std::max(0., 1 - t * t);
        return q * q;
    };
    auto y = [&](int joint) { return out.skeleton.joints.at(joint).world_mm.y; };
    double ankleY = pos("ankle.L").y;
    double waistY = pos("lumbar").y, hipY = pos("pelvis").y, chestY = pos("chest").y;
    auto layer = [&](const Vertex &vertex, P normal) {
        auto p = vertex.p;
        const auto &w = vertex.w;
        const auto &l = p.x >= 0 ? left : right;
        double front = std::max(0., normal.z), rear = std::max(0., -normal.z);
        double lateral = normal.x * (p.x >= 0 ? 1 : -1);
        double outside = std::max(0., lateral), inside = std::max(0., -lateral);
        double trunk = w[0] + w[1] + w[2] + w[3];
        // Map longitudinal profiles onto each character's own landmarks.
        double t = (p.y - waistY) / (p.y > waistY ? chestY - waistY : waistY - hipY);
        double belly = front * front *
                       ((.55 * base + .55 * abdomen + upper) * bell(t, .39, .97) +
                        (1.4 * base + abdomen + lower) * bell(t, -.49 + .19 * outside, 1.13));
        double flank = (.85 * base + .45 * abdomen + .25 * back + flanks) * bell(t, -.33, 1.15) * outside * outside *
                       (1 - .6 * front);
        double pec = (.65 * base + chest) * bell(t, 1.02, .69) * front * (.45 + .55 * outside);
        // Paired anterior pads follow the chest landmark and fade at the sternum.
        pec += 1.45 * chest * front * front * bell(std::abs(p.x) / scale, 70, 83) * bell(t, .96, .47);
        double dorsal = (.6 * base + back) * bell(t, .75, 1.42) * rear * (.42 + .58 * outside);
        double value = trunk * (belly + flank + pec + dorsal + (.32 * base + .19 * back) * rear * bell(t, -.35, 1.15));
        double x = std::abs(p.x) / scale;
        value += (trunk + w[l.hip]) * (1.5 * base + hips + l.glute) * bell(t, -1.17, 1.12) *
                 (rear * bell(x, 83, 116) + .52 * outside * bell(x, 163, 92));
        double armT = (y(l.shoulder) - p.y) / (y(l.shoulder) - y(l.elbow));
        double thighT = (y(l.hip) - p.y) / (y(l.hip) - y(l.knee));
        double calfT = (y(l.knee) - p.y) / (y(l.knee) - ankleY);
        double arm = w[l.shoulder] + w[l.elbow];
        double leg = w[l.hip] + w[l.knee];
        value += arm * (.8 * base + l.arm) * bell(armT, .54, .5) * (.23 + .68 * rear + .16 * inside);
        value += leg * ((base + l.thigh) * bell(thighT, .38, .56) * (.29 + .25 * front + .32 * rear) +
                        (.8 * base + .56 * l.thigh + l.outer) * bell(thighT, .22, .52) * outside * outside +
                        (.55 * base + .42 * l.thigh + l.inner) * bell(thighT, .34, .36) * inside * inside);
        value += leg * (.48 * base + l.calf) * bell(calfT, .4, .46) * (.12 + .65 * rear + .32 * inside);
        // Smoothly bound overlapping pads.
        return 38. * std::tanh(value / 38.);
    };
    // Filter the sampled envelope in bind space before adding local landmarks.
    // Keep the displacement separate from the cage to preserve volume and
    // seams.
    auto ramp = [](double a) {
        a = std::clamp(a, 0., 1.);
        return a * a * (3 - 2 * a);
    };
    const double shoulder = recipe.dimensions.shoulder_mm * .5;
    std::vector<double> envelope(v.size());
    // Bucket the compact kernels by height. Preserve insertion order.
    std::array<std::vector<const Kernel *>, 64> bands;
    auto bucket = [&](double y) { return std::clamp(int(y * 64 / recipe.dimensions.height_mm), 0, 63); };
    for (auto &k : kernels)
        for (int j = bucket(k.center.y - k.radius - 16); j <= bucket(k.center.y + k.radius + 16); ++j)
            bands[j].push_back(&k);
    std::vector<const Kernel *> nearby;
    for (Id i = 0; i < v.size(); i++)
    {
        auto &vertex = v[i];
        P p = vertex.p;
        nearby.clear();
        for (auto ptr : bands[bucket(p.y)])
        {
            const auto &kernel = *ptr;
            if (kernel.side * p.x < 0)
                continue;
            auto d = sub(p, kernel.center);
            double reach = kernel.radius + 16;
            if (dot(d, d) < reach * reach)
                nearby.push_back(&kernel);
        }
        double thickness = layer(vertex, n[i]);
        out.fat_mm.push_back(float(thickness));
        auto field = [&](double distance) {
            P sample = plus(p, mul(n[i], distance));
            double influence = 0;
            for (auto ptr : nearby)
            {
                const auto &kernel = *ptr;
                auto q = sub(sample, kernel.center);
                double k = 1 - dot(q, q) / (kernel.radius * kernel.radius);
                if (k > 0)
                    influence += k * k * kernel.strength;
            }
            return distance - 16 * std::tanh(influence / 16);
        };
        double lo = 0, hi = 16;
        if (field(0) < 0)
        {
            for (int step = 0; step < 14; step++)
            {
                double t = (lo + hi) * .5;
                if (field(t) > 0)
                    hi = t;
                else
                    lo = t;
            }
        }
        // Preserve clearance between opposing surfaces in the axilla and inner
        // thigh.
        const double side = std::abs(p.x);
        double socket = ramp((side / shoulder - .42) / .24) * ramp((1.22 - side / shoulder) / .32) *
                        ramp((p.y / recipe.dimensions.height_mm - .60) / .09) *
                        ramp((.80 - p.y / recipe.dimensions.height_mm) / .055);
        for (auto &pad : pressure)
        {
            if (pad.side * p.x < 0)
                continue;
            auto delta = sub(p, pad.center);
            double w = std::max(0., 1 - dot(delta, delta) / (pad.radius * pad.radius));
            lo += pad.strength * w * w;
        }
        envelope[i] = (lo + thickness) * (1 - .94 * socket) * ramp((recipe.dimensions.height_mm - p.y) / 24);
        // The axillary hollow faces the arm. Keep soft tissue over the
        // costal sheets and serratus on the thoracic side of the fold.
        const double thorax = ramp((std::copysign(1., p.x) * n[i].x - .08) / .45);
        const double ribs = ramp((p.y / recipe.dimensions.height_mm - .62) / .045) *
                            ramp((.708 - p.y / recipe.dimensions.height_mm) / .035);
        // The last serratus slip crosses the lower axillary fold. Support
        // the lateral wall locally without moving the arm-facing surface.
        double lowerSlip=bell(p.y / recipe.dimensions.height_mm,.668,.032)*bell(p.z/scale,-11,46);
        envelope[i] += (7+4*lowerSlip) * scale * socket * thorax * ribs;
        envelope[i] += recipe.definition * relief.offset(p, n[i], thickness) * (1 - .45 * socket);
    }
    if (recipe.detailed)
    {
        struct Edge
        {
            Id a, b;
            double weight;
        };
        std::vector<Edge> edges;
        std::vector<double> total(v.size()), delta(v.size());
        for (auto q : out.quads)
            for (int k = 0; k < 4; ++k)
            {
                auto a = q[k], b = q[(k + 1) % 4];
                if (a > b)
                    continue;
                auto p = v[a].p;
                auto other = v[b].p;
                if (std::max(p.y, other.y) < 210 * scale || std::min(p.y, other.y) > 1450 * scale ||
                    std::min(std::abs(p.x), std::abs(other.x)) > 330 * scale)
                    continue;
                auto d = sub(p, v[b].p);
                double weight = std::max(0., dot(n[a], n[b])) / (1 + dot(d, d) / (100 * scale * scale));
                edges.push_back({a, b, weight});
                total[a] += weight;
                total[b] += weight;
            }
        for (size_t i = 0; i < v.size(); ++i)
        {
            auto p = v[i].p;
            double blend = ramp((p.y / scale - 210) / 45) * ramp((1450 - p.y / scale) / 65) *
                           ramp((330 - std::abs(p.x) / scale) / 50);
            if (total[i] > 0)
                total[i] = .65 * blend / total[i];
        }
        for (int pass = 0; pass < 10; ++pass)
        {
            std::fill(delta.begin(), delta.end(), 0.);
            for (auto [a, b, w] : edges)
            {
                double change = w * (envelope[b] - envelope[a]);
                delta[a] += change;
                delta[b] -= change;
            }
            for (size_t i = 0; i < v.size(); ++i)
                if (total[i] > 0)
                    envelope[i] += delta[i] * total[i];
        }
    }
    std::vector<std::pair<Id, double>> jawWeights;
    for (Id i = 0; i < v.size(); ++i)
    {
        auto &vertex = v[i];
        P p = vertex.p;
        const double side = std::abs(p.x);
        double shift = envelope[i];

        if (p.x * n[i].x < 0 && p.y < pos("pelvis").y)
            shift = std::min(shift, .32 * side / std::abs(n[i].x));
        vertex.p = plus(p, mul(n[i], shift * (1 - vertex.lining)));
        // Increase depth without narrowing the clearance to the upper arm.
        const double flank = std::abs(vertex.p.x) / shoulder;
        const double level = vertex.p.y / recipe.dimensions.height_mm;
        const double rear = bell(flank, .64, .25) * bell(level, .711, .055);
        const double front = bell(flank, .72, .22) * bell(level, .714, .041);
        vertex.p.z += scale * (18 * front * ramp((vertex.p.z / scale - 8) / 32) -
                               14 * rear * ramp((-vertex.p.z / scale - 10) / 40));
        // Seat the subdivided sole on the floor without pinning isolated
        // control points. The transition has zero slope at contact.
        if (vertex.p.y < 5 * scale)
        {
            double t = std::clamp((vertex.p.y / scale - 1.5) / 3.5, 0., 1.);
            vertex.p.y = scale * t * t * (11.5 - 6.5 * t);
        }
        if (recipe.detailed)
        {
            Vec3 color{1, 1, 1};
            double jawWeight = 0;
            detail::sculpt(vertex.p, out.skeleton, recipe, scale, color, vertex.lining, vertex.oral,
                           detail::cartoon_amount(proportions.style), jawWeight);
            if (recipe.face.jaw_open > 0 && jawWeight > 0)
                jawWeights.emplace_back(i, jawWeight);
            if (recipe.face.eye_colors)
            {
                // Follow the recessed rings through subdivision. A projected
                // shadow also darkens the wing and misses the folded lining.
                if (vertex.nasalDepth > 0)
                {
                    const double density = 3.6 - 1.5 * detail::cartoon_amount(proportions.style);
                    const float transmission = float(std::exp(-density * vertex.nasalDepth));
                    for (auto &channel : color)
                        channel *= transmission;
                }
                out.colors.push_back(color);
            }
        }
        out.positions.push_back(vec(mul(vertex.p, .001)));
        // A fixed number of ring-blur passes alone overconcentrates weight at
        // hinges. Transfer between adjacent bones in a physical distance band
        // around the pivot.
        for (const auto &tag : {".L", ".R"})
        {
            auto hinge = [&](std::string upper, std::string lower, double width, double offset = 0.) {
                upper += tag;
                lower += tag;
                double t = .5 + (pos(lower).y - vertex.p.y - offset) / (2 * width);
                auto &a = vertex.w[ids.at(upper)];
                auto &b = vertex.w[ids.at(lower)];
                double sum = a + b;
                if (sum <= 0)
                    return;
                t = std::clamp(t, 0., 1.);
                double weight = t * t * (3 - 2 * t);
                a = sum * (1 - weight);
                b = sum * weight;
            };
            hinge("shoulder", "elbow", 114 * scale);
            // Keep the patella closer to the femur during flexion. The back
            // of the joint needs a broader blend to avoid pinching the calf.
            const double girth = recipe.dimensions.hip_mm / 980.;
            const double anterior = ramp(((vertex.p.z - pos("knee" + std::string(tag)).z) / girth + 20) / 60);
            hinge("hip", "knee", (148 - 43 * anterior) * girth, 12 * anterior * scale);
        }
        // Distribute ankle and upper chest anchors into the foot and collar.
        std::string suffix = p.x >= 0 ? ".L" : ".R";
        auto share = [&](std::string from, std::string to, double amount) {
            double mass = vertex.w[ids.at(from)] * amount;
            vertex.w[ids.at(from)] -= mass;
            vertex.w[ids.at(to)] += mass;
        };
        const double along = footFrame.neutral(p.z / scale);
        if (recipe.toe_joints && p.y < 160 * scale)
        {
            // Subdivision can spread a digit's influence across the web.
            // Return that weight to the common metatarsal parent before
            // packing the four strongest influences.
            const double lateral = (side / scale - 89) / footFrame.breadth(along);
            auto &shared = vertex.w[ids.at("ankle" + suffix)];
            for (int k = 0; k < 5; ++k)
            {
                const double edge = std::min(lateral - footFrame.bounds[k], footFrame.bounds[k + 1] - lateral);
                const double keep = ramp(edge / 1.5) * ramp((along - footFrame.base(lateral)) / 5.);
                for (int j = 0; j < footFrame.segments(k); ++j)
                {
                    auto &weight = vertex.w[ids.at(footFrame.joint(k, j, suffix))];
                    shared += weight * (1 - keep);
                    weight *= keep;
                }
            }
        }
        share("ankle" + suffix, "toe" + suffix, ramp((along - 45) / 95));
        // Share the sagittal seam between both hips. Narrow the transition
        // where the two thighs separate below the pelvis.
        const auto hipPivot = pos("hip" + suffix);
        const double below = (hipPivot.y - vertex.p.y) / scale;
        if (below > -290 && below < 340)
        {
            const double depth = vertex.p.z / scale;
            const double width = 3 + 43 * (1 - ramp((below - 85) / 175));
            const double leftWeight = ramp(.5 + vertex.p.x / (2 * width * scale));
            const double flex = ramp(.5 + (below - 10 - .20 * depth) / 480);
            share("hip.L", "pelvis", 1.);
            share("hip.R", "pelvis", 1.);
            const double mass = vertex.w[ids.at("pelvis")] * flex;
            vertex.w[ids.at("pelvis")] -= mass;
            vertex.w[left.hip] += mass * leftWeight;
            vertex.w[right.hip] += mass * (1 - leftWeight);
        }
        share("upper_chest", "clavicle" + suffix,
              .68 * ramp((side / shoulder - .12) / .42) * ramp((p.y / recipe.dimensions.height_mm - .73) / .06));
        // The superior deltoid wraps over the shoulder pivot. Anchor the
        // medial cap to the collar so abduction does not roll it into the neck.
        const auto pivot = pos("shoulder" + suffix);
        const double height = (p.y - pivot.y) / scale;
        // Keep the lateral deltoid with the humerus as it rises. A
        // uniform collar weight flattens the outer cap during abduction.
        const double lateralCap = ramp(((side - std::abs(pivot.x)) / scale + 8) / 94) *
                                  ramp((50 - height) / 55) * ramp((height + 150) / 130);
        const double collar = .58 * ramp((height + 135) / 195);
        // Taper the correction at both ends of the blend to avoid
        // collapsing the superior strip when the arm reaches horizontal.
        share("shoulder" + suffix, "clavicle" + suffix,
              collar * (1 - .46 * lateralCap * (1 - collar)));
        SkinWeight skin;
        double total = 0;
        for (int j = 0; j < 4; j++)
        {
            auto it = std::max_element(vertex.w.begin(), vertex.w.end());
            if (*it <= 0)
                break;
            skin.joints[j] = std::uint16_t(it - vertex.w.begin());
            total += *it;
            skin.weights[j] = float(*it);
            *it = 0;
        }
        for (float &weight : skin.weights)
            weight = float(weight / total);
        out.skin.push_back(skin);
    }
    // Blend the outer trochanter into the thigh before enforcing girths.
    if (shape.pelvic_flare != 0)
    {
        std::vector<std::vector<Id>> adjacent(v.size());
        for (auto q : out.quads)
            for (int k = 0; k < 4; ++k)
                adjacent[q[k]].push_back(q[(k + 1) % 4]);
        std::vector<P> next(v.size());
        for (int pass = 0; pass < 6; ++pass)
        {
            for (Id i = 0; i < v.size(); ++i)
            {
                auto p = v[i].p;
                double weight = .75 * std::abs(shape.pelvic_flare) *
                                bell(p.y, pos("hip.L").y - 20 * scale, 145 * scale) *
                                bell(std::abs(p.x), 175 * scale, 100 * scale);
                P sum{};
                for (auto j : adjacent[i])
                    sum = plus(sum, v[j].p);
                next[i] = mix(p, mul(sum, 1. / adjacent[i].size()), weight);
            }
            for (Id i = 0; i < v.size(); ++i)
                out.positions[i] = vec(mul(v[i].p = next[i], .001));
        }
    }
    // Relax girths on the subdivided surface while protecting limb vertices.
    const auto &d = recipe.dimensions;
    double target[] = {d.chest_mm, d.waist_mm, d.hip_mm};
    double levels[] = {pos("upper_chest").y, pos("chest").y, pos("lumbar").y, pos("pelvis").y,
                       pos("hip.L").y - (recipe.detailed ? 175 : 24) * scale};
    constexpr int girthPasses = 18;
    for (int pass = 0; pass < girthPasses; ++pass)
    {
        auto measured = measure_girths(out);
        double delta[5] = {}, error = 0;
        for (int j = 0; j < 3; j++)
        {
            error = std::max(error, std::abs(target[j] - measured[j]));
            delta[j + 1] = std::clamp(target[j] / measured[j] - 1., -.06, .06);
        }
        if (error < .03)
            break;
        if (pass + 1 == girthPasses)
            throw std::invalid_argument("unable to fit trunk sections");
        for (Id i = 0; i < v.size(); i++)
        {
            auto &p = v[i].p;
            if (p.y >= levels[0] || p.y <= levels[4])
                continue;
            double mask = 0;
            for (int k = 0; k < 4; k++)
            {
                auto joint = out.skin[i].joints[k];
                if (joint < 4 || (recipe.detailed && (joint == left.hip || joint == right.hip)))
                    mask += out.skin[i].weights[k];
            }
            int j = 0;
            while (j < 3 && p.y < levels[j + 1])
                ++j;
            double t = (levels[j] - p.y) / (levels[j] - levels[j + 1]);
            t = t * t * (3 - 2 * t);
            double change =
                mask * (1. - .28 * std::tanh(out.fat_mm[i] / 16.)) * ((1 - t) * delta[j] + t * delta[j + 1]);
            double chest = std::clamp((p.y - levels[2]) / (levels[1] - levels[2]), 0., 1.);
            // Preserve the posterior axillary fold during chest reduction.
            if (change < 0)
                change *= 1 - .78 * ramp((-p.z / scale - 15) / 40) * bell(std::abs(p.x) / shoulder, .62, .28) *
                                  bell(p.y / d.height_mm, .71, .055);
            p.x *= 1 + change * (1 - .65 * chest);
            p.z *= 1 + change * (1 + .65 * chest);
            out.positions[i] = vec(mul(p, .001));
        }
    }
    detail::FaceShapeMap faceMap(recipe, proportions);
    // Locate the underside of the sculpted chin before jaw rotation.
    // Subdivision and jaw fullness change its height relative to the cage.
    const double headLength = .134 * recipe.dimensions.height_mm;
    double chinDepth = 0;
    for (auto &vertex : v)
    {
        auto &p = vertex.p;
        p = faceMap(p);
        const double depth = recipe.dimensions.height_mm - p.y;
        if (std::abs(p.x) < .04 * headLength && p.z > .30 * headLength && depth < 1.06 * headLength)
            chinDepth = std::max(chinDepth, depth);
    }
    // Translate the whole pad with a smooth falloff into the throat and
    // jaw sides. Bound the correction on extreme custom face shapes.
    const double adjustment = std::clamp(chinDepth - headLength, -3 * scale, 3 * scale);
    for (size_t i = 0; i < v.size(); ++i)
    {
        auto &p = v[i].p;
        const double depth = (recipe.dimensions.height_mm - p.y) / scale;
        if (depth > 200 && depth < 268)
            p.y += adjustment * ramp((depth - 200) / 23) * ramp((268 - depth) / 22) *
                   ramp((p.z / scale - 46) / 24) * ramp((52 - std::abs(p.x) / scale) / 36);
        out.positions[i] = vec(mul(p, .001));
    }
    // Rotate the shaped jaw. Applying the chin pad in posed space would
    // resculpt the descending lower lip and leave the chin behind.
    for (auto [i, weight] : jawWeights)
    {
        auto &p = v[i].p;
        double angle = recipe.face.jaw_open * weight * 14 * std::numbers::pi / 180;
        double dy = p.y - (recipe.dimensions.height_mm - 136 * scale), dz = p.z - 13 * scale;
        // The soft floor of the mouth follows the descending jaw but
        // slides over the throat. Fade posterior motion before the neck.
        double slide = ramp((94 - p.z / scale) / 56) * ramp((-dy / scale - 72) / 26);
        p.y += dy * (std::cos(angle) - 1) - (dz + 32 * scale * slide) * std::sin(angle);
        p.z += (1 - .9 * slide) * (dy * std::sin(angle) + dz * (std::cos(angle) - 1));
        out.positions[i] = vec(mul(p, .001));
    }
    if (proportions != Proportions{})
    {
        auto styled = recipe;
        styled.proportions = proportions;
        detail::ProportionMap map(styled);
        map.apply(out.skeleton);
        for (size_t i = 0; i < v.size(); ++i)
        {
            v[i].p = map(v[i].p);
            out.positions[i] = vec(mul(v[i].p, .001));
        }
    }
    // Spread the pectoral insertion across a physical band on the
    // fitted mesh. Preserve both anchors and the posterior fold.
    if (recipe.detailed)
    {
        const double unit = out.skeleton.at("crown").world_mm.y / 1750.;
        for (const auto &tag : {".L", ".R"})
        {
            const std::string name = "shoulder" + std::string(tag);
            const auto pivot = out.skeleton.at(name).world_mm;
            const auto bone = ids.at(name);
            for (size_t i = 0; i < v.size(); ++i)
            {
                const auto d = mul(sub(v[i].p, pivot), 1 / unit);
                if (d.z <= 3 || d.z >= 82 || d.y <= -145 || d.y >= -38 || std::abs(d.x) >= 75)
                    continue;
                auto &skin = out.skin[i];
                for (int k = 0; k < 4; ++k)
                {
                    if (skin.joints[k] != bone)
                        continue;
                    const double w = skin.weights[k];
                    if (w <= 0 || w >= 1)
                        break;
                    const double x = pivot.x > 0 ? d.x : -d.x;
                    const double blend = ramp((d.z - 3) / 22) * ramp((82 - d.z) / 24) *
                                         ramp((d.y + 145) / 45) * ramp((-d.y - 38) / 38) *
                                         ramp((x + 75) / 28) * ramp((53 - x) / 28) *
                                         ramp(w / .2) * ramp((1 - w) / .24);
                    const double next = std::lerp(w, ramp((x + 34) / 61), .63 * blend);
                    for (auto &value : skin.weights)
                        value *= float((1 - next) / (1 - w));
                    skin.weights[k] = float(next);
                    break;
                }
            }
            relax_fold(out, pivot, bone, unit);
        }
    }
    for (auto normal : normals())
        out.normals.push_back(vec(normal));
}
#include "eye_rig.inl"
} // namespace
std::array<double, 3> measure_girths(const Character &m)
{
    std::array<double, 3> result{};
    int index = 0;
    for (auto name : {"chest", "lumbar", "pelvis"})
    {
        double h = m.skeleton.at(name).world_mm.y + .01;
        double length = 0;
        auto section = [&](const auto &f)
        {
            P hit[4];
            int count = 0;
            for (size_t k = 0; k < f.size(); k++)
            {
                auto a = m.positions.at(f[k]), b = m.positions.at(f[(k + 1) % f.size()]);
                double y = a[1] * 1000., z = b[1] * 1000.;
                if ((y < h) == (z < h))
                    continue;
                double t = (h - y) / (z - y);
                hit[count++] = {a[0] + t * (b[0] - a[0]), 0, a[2] + t * (b[2] - a[2])};
            }
            if (!count)
                return;
            double trunk = 0;
            for (auto id : f)
                for (int k = 0; k < 4; k++)
                    if (m.skin.at(id).joints[k] < 4)
                        trunk += m.skin[id].weights[k];
            if (trunk > .5 * f.size())
                for (int i = 0; i < count; i += 2)
                    length += 1000 * std::hypot(hit[i].x - hit[i+1].x, hit[i].z - hit[i+1].z);
        };
        if (m.quads.empty())
            for (const auto &f : m.triangles)
                section(f);
        else
            for (const auto &f : m.quads)
                section(f);
        result[index++] = length;
    }
    return result;
}
// Use only the unrelieved subdivision cage. Calling finish here would
// recursively request the muscle geometry this guide is used to place.
std::vector<PointMm> detail::trunk_guide(const BodyRecipe &recipe, const Skeleton &rig)
{
    Cage cage(rig);
    cage.construct(recipe);
    cage.refine();
    std::vector<PointMm> guide;
    double lower = rig.at("hip.L").world_mm.y, upper = rig.at("head").world_mm.y;
    for (const auto &v : cage.v)
        if (v.p.y >= lower && v.p.y <= upper)
            guide.push_back(v.p);
    return guide;
}
QuadCage control_cage(const BodyRecipe &recipe)
{
    auto base = recipe;
    base.proportions = {};
    Cage cage(evaluate_body(base).skeleton);
    cage.construct(base);
    QuadCage result;
    detail::ProportionMap map(recipe);
    detail::FaceShapeMap faceMap(recipe,recipe.proportions);
    for (const auto &v : cage.v)
        result.positions.push_back(vec(mul(map(faceMap(v.p)), .001)));
    result.quads = std::move(cage.out.quads);
    return result;
}
void bind_scapulae(Character &m)
{
    if (m.positions.size() != m.skin.size() || m.skeleton.joints.size() > 65534)
        throw std::invalid_argument("invalid shoulder bind streams");
    for (const auto &joint : m.skeleton.joints)
        if (joint.name == "scapula.L" || joint.name == "scapula.R")
            throw std::invalid_argument("scapulae already bound");
    for (const auto &weights : m.skin)
        for (const auto id : weights.joints)
            if (id >= m.skeleton.joints.size())
                throw std::invalid_argument("invalid shoulder skin index");
    auto &rig = m.skeleton;
    const auto parent = int(&rig.at("upper_chest") - rig.joints.data());
    const double scale = rig.at("crown").world_mm.y / 1750.;
    auto ramp = [](double t) {
        t = std::clamp(t, 0., 1.);
        return t * t * (3 - 2 * t);
    };
    for (int side : {1, -1})
    {
        const auto rest = shoulder_pose(rig, side > 0 ? Side::left : Side::right, 0).rest;
        const auto pivot = rest.acromion;
        const auto joint = std::uint16_t(rig.joints.size());
        rig.joints.push_back({side > 0 ? "scapula.L" : "scapula.R", parent,
                              sub(pivot, rig.joints[parent].world_mm), pivot});
        for (size_t i = 0; i < m.positions.size(); ++i)
        {
            auto p = m.positions[i];
            const double x = side * p[0] * 1000 / scale;
            const double down = (pivot.y - p[1] * 1000) / scale;
            const double medial = side * pivot.x / scale - x;
            // Follow the blade towards its inferior angle, fading before
            // the spine, axillary fold and posterior deltoid.
            double weight = .38 * ramp((x - 14) / 50) * ramp((-p[2] * 1000 / scale - 34) / 45) *
                            ramp((down + 12) / 65) * ramp((200 - down) / 90) *
                            ramp((medial - .33 * down) / 55) * ramp((145 - medial) / 55);
            if (weight <= 0)
                continue;
            auto &skin = m.skin[i];
            // Merge the weakest torso anchor into the strongest one.
            // Dropping a moving arm influence at the mask boundary
            // introduces a visible step as the shoulder rises.
            int slot = -1, anchor = -1;
            for (int k = 0; k < 4; ++k)
            {
                const auto &name = rig.joints[skin.joints[k]].name;
                if (skin.weights[k] && name != "chest" && name != "upper_chest" && name != "lumbar" &&
                    name != "neck" && name != "pelvis")
                    continue;
                if (slot < 0 || skin.weights[k] < skin.weights[slot])
                    slot = k;
                if (anchor < 0 || skin.weights[k] >= skin.weights[anchor])
                    anchor = k;
            }
            if (slot < 0 || (slot == anchor && skin.weights[slot]))
                continue;
            skin.weights[anchor] += skin.weights[slot];
            for (auto &w : skin.weights)
                w = float(w * (1 - weight));
            skin.joints[slot] = joint;
            skin.weights[slot] = float(weight);
        }
    }
}
Character build_character(const BodyRecipe &recipe)
{
    const auto &f = recipe.face;
    if (f.focus_mm != 0 && !(f.eye_joints && std::isfinite(f.focus_mm) && f.focus_mm >= 150))
        throw std::invalid_argument("finite focus requires eye joints and a distance of at least 150 mm");
    if (!(std::abs(f.gaze_yaw) <= 30 && std::abs(f.gaze_pitch) <= 18))
        throw std::invalid_argument("gaze outside yaw +/-30 or pitch +/-18 degrees");
    if (!(f.tongue_lift >= 0 && f.tongue_lift <= 1))
        throw std::invalid_argument("tongue lift outside [0,1]");
    if (!(f.left_brow >= 0 && f.left_brow <= 1 && f.right_brow >= 0 && f.right_brow <= 1))
        throw std::invalid_argument("brow lifts outside [0,1]");
    if (!(f.smile >= 0 && f.smile <= 1))
        throw std::invalid_argument("smile outside [0,1]");
    if (!(f.jaw_open >= 0 && f.jaw_open <= 1))
        throw std::invalid_argument("jaw opening outside [0,1]");
    if (!(f.left_open >= 0 && f.left_open <= 1 && f.right_open >= 0 && f.right_open <= 1 &&
          f.smile_squint >= 0 && f.smile_squint <= 1))
        throw std::invalid_argument("eyelid opening outside [0,1]");
    if (!(f.eye_spacing >= .9 && f.eye_spacing <= 1.1 && f.eye_width >= .85 && f.eye_width <= 1.15 &&
          f.nose_projection >= .5 && f.nose_projection <= 1.5 && f.mouth_width >= .8 && f.mouth_width <= 1.2))
        throw std::invalid_argument("invalid facial proportions");
    if (!(recipe.definition >= 0 && recipe.definition <= 1.5))
        throw std::invalid_argument("definition outside [0,1.5]");
    auto base = recipe;
    base.proportions = {};
    base.face.eye_colors |= f.buzz_cut;
    base.detailed |= f.left_brow != 0 || f.right_brow != 0 || f.smile != 0 || f.eye_joints || f.jaw_open != 0 || f.tongue_lift != .5 || base.face.eye_colors || f.left_open != 1 || f.right_open != 1 ||
                     f.gaze_yaw != 0 || f.gaze_pitch != 0;
    Cage cage(evaluate_body(base).skeleton);
    cage.out.hand = recipe.hand;
    cage.construct(base);
    cage.refine();
    if (base.detailed)
    {
        cage.catmull_clark();
        cage.catmull_clark();
    }
    cage.finish(base, recipe.proportions);
    if (f.eye_joints)
        build_eyes(cage, f, detail::cartoon_amount(recipe.proportions.style));
    if (recipe.scapula_joints)
        bind_scapulae(cage.out);
    for (auto [a,b,c,d] : cage.out.quads)
    {
        cage.out.triangles.push_back({a,b,d});
        cage.out.triangles.push_back({b,c,d});
    }
    return std::move(cage.out);
}
} // namespace avatelier
