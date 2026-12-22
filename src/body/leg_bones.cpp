#include "axial.hpp"
#include "reference_tables.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace avatelier
{
namespace
{
using P = PointMm;
double smooth(double t)
{
    t = std::clamp(t, 0., 1.);
    return t * t * (3 - 2 * t);
}
template <class Fit>
AnatomyPart fitted(std::string name, const detail::IntMesh &source, bool mirror, Fit fit)
{
    AnatomyPart mesh{name, Tissue::bone, {}, {}};
    mesh.xyz.reserve(3 * source.xyz.size());
    mesh.triangles.reserve(source.faces.size());
    for (const auto &v : source.xyz)
    {
        auto p = fit(P{v[0] * .01, v[1] * .01, v[2] * .01});
        for (double d : {mirror ? -p.x : p.x, p.y, p.z})
            mesh.xyz.push_back(float(d * .001));
    }
    for (const auto &t : source.faces)
        mesh.triangles.push_back({unsigned(t[0]), unsigned(t[mirror ? 2 : 1]), unsigned(t[mirror ? 1 : 2])});
    return mesh;
}
} // namespace
void detail::pelvic_bones(std::vector<AnatomyPart> &out, P hip, double scale, double halfWidth, double flare)
{
    // Share the midline warp between the sacrum and both innominates.
    // At the socket, translate the entire rim with the fitted femoral head.
    const auto &leg = detail::leg_table();
    const double centre = 78.41, shift = hip.x / scale - centre;
    auto frame = [&](P p) {
        double side = p.x < 0 ? -1 : 1;
        double x = std::abs(p.x);
        double wing = smooth((x - 94) / (131.73 - 94)) * smooth((p.y - 32) / 45);
        double delta = shift * smooth(x / 49.);
        delta += wing * (halfWidth - 131.73 - (90 - centre) + 12 * flare);
        return P{side * (x + delta) * scale, hip.y + (p.y - 10 * wing * flare) * scale, p.z * scale};
    };
    out.push_back(fitted("sacrum", leg.sacrum, false, [&](P p) {
        p.x *= .92;
        return frame(p);
    }));
    for (bool left : {true, false})
        out.push_back(fitted(left ? "hip_bone.L" : "hip_bone.R", leg.pelvis, !left, [&](P p) {
            double r = std::hypot(p.x - centre, p.y, p.z);
            double gain = 1 + 3.3 * smooth((35 - r) / 12) / r;
            // Relieve only the anterosuperior rim swept by the neck in deep flexion.
            double relief = smooth(1 - std::hypot(p.x - centre - 4, p.y - 15, p.z - 25) / 30);
            return frame({centre + (p.x - centre) * gain - 8 * relief, p.y * gain + 4 * relief, p.z * gain + relief});
        }));
}

void detail::shin_bones(std::vector<AnatomyPart> &out, P knee, P ankle, double scale, bool left)
{
    const auto &leg = detail::leg_table();
    std::string tag = left ? ".L" : ".R";
    double sign = left ? 1 : -1;
    // Both bones share the same displacement field at every cross section.
    auto map = [&](P p) {
        double t = smooth((-p.y - 64) / 210);
        return P{sign * knee.x + p.x * scale + t * (sign * (ankle.x - knee.x) - 5 * scale),
                 knee.y + (p.y - 1) * scale + t * (ankle.y - knee.y + 337.7 * scale),
                 knee.z + p.z * scale + t * (ankle.z - knee.z + 6 * scale)};
    };
    out.push_back(fitted("tibia" + tag, leg.tibia, !left, map));
    out.push_back(fitted("fibula" + tag, leg.fibula, !left, [&](P p) {
        p.x += 3;
        p.z -= 3;
        return map(p);
    }));
}
} // namespace avatelier
