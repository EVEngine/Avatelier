#include "avatelier/body/slide.hpp"
#include "avatelier/body/shoulder.hpp"
#include "avatelier/body/tissue_field.hpp"
#include "body_layers.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace avatelier
{
namespace
{
Vec3 add(Vec3 a, Vec3 b, double s = 1)
{
    for (int k = 0; k < 3; k++)
        a[k] += float(b[k] * s);
    return a;
}
double dot(Vec3 a, Vec3 b)
{
    return double(a[0]) * b[0] + double(a[1]) * b[1] + double(a[2]) * b[2];
}
Vec3 face(const Character &m, std::array<unsigned, 3> f)
{
    auto a = m.positions[f[0]], b = add(m.positions[f[1]], a, -1), c = add(m.positions[f[2]], a, -1);
    return {b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]};
}
double smooth(double x)
{
    x = std::clamp(x, 0., 1.);
    return x * x * (3 - 2 * x);
}
} // namespace
// Shared fascia smoothing and thickness-dependent skin response.
void detail::diffuse_interface(const Character &posed, ShoulderSkin &result, const std::vector<double> &mask,
                       double scale, std::vector<Vec3> *slide, std::vector<Vec3> *outerSlide,
                       std::vector<Vec3> &innerRest)
{
    auto &[skin, inner, drive, shift] = result;
    auto count = posed.positions.size();
    // Screened diffusion across the surface. Thicker fat spreads load farther.
    shift = drive;
    std::vector<double> sums(count), weights(count);
    for (int pass = -3; pass < 6; ++pass)
    {
        std::fill(sums.begin(), sums.end(), 0.);
        std::fill(weights.begin(), weights.end(), 0.);
        for (auto f : posed.triangles)
            for (int j = 0; j < 3; j++)
            {
                auto i = f[j], k = f[(j + 1) % 3];
                auto e = add(posed.positions[i], posed.positions[k], -1);
                double w = 1. / std::max(4. * scale * scale, 1e6 * dot(e, e));
                sums[i] += w * shift[k];
                sums[k] += w * shift[i];
                weights[i] += w;
                weights[k] += w;
            }
        for (size_t i = 0; i < count; ++i)
        {
            // Average the contact footprint before the thickness-dependent
            // passes to soften changes of nearest muscle at sheet boundaries.
            if (pass < 0)
            {
                double r = 32 * scale * scale;
                shift[i] = (drive[i] + mask[i] * r * sums[i]) / (1 + r * weights[i]);
                continue;
            }
            double h = posed.fat_mm[i], r = .3 * h * h;
            double u = (drive[i] / (1 + .035 * h / scale) + mask[i] * r * sums[i]) / (1 + r * weights[i]);
            shift[i] = std::clamp(u, drive[i] - .4 * h, drive[i] + .4 * h);
        }
        if (pass == -1)
            drive = shift;
    }
    // An anchored membrane damps tangential drag across neighbouring
    // samples. Reproject onto each tangent plane after every Jacobi pass.
    if (slide)
    {
        auto load = *slide;
        std::vector<Vec3> accumulated(count);
        for (int pass = 0; pass < 5; pass++)
        {
            std::fill(accumulated.begin(), accumulated.end(), Vec3{});
            for (auto f : posed.triangles)
                for (int j = 0; j < 3; j++)
                {
                    auto i = f[j], k = f[(j + 1) % 3];
                    auto e = add(posed.positions[i], posed.positions[k], -1);
                    double w = 1. / std::max(4. * scale * scale, 1e6 * dot(e, e));
                    accumulated[i] = add(accumulated[i], (*slide)[k], w);
                    accumulated[k] = add(accumulated[k], (*slide)[i], w);
                }
            for (size_t i = 0; i < count; i++)
            {
                double r = 40 * scale * scale;
                auto v = add(load[i], accumulated[i], mask[i] * r);
                v = add(v, posed.normals[i], -dot(v, posed.normals[i]));
                (*slide)[i] = add({}, v, 1. / (1 + r * weights[i]));
            }
        }
    }
    if (slide)
    {
        innerRest.resize(count);
        outerSlide->resize(count);
        // Send part of each compressed patch's displaced volume to
        // neighbouring skin vertices. Convert via lumped surface areas.
        std::vector<double> area(count), flux(count);
        for (auto f : posed.triangles)
        {
            auto n = face(posed, f);
            double a = std::sqrt(dot(n, n)) / 6.;
            for (auto i : f)
                area[i] += a;
        }
        for (auto f : posed.triangles)
            for (int j = 0; j < 3; ++j)
            {
                auto i = f[j], k = f[(j + 1) % 3];
                auto e = add(posed.positions[i], posed.positions[k], -1);
                double w = 1. / std::max(4. * scale * scale, 1e6 * dot(e, e));
                auto load = [&](unsigned id) {
                    return weights[id] > 0 ? area[id] * std::max(0., drive[id] - shift[id]) / weights[id] : 0.;
                };
                double transfer = .45 * w * (load(i) - load(k));
                flux[i] -= transfer;
                flux[k] += transfer;
            }
        for (size_t i = 0; i < count; ++i)
        {
            double h = posed.fat_mm[i];
            innerRest[i] = add(posed.positions[i], posed.normals[i], -.001 * h);
            if (area[i] > 0)
                shift[i] = std::clamp(shift[i] + flux[i] / area[i], drive[i] - .4 * h, drive[i] + .4 * h);
            // The fascial side is entrained more strongly than the skin.
            double compression = h > 0 ? std::clamp((drive[i] - shift[i]) / h, 0., .4) : 0.;
            double shear = 1. / (1. + .09 * h / scale * (1. - compression));
            auto &drag = (*outerSlide)[i];
            drag = add({}, (*slide)[i], shear);
        }
    }
}

static void diffuse_layers(const Character &posed, ShoulderSkin &result, const std::vector<double> &mask, double scale,
                           std::vector<Vec3> *slide = nullptr, std::vector<Vec3> *outerSlide = nullptr,
                           const TissueField *restField = nullptr, const TissueField *currentField = nullptr)
{
    auto &[skin, inner, drive, shift] = result;
    auto count = posed.positions.size();
    std::vector<Vec3> innerRest;
    detail::diffuse_interface(posed,result,mask,scale,slide,outerSlide,innerRest);
    if (slide)
    {
        for (size_t i=0;i<count;++i)
        {
            double h=posed.fat_mm[i];
            auto &drag=(*outerSlide)[i];
            auto mm = [](Vec3 v) { return PointMm{1000. * v[0], 1000. * v[1], 1000. * v[2]}; };
            auto p = posed.positions[i], n = posed.normals[i];
            double clearance = std::min(0., restField->sample(mm(p), .01).distance_mm);
            // Check the actual outer surface after diffusion. Retain authored
            // overlaps but prevent newly loaded bellies from emerging through it.
            for (int iter = 0; iter < 4; ++iter)
            {
                auto q = add(add(p, n, .001 * shift[i]), drag, .001);
                auto hit = currentField->sample(mm(q), .01);
                double gap = clearance - hit.distance_mm;
                if (gap <= .0005)
                    break;
                Vec3 axis{float(hit.normal.x), float(hit.normal.y), float(hit.normal.z)};
                double alignment = dot(axis, n);
                if (alignment > .45)
                    shift[i] += (gap + .002) / alignment;
                else
                {
                    double travel = gap + .002;
                    shift[i] += travel * alignment;
                    drag = add(drag, add(axis, n, -alignment), travel);
                }
                drive[i] = std::clamp(drive[i], shift[i] - .4 * h, shift[i] + .4 * h);
            }
        }
        // Resolve new transverse cuts missed between skin vertices. Use
        // the rest side of the obstacle and a bounded rigid facet sweep;
        // keep the signed thickness bound when sharing the displacement.
        auto mm = [](Vec3 v) { return PointMm{1000. * v[0], 1000. * v[1], 1000. * v[2]}; };
        auto position = [&](size_t i) {
            return add(add(posed.positions[i], posed.normals[i], shift[i] * .001), (*outerSlide)[i], .001);
        };
        if (std::any_of(mask.begin(), mask.end(), [](double m) { return m > 0; }))
        {
            for (int pass = 0; pass < 4; ++pass)
            {
                bool changed = false;
                for (auto f : posed.triangles)
                {
                    auto [i, j, k] = f;
                    if (mask[i] + mask[j] + mask[k] == 0)
                        continue;
                    auto a = mm(position(i)), b = mm(position(j)), c = mm(position(k));
                    if (!currentField->crosses(a, b, c))
                        continue;
                    auto p = mm(posed.positions[i]), q = mm(posed.positions[j]), r = mm(posed.positions[k]);
                    if (restField->crosses(p, q, r))
                        continue;
                    double best = 2.5 * scale;
                    Vec3 motion{};
                    auto trial = [&](Vec3 axis) {
                        double magnitude = std::sqrt(dot(axis, axis));
                        if (magnitude < 1e-8)
                            return;
                        auto ray = add({}, axis, 2.5 * scale / magnitude);
                        double t = currentField->sweep(a, b, c, {ray[0], ray[1], ray[2]});
                        double travel = t * 2.5 * scale + .015 * scale;
                        if (t <= 0 || travel >= best)
                            return;
                        auto delta = add({}, axis, travel / magnitude);
                        for (auto id : f)
                        {
                            auto old = restField->sample(mm(posed.positions[id]), .01);
                            auto next = currentField->sample(mm(add(position(id), delta, .001)), .01);
                            if (next.distance_mm < std::min(old.distance_mm, 0.) - .0005)
                                return;
                        }
                        best = travel;
                        motion = delta;
                    };
                    trial(add(add(posed.normals[i], posed.normals[j]), posed.normals[k]));
                    for (auto id : f)
                    {
                        auto h = restField->sample(mm(posed.positions[id]), 30 * scale);
                        if (h.component >= 0)
                        {
                            double sign = h.distance_mm >= 0 ? 1. : -1.;
                            trial({float(h.normal.x * sign), float(h.normal.y * sign), float(h.normal.z * sign)});
                        }
                    }
                    if (dot(motion, motion) == 0)
                        continue;
                    for (auto id : f)
                    {
                        auto n = posed.normals[id];
                        double dn = dot(motion, n);
                        double h = posed.fat_mm[id];
                        shift[id] += dn;
                        drive[id] = std::clamp(drive[id] + .6 * dn, shift[id] - .4 * h, shift[id] + .4 * h);
                        auto tangent = add(motion, n, -dn);
                        (*outerSlide)[id] = add((*outerSlide)[id], tangent);
                        (*slide)[id] = add((*slide)[id], tangent, .6);
                    }
                    changed = true;
                }
                if (!changed)
                    break;
            }
        }
    }
    // Backtrack both layers together so the outer surface retains its winding.
    double gain = 1;
    for (;; gain *= .5)
    {
        for (size_t i = 0; i < count; i++)
        {
            skin.positions[i] = add(posed.positions[i], posed.normals[i], .001 * gain * shift[i]);
            if (slide)
            {
                skin.positions[i] = add(skin.positions[i], (*outerSlide)[i], .001 * gain);
                inner[i] = add(add(innerRest[i], posed.normals[i], .001 * gain * drive[i]), (*slide)[i], .001 * gain);
            }
        }
        bool valid = true;
        for (auto f : posed.triangles)
        {
            auto n = face(posed, f);
            auto innerNormal = [&](const auto &v) {
                auto a = add(v[f[1]], v[f[0]], -1), b = add(v[f[2]], v[f[0]], -1);
                return Vec3{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
            };
            if (dot(face(skin, f), n) < .1 * dot(n, n) ||
                (slide && dot(innerNormal(inner), innerNormal(innerRest)) <
                              .1 * dot(innerNormal(innerRest), innerNormal(innerRest))))
            {
                valid = false;
                break;
            }
        }
        if (valid)
            break;
    }
    std::vector<bool> changed(count);
    std::vector<Vec3> normals(count);
    for (size_t i = 0; i < count; i++)
    {
        drive[i] *= gain;
        shift[i] *= gain;
        inner[i] = add(posed.positions[i], posed.normals[i], .001 * (drive[i] - posed.fat_mm[i]));
        if (slide)
        {
            (*outerSlide)[i] = add({}, (*outerSlide)[i], gain);
            (*slide)[i] = add({}, (*slide)[i], gain);
            inner[i] = add(add(innerRest[i], posed.normals[i], .001 * drive[i]), (*slide)[i], .001);
        }
        // Subtract first so matching offsets preserve sub-micron fat pads.
        double h = posed.fat_mm[i];
        skin.fat_mm[i] = float(h + std::clamp(shift[i] - drive[i], -.4 * h, .4 * h));
    }
    for (auto f : skin.triangles)
    {
        auto n = face(skin, f);
        for (auto i : f)
        {
            normals[i] = add(normals[i], n);
            if (skin.positions[f[0]] != posed.positions[f[0]] || skin.positions[f[1]] != posed.positions[f[1]] ||
                skin.positions[f[2]] != posed.positions[f[2]])
                changed[i] = true;
        }
    }
    for (size_t i = 0; i < count; i++)
        if (changed[i] && dot(normals[i], normals[i]) > 1e-24)
            skin.normals[i] = add({}, normals[i], 1 / std::sqrt(dot(normals[i], normals[i])));
}

ShoulderSkin transfer_shoulder(const Character &bind, const Character &posed, Side side, const ShoulderStudy &neutral,
                               const ShoulderStudy &current)
{
    const auto count = posed.positions.size();
    if (bind.positions.size() != count || posed.normals.size() != count || bind.normals.size() != count ||
        bind.fat_mm.size() != count || posed.fat_mm.size() != count || bind.triangles != posed.triangles ||
        neutral.driven.empty())
        throw std::invalid_argument("incompatible shoulder surfaces");
    for (auto f : posed.triangles)
        for (auto i : f)
            if (i >= count)
                throw std::invalid_argument("invalid skin triangle");
    for (size_t i = 0; i < count; ++i)
        if (!(std::isfinite(bind.fat_mm[i]) && bind.fat_mm[i] >= 0 && std::isfinite(posed.fat_mm[i]) &&
              posed.fat_mm[i] >= 0))
            throw std::invalid_argument("invalid fat thickness");
    for (auto parts : {&neutral.driven, &neutral.solved, &current.driven, &current.solved})
    {
        if (parts->size() != neutral.driven.size())
            throw std::invalid_argument("missing muscles");
        for (size_t i = 0; i < parts->size(); ++i)
        {
            const auto &a = (*parts)[i], &b = neutral.driven[i];
            if (a.name != b.name || !a.name.ends_with(side == Side::left ? ".L" : ".R") ||
                a.xyz.size() != b.xyz.size() || a.triangles != b.triangles)
                throw std::invalid_argument("incompatible muscle solve");
        }
    }
    ShoulderSkin result{posed, std::vector<Vec3>(count), std::vector<double>(count), std::vector<double>(count)};
    auto &[skin, inner, drive, shift] = result;
    TissueField d0(neutral.driven), s0(neutral.solved), d1(current.driven), s1(current.solved);
    const double scale = bind.skeleton.at("crown").world_mm.y / 1750.;
    const double top = bind.skeleton.at("upper_chest").world_mm.y;
    // Calibrate away static seating corrections at the corresponding material point.
    auto relief = [&](const Character &mesh, size_t i, const TissueField &d, const TissueField &s) {
        auto q = add(mesh.positions[i], mesh.normals[i], -.001 * mesh.fat_mm[i]);
        PointMm p{1000. * q[0], 1000. * q[1], 1000. * q[2]};
        double a = d.sample(p, 65 * scale).distance_mm, b = s.sample(p, 65 * scale).distance_mm;
        return (a - b) * smooth((65 - std::min(std::abs(a), std::abs(b)) / scale) / 42);
    };
    std::vector<double> mask(count);
    for (size_t i = 0; i < count; i++)
    {
        auto v = bind.positions[i];
        double x = (side == Side::left ? 1 : -1) * 1000 * v[0] / scale, y = (1000 * v[1] - top) / scale;
        mask[i] = smooth(x / 45) * smooth((440 - x) / 90) * smooth((y + 350) / 110) * smooth((215 - y) / 70);
        if (!mask[i])
            continue;
        double delta = relief(posed, i, d1, s1) - relief(bind, i, d0, s0);
        drive[i] = mask[i] * 10 * scale * std::tanh(delta / (10 * scale));
    }
    diffuse_layers(posed, result, mask, scale);
    return result;
}

ShoulderSkin detail::body_layers(const Character &posed, std::span<const AnatomyPart> before,
                                 std::span<const AnatomyPart> after, std::vector<Vec3> &slide,
                                 std::vector<Vec3> &outerSlide)
{
    size_t n = posed.positions.size();
    if (!n || n != posed.fat_mm.size() || n != posed.normals.size())
        throw std::invalid_argument("missing skin data");
    for (auto f : posed.triangles)
        for (auto id : f)
            if (id >= n)
                throw std::invalid_argument("skin index");
    ShoulderSkin result{posed, std::vector<Vec3>(n), std::vector<double>(n), std::vector<double>(n)};
    slide.assign(n, {});
    std::vector<bool> moving;
    for (size_t i = 0; i < before.size(); ++i)
        moving.push_back(before[i].xyz != after[i].xyz);
    // Deeper bellies can remain occluded by a superficial sheet throughout
    // the contraction. Transmit their residual pressure over a wider band.
    std::vector<AnatomyPart> deepBefore, deepAfter;
    std::vector<size_t> ids;
    for (size_t i = 0; i < moving.size(); i++)
        if (moving[i])
        {
            deepBefore.push_back(before[i]);
            deepAfter.push_back(after[i]);
            ids.push_back(i);
        }
    if (ids.empty())
    {
        outerSlide.assign(n, {});
        for (size_t i = 0; i < n; ++i)
        {
            if (!(posed.fat_mm[i] >= 0 && std::isfinite(posed.fat_mm[i])))
                throw std::invalid_argument("fat thickness");
            result.fat_inner[i] = add(posed.positions[i], posed.normals[i], -.001 * posed.fat_mm[i]);
        }
        return result;
    }
    TissueField deep0(deepBefore), deep1(deepAfter);
    TissueField d(before), s(after);
    const double scale = posed.skeleton.at("crown").world_mm.y / 1750.;
    std::vector<double> mask(n);
    for (size_t i = 0; i < n; i++)
    {
        double fat = posed.fat_mm[i];
        if (!(fat >= 0 && std::isfinite(fat)))
            throw std::invalid_argument("fat thickness");
        auto q = add(posed.positions[i], posed.normals[i], -.001 * fat);
        PointMm p{1000. * q[0], 1000. * q[1], 1000. * q[2]};
        auto support = d.sample(p, 55 * scale);
        double a = support.distance_mm, b = s.sample(p, 55 * scale).distance_mm;
        mask[i] = smooth((55 - std::min(std::abs(a), std::abs(b)) / scale) / 35);
        result.inner_mm[i] = mask[i] * 10 * scale * std::tanh((a - b) / (10 * scale));
        {
            auto deep = deep0.sample(p, 145 * scale);
            if (deep.component >= 0 && int(ids[deep.component]) != support.component)
            {
                double attenuation = .33 * smooth((145 - deep.distance_mm / scale) / 120);
                double delta = deep.distance_mm - deep1.sample(p, 145 * scale).distance_mm;
                result.inner_mm[i] += attenuation * 10 * scale * std::tanh(delta / (10 * scale));
                mask[i] = std::max(mask[i], attenuation);
            }
        }
        int j = support.component;
        if (j < 0 || !moving[j])
            continue;
        const auto &u = before[j].xyz, &v = after[j].xyz;
        Vec3 drag{};
        double sum = 0;
        for (size_t k = 0; k < u.size(); k += 3)
        {
            Vec3 x{u[k], u[k + 1], u[k + 2]}, y{v[k], v[k + 1], v[k + 2]};
            auto e = add(q, x, -1);
            double w = 1. / (36 * scale * scale + 1e6 * dot(e, e));
            drag = add(drag, add(y, x, -1), 1000 * w * w);
            sum += w * w;
        }
        drag = add({}, drag, 1. / sum);
        drag = add(drag, posed.normals[i], -dot(drag, posed.normals[i]));
        double limit = .4 * (.25 * scale + std::abs(result.inner_mm[i]));
        slide[i] = add({}, drag, mask[i] * std::min(.45, limit / std::max(1e-9, std::sqrt(dot(drag, drag)))));
    }
    diffuse_layers(posed, result, mask, scale, &slide, &outerSlide, &deep0, &deep1);
    return result;
}

ShoulderLayer shoulder_layer(const Skeleton &rig, const std::vector<AnatomyPart> &anatomy, double left, double right)
{
    ShoulderLayer layer;
    for (auto side : {Side::left, Side::right})
    {
        bool l = side == Side::left;
        std::string tag = l ? ".L" : ".R";
        auto pose = shoulder_pose(rig, side, l ? left : right);
        double scale = rig.at("crown").world_mm.y / 1750.;
        if (pose.lift_rad)
            fit_scapula(pose, side, anatomy, scale);
        for (auto &part : anatomy)
        {
            bool trap = part.group == "trapezius" + tag,
                 teres = part.group == "teres_major" + tag || part.name == "teres_major" + tag;
            if (!trap && !teres && part.name != "scapula" + tag && part.name != "scapular_spine" + tag)
                continue;
            if (part.xyz.size() % 3)
                throw std::invalid_argument("shoulder mesh");
            layer.rest.push_back(part);
            auto &xyz = layer.moving.emplace_back(part).xyz;
            for (size_t i = 0; i < xyz.size(); i += 3)
            {
                PointMm p{1000. * xyz[i], 1000. * xyz[i + 1], 1000. * xyz[i + 2]};
                auto q = pose.scapula(p), end = teres ? pose.arm(p) : p;
                double blend = teres  ? smooth((std::abs(p.x) / scale - 115) / 80)
                               : trap ? 1 - smooth((std::abs(p.x) / scale - 10) / 88)
                                      : 0.;
                xyz[i] = float(.001 * (q.x + (end.x - q.x) * blend));
                xyz[i + 1] = float(.001 * (q.y + (end.y - q.y) * blend));
                xyz[i + 2] = float(.001 * (q.z + (end.z - q.z) * blend));
            }
        }
    }
    return layer;
}
Character shoulder_support(const Character &posed, const ShoulderLayer &layer)
{
    auto out = posed;
    double scale = posed.skeleton.at("crown").world_mm.y / 1750.;
    double top = posed.skeleton.at("upper_chest").world_mm.y;
    if (!(scale > 0))
        throw std::invalid_argument("shoulder scale");
    // Rounded support around sampled vertices. Subtract bind depth so the authored
    // skin thickness and resting silhouette survive mismatched proxy surfaces.
    for (auto &p : out.positions)
    {
        double x = p[0] * 1000., y = p[1] * 1000., u = std::abs(x) / scale, v = (top - y) / scale;
        double mask = smooth((u - 8) / 45) * smooth((197 - u) / 55) * smooth((v + 40) / 60) * smooth((225 - v) / 60) *
                      smooth(-p[2] * 1000 / (55 * scale));
        if (!mask)
            continue;
        auto depth = [&](const auto &parts) {
            double best = 42 * scale;
            for (auto &part : parts)
            {
                auto &q = part.xyz;
                for (size_t i = 0; i + 2 < q.size(); i += 3)
                {
                    double dx = 1000. * q[i] - x, dy = 1000. * q[i + 1] - y;
                    best = std::max(best, -1000. * q[i + 2] - (dx * dx + dy * dy) / (100 * scale));
                }
            }
            return best;
        };
        p[2] -= float(.009 * scale * mask * std::tanh((depth(layer.moving) - depth(layer.rest)) / (20 * scale)));
    }
    if (out.positions == posed.positions)
        return out;
    out.normals.assign(out.positions.size(), {});
    for (auto f : out.triangles)
    {
        for (auto i : f)
            if (i >= out.positions.size())
                throw std::invalid_argument("support index");
        auto v = face(out, f);
        for (auto i : f)
            out.normals[i] = add(out.normals[i], v);
    }
    for (auto &v : out.normals)
        v = add({}, v, 1 / std::max(1e-15, std::sqrt(dot(v, v))));
    return out;
}
Character scapular_slide(const Character &bind, const Character &posed, ShoulderControl left, ShoulderControl right)
{
    for (auto c : {left, right})
        if (!(c.lift >= 0 && c.lift <= 1 && std::abs(c.slide) <= 1))
            throw std::invalid_argument("shoulder control");
    auto n = bind.positions.size();
    if (posed.positions.size() != n || posed.normals.size() != n || bind.triangles != posed.triangles)
        throw std::invalid_argument("slide topology");
    auto out = posed;
    if ((!left.lift || !left.slide) && (!right.lift || !right.slide))
        return out;
    double top = bind.skeleton.at("upper_chest").world_mm.y, base = bind.skeleton.at("chest").world_mm.y;
    double span = std::abs(bind.skeleton.at("shoulder.L").world_mm.x);
    if (!(top > base && span > 0))
        throw std::invalid_argument("shoulder dimensions");
    std::vector<Vec3> target(n);
    std::vector<double> best(n);
    for (size_t i = 0; i < n; i++)
    {
        auto [x, y, z] = bind.positions[i];
        auto c = x > 0 ? left : right;
        double u = std::abs(x) * 1000 / span, v = (1000 * y - base) / (top - base);
        double mask = smooth(u / .4) * smooth((.88 - u) / .38) * smooth((v + .35) / .75) * smooth((1.16 - v) / .65) *
                      smooth(-1000 * z / (.4 * span));
        // Skin follows only part of the upward/outward excursion of the scapula.
        double d = mask * c.lift * c.slide * span * .00007;
        target[i] = {float((x > 0 ? -0.55 : .55) * d), float(-d), 0};
        best[i] = dot(target[i], target[i]);
    }
    // Jacobi edge springs resist local stretch and compression relative to
    // the supported pose. Keep inactive regions fixed and preserve side isolation.
    std::vector<std::array<unsigned, 3>> patch;
    for (auto f : posed.triangles)
    {
        for (auto i : f)
            if (i >= n)
                throw std::invalid_argument("slide index");
        if (best[f[0]] || best[f[1]] || best[f[2]])
            patch.push_back(f);
    }
    std::vector<Vec3> delta(n);
    std::vector<double> spacing(n);
    std::vector<int> degree(n);
    for (int iter = 0; iter < 5; iter++)
    {
        std::fill(delta.begin(), delta.end(), Vec3{});
        std::fill(degree.begin(), degree.end(), 0);
        for (auto f : patch)
            for (int k = 0; k < 3; k++)
            {
                auto i = f[k], j = f[(k + 1) % 3];
                if (!best[i] && !best[j])
                    continue;
                if (bind.positions[i][0] * bind.positions[j][0] < 0)
                    continue;
                auto edge = add(posed.positions[j], posed.positions[i], -1);
                auto moved = add(add(edge, target[j]), target[i], -1);
                double len = std::sqrt(dot(moved, moved));
                if (len < 1e-10)
                    continue;
                const double rest = std::sqrt(dot(edge, edge));
                if (iter == 0)
                {
                    spacing[i] += rest;
                    spacing[j] += rest;
                }
                double force = (len - rest) / len;
                delta[i] = add(delta[i], moved, force);
                delta[j] = add(delta[j], moved, -force);
                degree[i]++;
                degree[j]++;
            }
        for (size_t i = 0; i < n; i++)
            if (best[i] && degree[i])
            {
                target[i] = add(target[i], delta[i], .65 / degree[i]);
                best[i] = dot(target[i], target[i]);
            }
    }
    // Use the mean incident edge length to limit travel across fans
    // with alternating long and short diagonals.
    for (size_t i = 0; i < n; ++i)
        if (degree[i])
            spacing[i] /= degree[i];
    // Stick to the incident triangles so nearby limbs cannot capture skin.
    auto project = [&]() {
        for (auto f : patch)
        {
            for (int j = 0; j < 3; j++)
            {
                auto i = f[j];
                if (!best[i])
                    continue;
                auto p = posed.positions[i], a = add(posed.positions[f[(j + 1) % 3]], p, -1),
                     b = add(posed.positions[f[(j + 2) % 3]], p, -1);
                double aa = dot(a, a), bb = dot(b, b), ab = dot(a, b), det = aa * bb - ab * ab;
                if (det <= 1e-20)
                    continue;
                double da = dot(a, target[i]), db = dot(b, target[i]);
                auto try_step = [&](double u, double v) {
                    if (u < 0 || v < 0)
                        return;
                    double scale = .42 / std::max(.42, u + v);
                    auto step = add(add({}, a, u * scale), b, v * scale), err = add(target[i], step, -1);
                    if (dot(err, err) < best[i])
                    {
                        best[i] = dot(err, err);
                        out.positions[i] = add(p, step);
                    }
                };
                try_step((da * bb - db * ab) / det, (db * aa - da * ab) / det);
                try_step(da / aa, 0);
                try_step(0, db / bb);
            }
        }
    };
    project();
    // The fan radius changes with edge length and diagonal orientation.
    // Relax the projected displacement, then return it to the original
    // fan so smoothing cannot lift the skin off its supporting surface.
    for (int pass = 0; pass < 6; ++pass)
    {
        std::fill(delta.begin(), delta.end(), Vec3{});
        for (auto f : patch)
            for (int k = 0; k < 3; ++k)
            {
                auto i = f[k], j = f[(k + 1) % 3];
                if (bind.positions[i][0] * bind.positions[j][0] < 0)
                    continue;
                if (degree[i])
                    delta[i] = add(delta[i], add(out.positions[j], posed.positions[j], -1));
                if (degree[j])
                    delta[j] = add(delta[j], add(out.positions[i], posed.positions[i], -1));
            }
        for (size_t i = 0; i < n; ++i)
        {
            best[i] = 0;
            if (!degree[i] || out.positions[i] == posed.positions[i])
                continue;
            const auto step = add(out.positions[i], posed.positions[i], -1);
            const double blend = .65 * smooth(2 - spacing[i] / (.00005 * span));
            target[i] = add(add({}, step, 1 - blend), delta[i], blend / degree[i]);
            const double length = std::sqrt(dot(target[i], target[i]));
            if (length > .32 * spacing[i])
                target[i] = add({}, target[i], .32 * spacing[i] / length);
            best[i] = dot(target[i], target[i]);
            out.positions[i] = posed.positions[i];
        }
        project();
    }
    // Damp strain spikes caused by short edges at the triangle fan boundary.
    // Scaling towards each original vertex stays inside its selected face.
    std::vector<double> gain(n);
    for (int pass = 0; pass < 6; pass++)
    {
        std::fill(gain.begin(), gain.end(), 1.);
        for (auto f : patch)
            for (int k = 0; k < 3; k++)
            {
                auto i = f[k], j = f[(k + 1) % 3];
                if ((out.positions[i] == posed.positions[i] && out.positions[j] == posed.positions[j]) ||
                    bind.positions[i][0] * bind.positions[j][0] < 0)
                    continue;
                auto a = add(posed.positions[i], posed.positions[j], -1),
                     b = add(out.positions[i], out.positions[j], -1);
                double strain = std::abs(std::sqrt(dot(b, b) / std::max(dot(a, a), 1e-18)) - 1);
                if (strain > .15)
                {
                    for (auto index : {i, j})
                        gain[index] = std::min(gain[index], .15 / strain);
                }
            }
        for (size_t i = 0; i < n; i++)
            if (gain[i] < 1 && out.positions[i] != posed.positions[i])
                out.positions[i] = add(posed.positions[i], add(out.positions[i], posed.positions[i], -1), gain[i]);
    }
    std::vector<Vec3> normals(n);
    std::vector<bool> changed(n);
    for (auto f : out.triangles)
    {
        auto normal = face(out, f);
        bool moved = false;
        for (auto i : f)
            moved |= out.positions[i] != posed.positions[i];
        for (auto i : f)
        {
            normals[i] = add(normals[i], normal);
            if (moved)
                changed[i] = true;
        }
    }
    for (size_t i = 0; i < n; i++)
        if (changed[i])
        {
            double len = std::sqrt(dot(normals[i], normals[i]));
            if (len > 1e-12)
                out.normals[i] = add({}, normals[i], 1 / len);
        }
    return out;
}
} // namespace avatelier
