#include "avatelier/body/slide.hpp"
#include "avatelier/body/shoulder.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace avatelier;
Vec3 normal(const Character &m, std::array<unsigned, 3> f)
{
    auto a = m.positions[f[0]], b = m.positions[f[1]], c = m.positions[f[2]];
    for (int k = 0; k < 3; k++)
    {
        b[k] -= a[k];
        c[k] -= a[k];
    }
    return {b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]};
}
int main(int argc, char **argv)
try
{
    auto bind = build_character({});
    auto anatomy = anatomy_geometry({});
    bool dump = argc == 2 && std::string(argv[1]) == "--mesh";
    if (dump)
        for (auto f : bind.triangles)
            std::cout << "f " << f[0] << " " << f[1] << " " << f[2] << "\n";
    for (int frame = 0; frame <= 12; frame++)
    {
        double t = frame / 12.;
        double degrees = t * 1.1 * 180 / std::acos(-1.);
        auto pose = pose_shoulders(bind, degrees, degrees, anatomy);
        auto layer = shoulder_layer(bind.skeleton, anatomy, degrees, degrees);
        if (layer.rest.size() < 8)
            throw std::runtime_error("missing tissue");
        auto supported = shoulder_support(pose, layer);
        double relief = 0;
        for (size_t i = 0; i < pose.positions.size(); i++)
            relief = std::max(relief, 1000. * std::abs(pose.positions[i][2] - supported.positions[i][2]));
        if ((!frame && relief != 0) || (frame == 12 && relief < 1))
            throw std::runtime_error("support");
        pose = std::move(supported);
        if (dump)
            for (auto &part : layer.moving)
            {
                auto &q = part.xyz;
                for (auto f : part.triangles)
                {
                    std::cout << "a " << frame << " " << (part.tissue == Tissue::bone);
                    for (auto i : f)
                        for (int k = 0; k < 3; k++)
                            std::cout << " " << q[3 * i + k];
                    std::cout << "\n";
                }
            }
        auto off = scapular_slide(bind, pose, {t, 0}, {t, 0});
        auto on = scapular_slide(bind, pose, {t}, {t});
        auto left = scapular_slide(bind, pose, {t}, {});
        auto right = scapular_slide(bind, pose, {}, {t});
        if (off.positions != pose.positions || off.normals != pose.normals)
            throw std::runtime_error("disabled");
        double peak = 0;
        int count = 0;
        for (size_t i = 0; i < pose.positions.size(); i++)
        {
            auto p = pose.positions[i], q = on.positions[i], b = bind.positions[i];
            if ((b[0] > 0 ? left : right).positions[i] != q || (b[0] > 0 ? right : left).positions[i] != p)
                throw std::runtime_error("side");
            double d = 1000 * std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
            if (!std::isfinite(d) || d > 18 || (d > 0 && (b[2] >= 0 || !frame)))
                throw std::runtime_error("range");
            peak = std::max(peak, d);
            count += d > .01;
            if (dump)
                std::cout << "v " << frame << " " << p[0] << " " << p[1] << " " << p[2] << " " << q[0] << " " << q[1]
                          << " " << q[2] << "\n";
        }
        double low = 1, high = 1;
        for (auto f : pose.triangles)
            for (int k = 0; k < 3; k++)
            {
                auto i = f[k], j = f[(k + 1) % 3];
                auto length = [&](const Character &m) {
                    auto a = m.positions[i], b = m.positions[j];
                    return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
                };
                double ratio = length(on) / length(pose);
                low = std::min(low, ratio);
                high = std::max(high, ratio);
            }
        for (auto f : pose.triangles)
        {
            auto a = normal(pose, f), b = normal(on, f);
            if (!(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] > 0))
                throw std::runtime_error("flipped");
        }
        if (low < .79 || high > 1.21)
            throw std::runtime_error("edge strain");
        if (frame == 12 && peak < 5)
            throw std::runtime_error("no slide");
        if (!dump)
            std::cout << frame << " moved=" << count << " peak_mm=" << peak << " support_mm=" << relief
                      << " edge=" << low << ".." << high << " parts=" << layer.rest.size() << "\n";
    }
}
catch (const std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 1;
}
