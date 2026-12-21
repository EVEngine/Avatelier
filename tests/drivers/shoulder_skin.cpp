#include "avatelier/body/slide.hpp"
#include "avatelier/body/tissue_field.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace avatelier;

int main(int argc, char **argv)
try
{
    bool dump = argc == 2 && std::string(argv[1]) == "--mesh";
    auto bind = build_character({});
    auto parts = anatomy_geometry({});
    auto solve = [&](int angle) {
        return solve_shoulder(bind.skeleton, parts, Side::left, ShoulderMotion::lift, angle, true, true, true);
    };
    auto neutral = solve(0);
    if (dump)
        for (auto f : bind.triangles)
            std::cout << "f " << f[0] << " " << f[1] << " " << f[2] << "\n";
    for (int angle = 0; angle <= 90; angle += dump ? 10 : 90)
    {
        auto pose = pose_shoulders(bind, angle, 0, parts);
        auto current = angle ? solve(angle) : neutral;
        auto r = transfer_shoulder(bind, pose, Side::left, neutral, current);
        if (!angle &&
            (r.skin.positions != pose.positions || r.skin.normals != pose.normals || r.skin.fat_mm != pose.fat_mm))
            throw std::runtime_error("neutral drift");
        for (auto f : pose.triangles)
        {
            auto normal = [&](const Character &m) {
                auto a = m.positions[f[0]], b = m.positions[f[1]], c = m.positions[f[2]];
                for (int j = 0; j < 3; ++j)
                {
                    b[j] -= a[j];
                    c[j] -= a[j];
                }
                return Vec3{b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]};
            };
            auto u = normal(pose), v = normal(r.skin);
            if (!(u[0] * v[0] + u[1] * v[1] + u[2] * v[2] > 0))
                throw std::runtime_error("skin triangle reversed");
        }
        double peak = 0, inside = 0;
        for (size_t i = 0; i < pose.positions.size(); ++i)
        {
            double square = 0;
            for (int j = 0; j < 3; j++)
                square += std::pow(1000. * (r.skin.positions[i][j] - r.fat_inner[i][j]), 2);
            if (!(std::abs(std::sqrt(square) - r.skin.fat_mm[i]) < .001 && r.skin.fat_mm[i] >= .599 * pose.fat_mm[i]))
                throw std::runtime_error("fat thickness " + std::to_string(i) + " actual " +
                                         std::to_string(std::sqrt(square)) + " expected " +
                                         std::to_string(r.skin.fat_mm[i]));
            if (bind.positions[i][0] <= 0 && pose.positions[i] != r.skin.positions[i])
                throw std::runtime_error("opposite side");
            if (pose.fat_mm[i] == 0 && r.inner_mm[i] != r.outer_mm[i])
                throw std::runtime_error("zero thickness drift");
            if (pose.fat_mm[i] >= 1)
            {
                peak = std::max(peak, r.outer_mm[i]);
                inside = std::max(inside, r.inner_mm[i]);
            }
            if (dump)
            {
                std::cout << "v " << angle;
                for (auto p : {pose.positions[i], r.skin.positions[i]})
                    for (auto x : p)
                        std::cout << " " << x;
                std::cout << " " << r.inner_mm[i] << " " << r.outer_mm[i] << " " << pose.fat_mm[i] << "\n";
            }
        }
        std::cerr << angle << " deg (fat >= 1 mm): " << inside << " -> " << peak << " mm, " << current.inverted_tets
                  << " inverted\n";
        if (angle == 90 && !(peak > .1 && peak < inside && current.inverted_tets == 0))
            throw std::runtime_error("missing filtered bulge or inverted muscle");
    }
}
catch (const std::exception &e)
{
    std::cerr << e.what() << "\n";
    return 1;
}
