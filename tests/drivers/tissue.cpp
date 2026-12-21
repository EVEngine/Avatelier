#include "avatelier/body/soft_tissue.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
using namespace avatelier;
int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::cerr << "usage: avatelier_tissue output.bin\n";
        return 1;
    }
    std::ofstream out(argv[1], std::ios::binary);
    auto write = [&](double d) {
        float f = float(d);
        out.write(reinterpret_cast<char *>(&f), sizeof f);
    };
    constexpr int N = 49, M = N * N;
    for (int scene = 0; scene < 3; scene++)
    {
        std::vector<TissuePoint> inner, outer;
        std::vector<SoftTissue::Face> faces;
        std::vector<TissuePair> pairs;
        for (int side = 0; side < (scene == 2 ? 2 : 1); side++)
        {
            double sign = side ? -1 : 1;
            for (int j = 0; j < N; j++)
                for (int i = 0; i < N; i++)
                {
                    double x = (i - 24) * .36, z = (j - 24) * .36, y = 0;
                    if (scene == 1)
                        y = -.018 * x * x - .029 * z * z;
                    if (scene == 2)
                    {
                        z *= .55;
                        y = -.049 * x * x - .15 * z * z;
                        if (!side)
                            pairs.push_back({M + j * N + i, j * N + i, {0, 1, 0}});
                    }
                    int k = int(outer.size());
                    outer.push_back({x, sign * y, z});
                    inner.push_back({x, sign * (y - 3), z});
                    if (i && j)
                    {
                        faces.push_back({k - N - 1, k - 1, k});
                        faces.push_back({k - N - 1, k, k - N});
                    }
                }
        }
        SoftTissue skin(inner, outer, faces);
        for (int frame = 0; frame < 120; frame++)
        {
            TissueCapsule s{};
            double angle = 0;
            for (int sub = 0; sub < 4; sub++)
            {
                double t = (frame * 4 + sub) / 480.;
                auto ease = [](double a) { return .5 - .5 * std::cos(3.14159265 * std::clamp(a, 0., 1.)); };
                double press = ease((t - .04) / .32) - ease((t - .60) / .22);
                double x = scene == 1 ? 1.6 * (ease((t - .32) / .29) - .5) : 0;
                double r = scene == 1 ? 1.05 : 2.6;
                s = {{x, r + .85 - (scene == 1 ? 1.73 : 2.12) * press, 0}, {}, r};
                s.b = s.a;
                if (scene == 1)
                {
                    s.b.x += 2.5;
                    s.b.y += 5;
                }
                angle = .44 * (1 - press);
                // Mirror the two local frames about the joint midplane at x=-7.
                double c = std::cos(angle), h = std::sin(angle);
                for (auto &p : pairs)
                {
                    p.normal = {h, c, 0};
                    p.normalB = {-h, c, 0};
                    p.gap = 1.3 * c - 14 * h;
                }
                skin.step(1. / 120,
                          scene == 2 ? std::span<const TissueCapsule>{} : std::span<const TissueCapsule>{&s, 1}, pairs);
            }
            for (double d : {s.a.x, s.a.y, s.b.x, s.b.y, s.radius, angle})
                write(d);
            double low = 0, high = 0;
            for (int i = 0; i < int(outer.size()); i++)
            {
                auto p = skin.positions()[i];
                double dy = p.y - outer[i].y;
                if (i < M)
                {
                    low = std::min(low, dy);
                    high = std::max(high, dy);
                }
                write(p.x);
                write(p.y);
                write(p.z);
            }
            if (frame == 54 || frame == 119)
                std::cout << scene << " " << frame << " min/max cm " << low << " " << high << "\n";
        }
    }
    out.close();
    return out ? 0 : 1;
}
