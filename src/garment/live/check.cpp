#include "solver.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace avatelier;

void check(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

void verify(const SurfaceMesh &m, bool pressed)
{
    constexpr int stride = 48 * 5;
    check(m.indices.size() == 23040 * 6 && m.xyz.size() == 121 * stride * 3 && m.normals.size() == m.xyz.size(),
          "unexpected skirt resolution");
    float peak = 0;
    for (int i = 0; i < 121 * stride; ++i)
    {
        float len2 = 0;
        for (int k = 0; k < 3; ++k)
        {
            check(std::isfinite(m.xyz[3 * i + k]), "invalid position");
            float n = m.normals[3 * i + k];
            len2 += n * n;
            if (i % 5 == 4)
            {
                int j = i % stride == stride - 1 ? i + 1 - stride : i + 1;
                check(std::abs(m.xyz[3 * i + k] - m.xyz[3 * j + k]) < 1.e-6f, "open seam");
                peak = std::max(peak, std::abs(n - m.normals[3 * j + k]));
            }
        }
        check(std::abs(len2 - 1.f) < 1.e-4f, "invalid normal");
    }
    check(pressed ? peak > .01f : peak < .0001f, "incorrect crease shading");
}

int main(int argc, char **argv)
{
    if (argc != 4)
        return 2;
    try
    {
        for (int p = 0; p < 2; ++p)
        {
            LiveCloth cloth(argv[1], argv[2 + p]);
            verify(cloth.dress, p);
            for (int action = 0; action < 3; ++action)
                for (int f = 1; f <= 96; ++f)
                {
                    cloth.step(action, f, f == 1);
                    verify(cloth.dress, p);
                }
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
