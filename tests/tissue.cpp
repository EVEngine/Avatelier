#include "avatelier/body/soft_tissue.hpp"
#include <algorithm>
#include <cmath>
using namespace avatelier;
int main()
{
    std::vector<TissuePoint> a, b;
    std::vector<SoftTissue::Face> f;
    for (int j = 0; j < 17; j++)
        for (int i = 0; i < 17; i++)
        {
            int k = j * 17 + i;
            a.push_back({(i - 8) * .5, -2, (j - 8) * .5});
            b.push_back({a.back().x, 0, a.back().z});
            if (i && j)
            {
                f.push_back({k - 18, k - 1, k});
                f.push_back({k - 18, k, k - 17});
            }
        }
    SoftTissue skin(a, b, f);
    TissueCapsule ball{{0, 1.5, 0}, {0, 1.5, 0}, 1.5};
    for (int i = 0; i < 60; i++)
    {
        ball.a.y = ball.b.y = 1.5 - .01 * i;
        skin.step(1. / 120, {&ball, 1});
    }
    double peak = 0;
    for (auto p : skin.positions())
    {
        if (!(std::hypot(p.x, p.y - ball.a.y, p.z) >= 1.49999))
            return 1;
        peak = std::max(peak, p.y);
    }
    if (skin.positions()[144].y > -.55 || peak < .01)
        return 2;
    for (int i = 0; i < 180; i++)
        skin.step(1. / 120);
    for (int i = 0; i < 289; i++)
    {
        auto p = skin.positions()[i];
        if (!(std::hypot(p.x - b[i].x, p.y, p.z - b[i].z) < .01))
            return 3;
    }
    TissuePair pair{0, 288, {0, 1, 0}, .4};
    skin.step(1. / 120, {}, {&pair, 1});
    double top = skin.positions()[0].y, bottom = skin.positions()[288].y;
    return top > 0 && bottom < 0 && top - bottom >= .4 - 1e-9 ? 0 : 4;
}
