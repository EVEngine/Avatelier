#include "avatelier/body/mannequin.hpp"
#include "avatelier/body/body.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
using namespace avatelier;
void check(bool ok)
{
    if (!ok)
        throw std::runtime_error("mannequin invariant failed");
}
int main()
{
    auto base = mannequin();
    for (Dimensions d : {Dimensions{}, Dimensions{1580, 365, 850, 690, 930}, Dimensions{1900, 500, 1150, 1020, 1100},
                         Dimensions{1400, 320, 700, 550, 750}, Dimensions{2100, 540, 1300, 1250, 1350}})
    {
        auto m = mannequin(d);
        check(m.triangles == base.triangles && m.waist == base.waist && m.chest == base.chest && m.hip == base.hip &&
              m.shoulders == base.shoulders);
        auto close = [](double x, double y) { check(std::abs(x - y) < .01); };
        close(circumference_mm(m.xyz, m.chest), d.chest_mm);
        close(circumference_mm(m.xyz, m.waist), d.waist_mm);
        close(circumference_mm(m.xyz, m.hip), d.hip_mm);
        close((m.xyz[3 * m.shoulders[0]] - m.xyz[3 * m.shoulders[m.sides / 2]]) * 1000, d.shoulder_mm);
        double ymax = 0;
        for (size_t i = 1; i < m.xyz.size(); i += 3)
        {
            check(m.xyz[i] >= 0);
            ymax = std::max(ymax, double(m.xyz[i]));
        }
        close(ymax * 1000, d.height_mm);
        std::map<std::pair<unsigned, unsigned>, int> edges;
        for (auto tri : m.triangles)
            for (int i = 0; i < 3; i++)
            {
                auto a = tri[i], b = tri[(i + 1) % 3];
                check(a < m.xyz.size() / 3 && a != b);
                ++edges[{a, b}];
            }
        for (auto [edge, count] : edges)
            check(count == 1 && edges.at({edge.second, edge.first}) == 1);
    }
    try
    {
        mannequin({-1});
        return 1;
    }
    catch (const std::invalid_argument &)
    {
    }
}
