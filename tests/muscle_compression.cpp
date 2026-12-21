#include "muscle_belly.hpp"
#include <iostream>
#include <numbers>
#include <numeric>
#include <stdexcept>
using namespace avatelier;
using namespace avatelier::field;
int main(int argc, char **argv)
try
{
    bool mesh = argc == 2 && std::string(argv[1]) == "--mesh";
    auto parts = anatomy_geometry({});
    auto it = std::find_if(parts.begin(), parts.end(), [](auto &m) { return m.name == "deltoid_lateral.L"; });
    if (it == parts.end())
        throw std::runtime_error("missing deltoid");
    auto &m = *it;
    std::vector<int> ids(m.xyz.size() / 3);
    std::iota(ids.begin(), ids.end(), 0);
    Nodes rest;
    for (int i : ids)
        rest.push_back(read(m, i));
    Belly belly(ids, 0, rest);
    std::vector<bool> fixed(ids.size());
    fixed.front() = fixed.back() = true;
    const auto &rings = belly.rows;
    size_t mid = rings.size() / 2;
    auto axis = unit(rest.back() - rest.front());
    auto width = unit(cross(axis, {0, 0, 1}));
    auto depth = cross(axis, width);
    const double volume = muscle_volume_mm3(m);
    if (mesh)
        for (auto f : m.triangles)
            std::cout << "f " << f[0] << " " << f[1] << " " << f[2] << "\n";
    for (int frame = 0; frame <= 20; frame++)
    {
        // Drive only the centerline. Keep the cross sections intact for the
        // control, and apply the shoulder solver's transverse response separately.
        Nodes control = rest;
        P offset{};
        for (size_t i = 1; i < rings.size(); i++)
        {
            double t = (i - .5) / (rings.size() - 1);
            double shorten = .015 * frame * std::pow(std::sin(t * std::numbers::pi), 2);
            offset = offset + (rings[i - 1].center(rest) - rings[i].center(rest)) * shorten;
            for (int j : rings[i].loop)
                control[j] = rest[j] + offset;
        }
        control.back() = rest.back() + offset;
        auto solved = control;
        for (int pass = 0; pass < 80; pass++)
            belly.relax(solved, fixed, .08);
        auto measure = [&](const Nodes &x) {
            auto part = m;
            for (int i : ids)
                write(part, i, x[i]);
            return muscle_volume_mm3(part) / volume;
        };
        auto ratio = len(rings[mid].area(solved, rings[mid].center(solved))) / belly.areas[mid];
        auto length = len(control.back() - control.front()) / len(rest.back() - rest.front());
        double before = measure(control), after = measure(solved);
        if (!(std::isfinite(after) && std::abs(after - 1) < .03 && ratio >= .999 &&
              len(solved.front() - control.front()) == 0 && len(solved.back() - control.back()) == 0))
            throw std::runtime_error("compression response");
        if (frame == 20 && !(ratio > 1.25 && std::abs(after - 1) < std::abs(before - 1)))
            throw std::runtime_error("belly response");
        if (!mesh)
            std::cout << frame << " length=" << length << " area=" << ratio << " volume_before=" << before
                      << " volume_after=" << after << "\n";
        else
        {
            std::cout << "s " << frame << " " << length << " " << ratio << " " << before << " " << after << "\n";
            for (int i : ids)
            {
                std::cout << "v " << frame;
                for (auto p : {control[i], solved[i]})
                {
                    auto q = p - rest.front();
                    std::cout << " " << dot(axis, q) << " " << dot(width, q) << " " << dot(depth, q);
                }
                std::cout << "\n";
            }
        }
    }
}
catch (const std::exception &e)
{
    std::cerr << e.what() << "\n";
    return 1;
}
