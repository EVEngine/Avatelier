#include "avatelier/anatomy.hpp"
#include <charconv>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
int main(int argc, char **argv)
{
    avatelier::BodyRecipe recipe;
    auto &d = recipe.dimensions;
    int i = 1;
    auto read = [&](double &value) {
        if (i >= argc)
            return false;
        std::string_view text(argv[i++]);
        auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
        return ec == std::errc{} && end == text.data() + text.size();
    };
    if (i < argc && !std::string_view(argv[i]).starts_with("--"))
    {
        for (double *v : {&d.height_mm, &d.shoulder_mm, &d.chest_mm, &d.waist_mm, &d.hip_mm})
            if (!read(*v))
                return 2;
    }
    while (i < argc)
    {
        std::string_view flag(argv[i++]);
        if (flag != "--left-arm" && flag != "--right-arm")
        {
            std::cerr << "usage: avatelier_mannequin [height shoulder chest waist hip] [--left-arm upperScale "
                         "forearmScale muscleMM tendonMM fatMM] [--right-arm ...]\n";
            return 2;
        }
        auto &c = flag == "--left-arm" ? recipe.left : recipe.right;
        for (double *v : {&c.upper_scale, &c.forearm_scale, &c.muscle_mm, &c.tendon_mm, &c.fat_mm})
            if (!read(*v))
                return 2;
    }
    try
    {
        auto m = avatelier::evaluate_body(recipe).mesh;
        std::cout << std::setprecision(9) << "# Avatelier mannequin v1, metres, Y up\n";
        for (size_t i = 0; i < m.xyz.size(); i += 3)
            std::cout << "v " << m.xyz[i] << " " << m.xyz[i + 1] << " " << m.xyz[i + 2] << "\n";
        for (auto t : m.triangles)
            std::cout << "f " << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "\n";
        return std::cout ? 0 : 1;
    }
    catch (const std::invalid_argument &e)
    {
        std::cerr << e.what() << "\n";
        return 2;
    }
}
