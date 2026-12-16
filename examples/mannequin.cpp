#include "avatelier/mannequin.hpp"
#include "avatelier/body.hpp"
#include <charconv>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
int main(int argc, char **argv)
{
    avatelier::Dimensions d;
    if (argc != 1 && argc != 6)
    {
        std::cerr << "usage: avatelier_mannequin [height shoulder chest waist hip] (mm)\n";
        return 2;
    }
    if (argc == 6)
    {
        int i = 1;
        for (double *value : {&d.height_mm, &d.shoulder_mm, &d.chest_mm, &d.waist_mm, &d.hip_mm})
        {
            std::string_view text(argv[i++]);
            auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), *value);
            if (ec != std::errc{} || end != text.data() + text.size())
                return 2;
        }
    }
    try
    {
        auto m = avatelier::mannequin(d);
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
