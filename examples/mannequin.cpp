#include "avatelier/character.hpp"
#include <charconv>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
int main(int argc, char **argv)
{
    avatelier::BodyRecipe recipe;
    auto &d = recipe.dimensions;
    bool fatMap = false;
    bool dump = false, surface = false;
    std::string glb;
    std::string_view layer;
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
        if (flag == "--fat-map")
        {
            fatMap = true;
            surface = true;
            continue;
        }
        if (flag == "--surface")
        {
            surface = true;
            continue;
        }
        if (flag == "--glb" && i < argc)
        {
            glb = argv[i++];
            continue;
        }
        if ((flag == "--muscle" || flag == "--fat") && i < argc)
        {
            std::string key = argv[i++];
            double value;
            if (!read(value))
                return 2;
            (flag == "--muscle" ? recipe.muscles : recipe.fat)[key] = value;
            continue;
        }
        if (flag == "--layer")
        {
            if (i >= argc)
                return 2;
            layer = argv[i++];
            if (layer != "bones" && layer != "muscles" && layer != "tendons" && layer != "anatomy")
                return 2;
            continue;
        }
        if (flag == "--skeleton")
        {
            dump = true;
            continue;
        }
        if (flag == "--definition")
        {
            if (!read(recipe.definition))
                return 2;
            continue;
        }
        if (flag == "--legs")
        {
            if (!read(recipe.legs.thigh_scale) || !read(recipe.legs.shin_scale))
                return 2;
            continue;
        }
        if (flag != "--left-arm" && flag != "--right-arm")
        {
            std::cerr
                << "usage: avatelier_mannequin [height shoulder chest waist hip] [--left-arm upperScale "
                   "forearmScale muscleMM tendonMM fatMM] [--right-arm ...] [--legs thighScale shinScale] "
                   "[--muscle name scale] [--fat region mm] [--definition gain] [--surface | --fat-map | --glb file | "
                   "--skeleton | --layer "
                   "bones|muscles|tendons|anatomy]\n";
            return 2;
        }
        auto &c = flag == "--left-arm" ? recipe.left : recipe.right;
        for (double *v : {&c.upper_scale, &c.forearm_scale, &c.muscle_mm, &c.tendon_mm, &c.fat_mm})
            if (!read(*v))
                return 2;
    }
    try
    {
        if (int(surface) + int(!glb.empty()) + int(dump) + int(!layer.empty()) > 1)
            return 2;
        if (surface || !glb.empty())
        {
            const auto m = avatelier::build_character(recipe);
            if (!glb.empty())
            {
                std::ofstream file(glb, std::ios::binary);
                if (!file)
                {
                    std::cerr << "cannot open GLB output\n";
                    return 1;
                }
                avatelier::write_glb(m, file);
                file.close();
                return file ? 0 : 1;
            }
            std::cout << std::setprecision(9);
            if (fatMap)
                for (auto value : m.fat_mm)
                    std::cout << "# fat_mm " << value << "\n";
            for (auto p : m.positions)
                std::cout << "v " << p[0] << " " << p[1] << " " << p[2] << "\n";
            for (auto t : m.triangles)
                std::cout << "f " << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "\n";
            return std::cout ? 0 : 1;
        }
        if (recipe.definition != 1 || !recipe.fat.empty() || (!recipe.muscles.empty() && layer.empty()))
            return 2;
        if (!layer.empty())
        {
            if (dump)
                return 2;
            unsigned base = 1;
            std::cout << std::setprecision(9) << "# Avatelier internal proxies, metres, Y up\n";
            for (auto &part : avatelier::anatomy_geometry(recipe))
            {
                auto group = part.tissue == avatelier::Tissue::bone     ? "bones"
                             : part.tissue == avatelier::Tissue::muscle ? "muscles"
                                                                        : "tendons";
                if (layer != "anatomy" && layer != group)
                    continue;
                std::cout << "o " << part.name << "\ng " << group << "\n";
                for (std::size_t j = 0; j < part.xyz.size(); j += 3)
                    std::cout << "v " << part.xyz[j] << " " << part.xyz[j + 1] << " " << part.xyz[j + 2] << "\n";
                for (auto t : part.triangles)
                    std::cout << "f " << base + t[0] << " " << base + t[1] << " " << base + t[2] << "\n";
                base += static_cast<unsigned>(part.xyz.size() / 3);
            }
            return std::cout ? 0 : 1;
        }
        auto snapshot = avatelier::evaluate_body(recipe);
        if (dump)
        {
            auto point = [](avatelier::PointMm p) { std::cout << "[" << p.x << "," << p.y << "," << p.z << "]"; };
            std::cout << std::setprecision(12)
                      << "{\"schema\":1,\"unit\":\"mm\",\"up\":\"Y\",\"forward\":\"+Z\",\"joints\":[";
            bool first = true;
            for (const auto &j : snapshot.skeleton.joints)
            {
                if (!first)
                    std::cout << ",";
                first = false;
                std::cout << "{\"name\":\"" << j.name << "\",\"parent\":" << j.parent << ",\"local\":";
                point(j.local_mm);
                std::cout << ",\"world\":";
                point(j.world_mm);
                std::cout << "}";
            }
            std::cout << "]}\n";
            return std::cout ? 0 : 1;
        }
        const auto &m = snapshot.mesh;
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
    catch (const std::exception &e)
    {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
