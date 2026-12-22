#include "avatelier/body/character.hpp"
#include "avatelier/garment/garment.hpp"
#include "avatelier/pose/motion.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    try
    {
        avatelier::BodyRecipe recipe;
        const auto proxy = avatelier::evaluate_body(recipe);
        const double waist = avatelier::circumference_mm(proxy.mesh.xyz, proxy.mesh.waist);
        const auto bind = avatelier::build_character(recipe);
        const auto girths = avatelier::measure_girths(bind);
        std::cout << "Waist (mm): " << waist << ", fitted: " << girths[1] << '\n';
        if (std::abs(waist - recipe.dimensions.waist_mm) > 0.1 ||
            std::abs(girths[1] - recipe.dimensions.waist_mm) > 0.1)
            return 1;

        avatelier::MotionRig rig(recipe);
        avatelier::MotionRequest request;
        request.pose = {{"elbow.L", 30}};
        const auto posed = rig.skin(bind, rig.solve(request));
        if (posed.positions.size() != bind.positions.size())
            return 1;

        // Compile against the same recipe. The cloth run starts in its own rest pose.
        std::ifstream input(argv[1], std::ios::binary);
        if (!input)
            return 2;
        std::ostringstream source;
        source << input.rdbuf();
        auto garment = avatelier::compile_pattern(source.str(), recipe);
        int samples = 0;
        const auto last = avatelier::simulate(garment, recipe, 2, 0,
            [&](const avatelier::Motion &frame, const avatelier::Garment &) {
                std::cout << frame.frame << " strain: " << frame.peak_strain << '\n';
                ++samples;
            });
        return samples == 3 && last.frame == 2 ? 0 : 1;
    }
    catch (const avatelier::PatternError &error)
    {
        std::cerr << "Pattern line " << error.line << ": " << error.what() << '\n';
        return 1;
    }
}
