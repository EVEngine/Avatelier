#include "commands.hpp"
#include "avatelier/garment/garment.hpp"
#include "parse_number.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <CLI11.hpp>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <sstream>
#include <vector>
namespace {
const char garment_usage[] =
    "usage: avatelier garment pattern.ava|- [--obj|--cloth|--check|--sewing] [--body height shoulder chest "
    "waist hip] [--fabric name] [--simulate frames] [--wind m/s] [--frames] [--no-self-contact] "
    "[--legacy-bend] [--motion walk|turn|spin|fast-spin|sit|raise|squat]\n";
}
int run_garment(int argc, char **argv)
{
    if (argc < 2 || std::string_view(argv[1]) == "--help")
    {
        std::cerr << garment_usage;
        return 2;
    }
    std::string mode = "--check";
    try
    {
        std::ifstream file;
        if (std::string_view(argv[1]) != "-")
        {
            file.open(argv[1]);
            if (!file)
                throw avatelier::PatternError(0, "cannot open pattern");
        }
        auto &input = file.is_open() ? file : std::cin;
        std::string source(262145, '\0');
        input.read(source.data(), source.size());
        if (input.bad())
            throw avatelier::PatternError(0, "read error");
        source.resize(input.gcount());
        avatelier::BodyRecipe recipe;
        auto &d = recipe.dimensions;
        std::string material, motion, simulate, wind_text;
        std::vector<std::string> body;
        bool no_self_contact = false, legacy_bend = false;
        CLI::App app{"garment"};
        app.allow_windows_style_options(false);
        auto *body_opt = app.add_option("--body", body)
                              ->type_size(5)
                              ->expected(0, 1)
                              ->multi_option_policy(CLI::MultiOptionPolicy::TakeAll);
        app.add_flag("--no-self-contact", no_self_contact);
        app.add_flag("--legacy-bend", legacy_bend);
        app.add_option("--motion", motion);
        app.add_option("--fabric", material);
        app.add_option("--simulate", simulate);
        app.add_option("--wind", wind_text);
        auto *obj = app.add_flag("--obj");
        auto *cloth = app.add_flag("--cloth");
        auto *check = app.add_flag("--check");
        auto *sewing = app.add_flag("--sewing");
        auto *frames_mode = app.add_flag("--frames");
        std::vector<char *> flags{argv[0]};
        for (int i = 2; i < argc; ++i)
            flags.push_back(argv[i]);
        try
        {
            app.parse(static_cast<int>(flags.size()), flags.data());
        }
        catch (const CLI::CallForHelp &)
        {
            std::cerr << garment_usage;
            return 2;
        }
        catch (const CLI::ParseError &)
        {
            throw avatelier::PatternError(0, "invalid arguments");
        }
        const int modes = (obj->count() > 0) + (cloth->count() > 0) + (check->count() > 0) + (sewing->count() > 0) +
                          (frames_mode->count() > 0);
        if (body.size() > 5 || obj->count() > 1 || cloth->count() > 1 || check->count() > 1 || sewing->count() > 1 ||
            frames_mode->count() > 1 || modes > 1)
            throw avatelier::PatternError(0, "duplicate argument");
        if (obj->count())
            mode = "--obj";
        else if (cloth->count())
            mode = "--cloth";
        else if (sewing->count())
            mode = "--sewing";
        else if (frames_mode->count())
            mode = "--frames";
        avatelier::SimulationOptions options;
        if (body_opt->count())
        {
            if (body.size() != 5)
                throw avatelier::PatternError(0, "expected five body measurements");
            double *slots[] = {&d.height_mm, &d.shoulder_mm, &d.chest_mm, &d.waist_mm, &d.hip_mm};
            for (int n = 0; n < 5; ++n)
                if (!parse_number(body[static_cast<std::size_t>(n)].c_str(), *slots[n]))
                    throw avatelier::PatternError(0, "expected five body measurements");
            (void)avatelier::mannequin(d);
        }
        if (no_self_contact)
            options.separation_mm = 0;
        if (legacy_bend)
            options.continuous_bending = false;
        if (!motion.empty())
        {
            using avatelier::Action;
            if (motion == "walk")
                options.action = Action::Walk;
            else if (motion == "turn")
                options.action = Action::Turn;
            else if (motion == "spin")
                options.action = Action::Spin;
            else if (motion == "fast-spin")
                options.action = Action::FastSpin;
            else if (motion == "sit")
                options.action = Action::Sit;
            else if (motion == "raise")
                options.action = Action::Raise;
            else if (motion == "squat")
                options.action = Action::Squat;
            else
                throw avatelier::PatternError(0, "unknown motion");
        }
        int frames = 0;
        double wind = 0;
        if (!simulate.empty())
        {
            double n;
            if (!parse_number(simulate.c_str(), n) || n < 1 || n > 1440 || n != std::floor(n))
                throw avatelier::PatternError(0, "expected 1..1440 frames");
            frames = int(n);
        }
        if (!wind_text.empty())
        {
            if (!parse_number(wind_text.c_str(), wind) || std::abs(wind) > 10)
                throw avatelier::PatternError(0, "expected wind in -10..10 m/s");
        }
        auto g = avatelier::compile_pattern(source, recipe);
        if (!material.empty())
        {
            try
            {
                g.fabric = avatelier::fabric_preset(material);
            }
            catch (const std::invalid_argument &)
            {
                throw avatelier::PatternError(0, "unknown fabric");
            }
        }
        if (!frames && (options.action != avatelier::Action::Still || !options.continuous_bending ||
                        options.separation_mm == 0 || wind != 0 || mode == "--frames"))
            throw avatelier::PatternError(0, "expected --simulate");
        if (frames)
        {
            auto emit = [&](const avatelier::Motion &m, const avatelier::Garment &mesh) {
                if (mode != "--frames" && !(mode == "--check" && m.frame == frames))
                    return;
                std::cout << std::setprecision(9) << R"({"fabric":")" << mesh.fabric.name << R"(","frame":)" << m.frame
                          << R"(,"time_s":)" << m.seconds << R"(,"wind_m_s":)" << m.wind << R"(,"mass_g":)" << m.mass_g
                          << R"(,"hem_y_mm":)" << m.hem_y_mm << R"(,"hem_z_mm":)" << m.hem_z_mm
                          << R"(,"max_abs_strain":)" << m.peak_strain << R"(,"contact_projections":)"
                          << m.contact_projections;
                if (mode == "--frames")
                {
                    if (!m.body_mm.empty())
                    {
                        std::cout << R"(,"yaw_rad":)" << m.yaw_rad << R"(,"body_mm":[)";
                        bool sep = false;
                        for (auto p : m.body_mm)
                            for (double v : p)
                            {
                                if (sep)
                                    std::cout << ',';
                                std::cout << v;
                                sep = true;
                            }
                        std::cout << ']';
                    }
                    std::cout << R"(,"positions_mm":[)";
                    bool first = true;
                    for (auto &p : mesh.positions_mm)
                        for (double x : p)
                        {
                            if (!first)
                                std::cout << ',';
                            first = false;
                            std::cout << x;
                        }
                    std::cout << ']';
                }
                std::cout << "}\n";
            };
            avatelier::simulate(g, recipe, frames, wind, emit, options);
            if (mode == "--check" || mode == "--frames")
                return std::cout.flush() ? 0 : 1;
        }
        if (mode == "--check")
            g.report(std::cout);
        else if (mode == "--sewing")
            g.sewing_svg(std::cout);
        else if (mode == "--obj")
            g.obj(std::cout);
        else if (mode == "--cloth")
            g.cloth_model(std::cout);
        else
            throw avatelier::PatternError(0, "unknown output mode");
        return std::cout.flush() ? 0 : 1;
    }
    catch (const std::invalid_argument &)
    {
        std::cerr << R"({"ok":false,"line":0,"error":"invalid body dimensions"})" << std::endl;
        return 2;
    }
    catch (const avatelier::PatternError &e)
    {
        std::cerr << R"({"ok":false,"line":)" << e.line << R"(,"error":")" << e.what() << "\"}\n";
        return 2;
    }
}
