#include "commands.hpp"
#include "avatelier/body/engine.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <CLI11.hpp>
#include <fstream>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

namespace
{
const char engine_usage[] =
    "usage: avatelier engine list|inspect|export [--engine avatelier|momentum|metahuman] "
    "[--package dir] [--glb file]\n";
}

int run_engine(int argc, char **argv)
{
    if (argc < 2 || std::string_view(argv[1]) == "--help")
    {
        std::cerr << engine_usage;
        return 2;
    }
    try
    {
        const std::string action = argv[1];
        std::string engine = "avatelier", package, glb;
        CLI::App app{"engine"};
        app.allow_windows_style_options(false);
        app.add_option("--engine", engine);
        app.add_option("--package", package);
        app.add_option("--glb", glb);
        std::vector<char *> flags{argv[0]};
        for (int i = 2; i < argc; ++i)
            flags.push_back(argv[i]);
        try
        {
            app.parse(static_cast<int>(flags.size()), flags.data());
        }
        catch (const CLI::CallForHelp &)
        {
            std::cerr << engine_usage;
            return 2;
        }
        catch (const CLI::ParseError &)
        {
            throw std::invalid_argument("invalid arguments");
        }
        if (action == "list")
        {
            std::cout << "{\"ok\":true,\"engines\":[";
            const auto engines = avatelier::list_engines();
            for (size_t i = 0; i < engines.size(); ++i)
            {
                if (i)
                    std::cout << ',';
                std::cout << "{\"id\":\"" << engines[i].name << "\",\"requires_package\":"
                          << (engines[i].requires_package ? "true" : "false") << ",\"license\":\"" << engines[i].license
                          << "\"}";
            }
            std::cout << "]}\n";
            return std::cout ? 0 : 1;
        }
        const auto id = avatelier::parse_engine(engine);
        if (id != avatelier::BodyEngineId::avatelier && package.empty())
            throw std::invalid_argument("local package required");
        const auto surface = avatelier::load_engine_surface(id, package);
        avatelier::EnginePackage manifest;
        if (!package.empty())
            manifest = avatelier::read_engine_package(package);
        const auto measures = avatelier::measure_engine_surface(surface, manifest);
        if (action == "inspect")
        {
            std::cout << avatelier::inspect_engine_json(surface, measures) << '\n';
            return std::cout ? 0 : 1;
        }
        if (action == "export")
        {
            if (glb.empty())
                throw std::invalid_argument("export requires --glb");
            std::ofstream output(glb, std::ios::binary);
            if (!output)
                throw std::invalid_argument("cannot write GLB");
            avatelier::write_engine_glb(surface, output);
            return output ? 0 : 1;
        }
        throw std::invalid_argument("unknown engine action");
    }
    catch (const std::exception &error)
    {
        std::cerr << "{\"ok\":false,\"error\":\"";
        for (unsigned char ch : std::string_view(error.what()))
        {
            if (ch == '"' || ch == '\\')
                std::cerr << '\\' << static_cast<char>(ch);
            else if (ch >= 0x20)
                std::cerr << static_cast<char>(ch);
        }
        std::cerr << "\"}\n";
        return 2;
    }
}
