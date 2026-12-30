#include "commands.hpp"
#include <iostream>
#include <string_view>

namespace {
int usage()
{
    std::cerr << "usage:\n"
                 "  avatelier body [mannequin flags]\n"
                 "  avatelier garment pattern.ava|- [garment flags]\n"
                 "  avatelier inspect [recipe flags]\n"
                 "  avatelier recipe [recipe flags]\n"
                 "  avatelier engine list|inspect|export [engine flags]\n"
                 "  avatelier mcp\n";
    return 2;
}
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return usage();
    const std::string_view command = argv[1];
    if (command == "--version")
    {
        std::cout << AVATELIER_VERSION << '\n';
        return 0;
    }
    if (command == "body")
        return run_body(argc - 1, argv + 1);
    if (command == "garment")
        return run_garment(argc - 1, argv + 1);
    if (command == "inspect")
        return run_inspect(argc - 1, argv + 1);
    if (command == "recipe")
        return run_recipe(argc - 1, argv + 1);
    if (command == "engine")
        return run_engine(argc - 1, argv + 1);
    if (command == "mcp")
        return run_mcp();
    return usage();
}
