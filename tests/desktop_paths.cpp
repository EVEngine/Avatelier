#include "../apps/studio/desktop.hpp"
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    namespace fs = std::filesystem;
    using namespace avatelier::desktop;
    if (argc != 3 || !fs::equivalent(executableDirectory(), argv[1])) return 1;
    if (pathFromUtf8("\xE5\x8A\xA8\xE4\xBD\x9C 1.csv").u8string() != u8"\u52A8\u4F5C 1.csv") return 6;
    const fs::path dir = argv[2];
    fs::create_directories(dir / "Release");
    auto single = worker(dir, "test_helper");
    auto multi = dir / "Release" / single.filename();
    fs::remove(single);
    std::ofstream(multi) << "multi";
    if (worker(dir, "test_helper") != multi) return 2;
    std::ofstream(single) << "single";
    if (worker(dir, "test_helper") != single) return 3;
    // The loader must preserve a supplied font and resolve a custom CJK file.
    fs::remove(dir / "studio.ttc");
    std::ofstream(dir / "custom.ttc") << "custom";
    std::ofstream(dir / "title.ttf") << "title";
    if (!installFonts(dir)) return 4;
    std::string face, title;
    std::ifstream(dir / "studio.ttc") >> face;
    std::ifstream(dir / "title.ttf") >> title;
    return face == "custom" && title == "title" ? 0 : 5;
}
