#include "CrashReporter.h"
#include "cmdline/cmdline.h"
#include "common/CrashHandler.h"
#include "common/CrashLog.h"
#include "common/SnapshotHash.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "desktop.hpp"

namespace avatelier {
std::vector<std::string> studioArgs;
}

int main(int argc, char **argv)
{
    if (const auto helper = eve::crash_reporter::runHelper(argc, argv))
        return *helper;

    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::cout.setf(std::ios::unitbuf);
    eve::initSystemLogging();
    (void)eve::registerBuiltinSnapshotHasher().status();
#if defined(_WIN32)
    eve::installCrashHandler();
#endif
    if (eve::crash_reporter::initialize(argc, argv) == eve::crash_reporter::Capture::Unavailable)
        eve::recordLogEvent("warn", "Native crash reporting unavailable");

    for (int i = 1; i < argc; ++i)
        avatelier::studioArgs.emplace_back(argv[i]);

    const auto dir = avatelier::desktop::executableDirectory();
    if (!avatelier::desktop::installFonts(dir)) {
        std::cerr << "Cannot install Studio fonts. Supply studio.ttc or set AVATELIER_STUDIO_FONT to a CJK font and check write access." << std::endl;
        return 1;
    }
    const auto script = dir / "load.nut";
    std::ifstream input(script, std::ios::binary);
    if (!input) {
        std::cerr << "Cannot open " << script.string() << std::endl;
        return 1;
    }
    const std::string root((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const int code = requireModInst(eve::cmd, Cmdline)->Run(dir.string(), root, false, 0, 0, "");
    eve::recordSessionEnd(code);
    return code;
}
