#include "CrashReporter.h"
#include "cmdline/cmdline.h"
#include "common/CrashHandler.h"
#include "common/CrashLog.h"
#include "common/SnapshotHash.h"
#include "launch.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace avatelier {
LiveLaunch liveLaunch;

std::filesystem::path executableDirectory()
{
#if defined(_WIN32)
    wchar_t buffer[MAX_PATH];
    DWORD length = GetModuleFileNameW(nullptr, buffer, MAX_PATH);
    if (length > 0 && length < MAX_PATH)
        return std::filesystem::path(buffer).parent_path();
#endif
#if defined(__linux__)
    std::error_code error;
    auto path = std::filesystem::read_symlink("/proc/self/exe", error);
    if (!error)
        return path.parent_path();
#endif
    return std::filesystem::current_path();
}
} // namespace avatelier

namespace {
bool isGarment(const std::string &word)
{
    return word == "oxford" || word == "hoodie" || word == "dress" || word == "blazer" || word == "outfit" ||
           word == "shirt" || word == "six";
}
bool isMode(const std::string &word)
{
    return word == "live" || word == "paced" || word == "bench" || word == "capture" || word == "movie" || word == "probe";
}
int number(const std::string &flag, const std::string &text)
{
    char *end = nullptr;
    long value = std::strtol(text.c_str(), &end, 10);
    if (!end || *end || value < 1 || value > 30) {
        std::cerr << flag << " expects an integer from 1 to 30" << std::endl;
        std::exit(2);
    }
    return int(value);
}
std::filesystem::path findRoot()
{
    auto hasPatterns = [](const std::filesystem::path &dir) {
        return std::filesystem::is_regular_file(dir / "data" / "patterns" / "oxford.ava");
    };
    for (std::filesystem::path start : {std::filesystem::current_path(), avatelier::executableDirectory()}) {
        auto dir = start;
        for (int i = 0; i < 8; ++i) {
            if (hasPatterns(dir))
                return dir;
            if (!dir.has_parent_path() || dir.parent_path() == dir)
                break;
            dir = dir.parent_path();
        }
    }
    return {};
}
void usage()
{
    std::cerr << "live [oxford|hoodie|dress|blazer|outfit|shirt|six] [live|bench|paced|capture|movie|probe]\n"
                 "     [--solver nedo|xpbd] [--steps N] [--sweeps N] [--yarn N]\n";
}
} // namespace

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

    auto &launch = avatelier::liveLaunch;
    for (int i = 1; i < argc; ++i) {
        std::string word = argv[i];
        auto take = [&](const char *flag) {
            if (i + 1 >= argc) {
                std::cerr << flag << " needs a value" << std::endl;
                usage();
                std::exit(2);
            }
            return std::string(argv[++i]);
        };
        if (word == "--solver")
            launch.solver = take("--solver");
        else if (word == "--steps")
            launch.steps = number("--steps", take("--steps"));
        else if (word == "--sweeps")
            launch.sweeps = number("--sweeps", take("--sweeps"));
        else if (word == "--yarn")
            launch.yarn = number("--yarn", take("--yarn"));
        else if (isGarment(word))
            launch.garment = word == "six" ? "6" : word == "shirt" ? "1" : word;
        else if (isMode(word))
            launch.mode = word;
        else {
            std::cerr << "Unknown argument: " << word << std::endl;
            usage();
            return 2;
        }
    }
    if (launch.solver != "" && launch.solver != "nedo" && launch.solver != "xpbd") {
        std::cerr << "--solver expects nedo or xpbd" << std::endl;
        return 2;
    }
    auto root = findRoot();
    if (root.empty()) {
        std::cerr << "Cannot find the repository. Run live from a checkout that contains data/patterns." << std::endl;
        return 1;
    }
    launch.root = root.string();

    const auto dir = avatelier::executableDirectory();
    std::ifstream input(dir / "load.nut", std::ios::binary);
    if (!input) {
        std::cerr << "Cannot open " << (dir / "load.nut").string() << std::endl;
        return 1;
    }
    const std::string script((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const int code = eve::requireModInst(eve::cmd, Cmdline)->Run(dir.string(), script, false, 0, 0, "");
    eve::recordSessionEnd(code);
    return code;
}
