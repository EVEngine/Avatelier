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

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace avatelier {
std::vector<std::string> studioArgs;

std::filesystem::path executableDirectory()
{
#if defined(_WIN32)
    wchar_t buffer[MAX_PATH];
    DWORD length = GetModuleFileNameW(nullptr, buffer, MAX_PATH);
    if (length > 0 && length < MAX_PATH)
        return std::filesystem::path(buffer).parent_path();
#endif
    return std::filesystem::current_path();
}

bool copyIfMissing(const std::filesystem::path &from, const std::filesystem::path &to)
{
    std::error_code error;
    if (std::filesystem::is_regular_file(to))
        return true;
    std::filesystem::copy_file(from, to, error);
    return !error;
}

bool installFonts(const std::filesystem::path &dir)
{
#if defined(_WIN32)
    wchar_t windows[MAX_PATH];
    UINT length = GetWindowsDirectoryW(windows, MAX_PATH);
    if (length == 0 || length >= MAX_PATH)
        return false;
    const auto fonts = std::filesystem::path(windows) / L"Fonts";
    const auto face = dir / "studio.ttc";
    const auto title = dir / "title.ttf";
    if (!copyIfMissing(fonts / L"msyh.ttc", face))
        return false;
    return copyIfMissing(fonts / L"bahnschrift.ttf", title) || copyIfMissing(face, title);
#else
    (void)dir;
    return true;
#endif
}
} // namespace avatelier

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

    const auto dir = avatelier::executableDirectory();
    if (!avatelier::installFonts(dir)) {
        std::cerr << "Cannot copy the workbench fonts" << std::endl;
        return 1;
    }
    const auto script = dir / "load.nut";
    std::ifstream input(script, std::ios::binary);
    if (!input) {
        std::cerr << "Cannot open " << script.string() << std::endl;
        return 1;
    }
    const std::string root((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const int code = eve::requireModInst(eve::cmd, Cmdline)->Run(dir.string(), root, false, 0, 0, "");
    eve::recordSessionEnd(code);
    return code;
}
