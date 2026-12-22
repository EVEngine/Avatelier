#pragma once

#include <cstdlib>
#include <filesystem>
#include <string>
#include <string_view>

#if defined(__APPLE__)
#include <mach-o/dyld.h>
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace avatelier::desktop {
namespace fs = std::filesystem;

// SDL and Kimodo return UTF-8 bytes even on Windows.
inline fs::path pathFromUtf8(std::string_view text) {
    return fs::path(std::u8string(text.begin(), text.end()));
}

inline fs::path executableDirectory() {
#ifdef _WIN32
    std::wstring path(32768, L'\0');
    auto size = GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size()));
    if (size && size < path.size()) return fs::path(path.substr(0, size)).parent_path();
#elif defined(__APPLE__)
    uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);
    std::string path(size, '\0');
    if (_NSGetExecutablePath(path.data(), &size) == 0)
        return fs::canonical(path.c_str()).parent_path();
#elif defined(__linux__)
    std::error_code error;
    auto path = fs::read_symlink("/proc/self/exe", error);
    if (!error) return path.parent_path();
#endif
    return fs::current_path();
}

inline fs::path worker(const fs::path& dir, std::string name) {
#ifdef _WIN32
    name += ".exe";
#endif
    for (const auto* config : {"", "Release", "RelWithDebInfo", "Debug", "MinSizeRel"}) {
        auto path = dir / config / name;
        std::error_code error;
        if (fs::is_regular_file(path, error)) return path;
    }
    return dir / name;
}

} // namespace avatelier::desktop
