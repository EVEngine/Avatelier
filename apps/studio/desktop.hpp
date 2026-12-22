#pragma once
#include "../desktop_paths.hpp"

namespace avatelier::desktop {
inline bool installFonts(const fs::path& dir) {
    auto face = dir / "studio.ttc", title = dir / "title.ttf";
    auto ensure = [](const fs::path& from, const fs::path& to) {
        std::error_code error;
        return fs::is_regular_file(to, error) || fs::copy_file(from, to, error);
    };
    if (auto font = std::getenv("AVATELIER_STUDIO_FONT"))
        if (!ensure(font, face)) return false;
#ifdef _WIN32
    wchar_t windows[MAX_PATH];
    auto length = GetWindowsDirectoryW(windows, MAX_PATH);
    if (length && length < MAX_PATH) {
        auto fonts = fs::path(windows) / "Fonts";
        ensure(fonts / "msyh.ttc", face);
        ensure(fonts / "bahnschrift.ttf", title);
    }
#elif defined(__APPLE__)
    ensure("/System/Library/Fonts/PingFang.ttc", face);
    ensure("/System/Library/Fonts/STHeiti Light.ttc", face);
    ensure("/System/Library/Fonts/Helvetica.ttc", title);
#else
    for (const auto* font : {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                             "/usr/share/fonts/google-noto-cjk/NotoSansCJK-Regular.ttc",
                             "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
                             "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"})
        if (ensure(font, face)) break;
    ensure("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", title);
#endif
    return fs::is_regular_file(face) && ensure(face, title);
}
} // namespace avatelier::desktop
