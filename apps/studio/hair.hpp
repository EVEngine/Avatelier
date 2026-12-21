#pragma once
#include <array>
#include <charconv>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <glm/glm.hpp>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace eve {
// Recipe IDs 0..3 remain procedural, 4..7 are bundled, 8+seed refers
// to a generated file. Never overwrite a result referenced by a recipe.
struct StudioHair {
  using Path = std::filesystem::path;
  Path root;
  std::vector<glm::vec3> points;
  std::vector<std::array<float,2>> flow;
  std::vector<uint32_t> indices;
  int loaded = 0, pending = 0;
#ifdef _WIN32
  HANDLE process = nullptr;
  ~StudioHair() {
    if (process)
      CloseHandle(process);
  }
#endif
  Path file(int id) const {
    constexpr const char *names[] = {"round-bob", "feather-cut",
                                     "long-straight", "soft-waves"};
    if (id >= 4 && id < 8)
      return root / "hair" / (std::string(names[id - 4]) + ".glb");
    return root / "generated-hair" / (std::to_string(id - 8) + ".glb");
  }
  int latest() {
    namespace fs = std::filesystem;
    std::error_code ec;
    auto newest = fs::file_time_type::min();
    int result = 0;
    for (fs::directory_iterator it(root / "generated-hair", ec), end;
         !ec && it != end; it.increment(ec)) {
      auto path = it->path();
      if (path.extension() != ".glb") continue;
      const auto name = path.stem().wstring();
      if (name.empty() || name.size() > 9 ||
          name.find_first_not_of(L"0123456789") != std::wstring::npos)
        continue;
      auto modified = it->last_write_time(ec);
      if (!ec && modified > newest) {
        newest = modified;
        result = std::stoi(name) + 8;
      }
    }
    return result;
  }
  // Only the single primitive, tightly packed layout from hairdeck/mesh.cpp.
  bool load(int id) {
    if (id < 4)
      return false;
    if (id == loaded)
      return true;
    std::ifstream in(file(id), std::ios::binary | std::ios::ate);
    if (!in)
      return false;
    auto size = in.tellg();
    in.seekg(0);
    uint32_t h[5], b[2];
    if (!in.read((char *)h, 20) || h[0] != 0x46546c67 || h[1] != 2 ||
        size != std::streamoff(h[2]) || h[3] > 16384 || h[4] != 0x4e4f534a)
      return false;
    std::string json(h[3], ' ');
    if (!in.read(json.data(), h[3]) ||
        json.find("Avatelier HairDeck") == std::string::npos ||
        !in.read((char *)b, 8) || b[1] != 0x004e4942 || b[0] > 32000000 ||
        b[0] + 28 + h[3] != h[2])
      return false;
    auto at = json.find("\"count\":");
    uint32_t n = 0;
    if (at == std::string::npos ||
        std::from_chars(json.data() + at + 8, json.data() + json.size(), n)
                .ec != std::errc() ||
        !n || n % 4 || n > 300000 || b[0] <= 20 * n || (b[0] - 20 * n) % 12)
      return false;
    std::vector<glm::vec3> vertices(n);
    static_assert(sizeof(glm::vec3) == 12);
    std::vector<uint32_t> faces((b[0] - 20 * n) / 4);
    std::vector<std::array<float,2>> uv(n);
    if (!in.read((char *)vertices.data(), 12 * n) ||
        !in.read((char *)uv.data(), 8 * n) ||
        !in.read((char *)faces.data(), faces.size() * 4))
      return false;
    for (auto i : faces)
      if (i >= n)
        return false;
    for (auto v : vertices)
      if (!(glm::dot(v, v) < 4.f))
        return false;
    float offset = 0;
    for (uint32_t i=0;i<n;i++) {
      auto &st=uv[i];
      if (!(st[0]>=0 && st[0]<=1 && st[1]>=0 && st[1]<=1)) return false;
      if (i && i%4==0 && st[1]<uv[i-4][1]) offset+=2;
      st[0]+=offset;
    }
    flow.swap(uv);
    points.swap(vertices);
    indices.swap(faces);
    loaded = id;
    return true;
  }
  int generate() {
#ifdef _WIN32
    if (process)
      return 0;
    auto runtime = root / "hairdeck";
    auto exe = runtime / "avatelier_hairdeck.exe", models = runtime / "models";
    std::error_code ec;
    if (!std::filesystem::exists(exe, ec))
      exe = root.parent_path() /
            "hairdeck/src/hair/Release/avatelier_hairdeck.exe";
    if (!std::filesystem::exists(models, ec)) {
      for (auto dir = root; !dir.empty(); dir = dir.parent_path()) {
        auto candidate = dir / "data/hair/hairdeck";
        if (std::filesystem::is_regular_file(candidate / "dit.onnx", ec)) {
          models = candidate;
          break;
        }
        if (dir == dir.parent_path())
          break;
      }
    }
    if (!std::filesystem::is_regular_file(exe, ec) ||
        !std::filesystem::is_regular_file(models / "dit.onnx", ec))
      return -2;
    using namespace std::chrono;
    int seed =
        int(duration_cast<milliseconds>(system_clock::now().time_since_epoch())
                .count() %
            1000000000);
    std::filesystem::create_directories(root / "generated-hair", ec);
    if (ec)
      return -1;
    while (std::filesystem::exists(file(seed + 8), ec))
      ++seed;
    if (ec)
      return -1;
    auto cmd = L"\"" + exe.wstring() + L"\" \"" + models.wstring() +
               L"\" generate \"" + file(seed + 8).wstring() + L"\" 50 " +
               std::to_wstring(seed);
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    PROCESS_INFORMATION pi{};
    if (!CreateProcessW(exe.c_str(), cmd.data(), nullptr, nullptr, FALSE,
                        CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi))
      return -1;
    CloseHandle(pi.hThread);
    process = pi.hProcess;
    pending = seed + 8;
    return 0;
#else
    return -2;
#endif
  }
  int poll() {
#ifdef _WIN32
    if (process) {
      if (WaitForSingleObject(process, 0) == WAIT_TIMEOUT)
        return 0;
      DWORD status = 1;
      GetExitCodeProcess(process, &status);
      CloseHandle(process);
      process = nullptr;
      if (status == 0 && load(pending))
        return pending;
    }
#endif
    return -1;
  }
};
} // namespace eve
