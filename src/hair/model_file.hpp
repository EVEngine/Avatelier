#pragma once
#include "tensor/OnnxModel.h"
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <memory>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "weight_index.hpp"
#include <windows.h>
#endif

namespace hairdeck
{
// Mapped initializers share the view. Other loads own their parsed tensors.
inline eve::Result<std::unique_ptr<eve::tensor::OnnxModel>> loadModel(const std::filesystem::path &path,
                                                                      size_t limit = 512ull << 20,
                                                                      std::future<void> *release = nullptr)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    auto parse = [&](std::span<const uint8_t> bytes, bool mapped) {
        auto ready = Clock::now();
        auto result = eve::tensor::OnnxModel::load(bytes, {.maxModelBytes = limit});
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
            std::cerr << "mapped=" << mapped
                      << " read_ms=" << std::chrono::duration<double, std::milli>(ready - start).count()
                      << " parse_ms="
                      << std::chrono::duration<double, std::milli>(Clock::now() - ready).count() << '\n';
        return result;
    };
#ifdef _WIN32
    using Handle = std::unique_ptr<void, decltype(&CloseHandle)>;
    HANDLE raw = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING,
                             FILE_ATTRIBUTE_NORMAL | FILE_FLAG_SEQUENTIAL_SCAN, nullptr);
    if (raw != INVALID_HANDLE_VALUE)
    {
        Handle file(raw, CloseHandle);
        LARGE_INTEGER size{};
        if (!GetFileSizeEx(file.get(), &size) || size.QuadPart <= 0 || uint64_t(size.QuadPart) > limit)
            throw std::runtime_error("Invalid model size");
        Handle mapping(CreateFileMappingW(file.get(), nullptr, PAGE_READONLY, 0, 0, nullptr), CloseHandle);
        if (mapping)
        {
            std::shared_ptr<const void> view(MapViewOfFile(mapping.get(), FILE_MAP_READ, 0, 0, 0),
                                             UnmapViewOfFile);
            if (view)
            {
                std::span<const uint8_t> bytes{static_cast<const uint8_t *>(view.get()),
                                               size_t(size.QuadPart)};
#ifdef AVATELIER_HAIRDECK_VULKAN
                if (path.filename() == "dit.onnx" && std::getenv("AVATELIER_HAIRDECK_NATIVE_WEIGHTS") &&
                    !std::getenv("AVATELIER_HAIRDECK_NO_DISK_CACHE"))
                {
                    WeightIndex index(path, view);
                    auto result = parse(bytes, true);
                    if (result.ok())
                        index.finish(bytes);
                    return result;
                }
#endif
                auto result = parse(bytes, true);
                // The ordinary importer owns its tensors. Unmap concurrently
                // with the first upload, with a join owned by the caller.
                if (release && result.ok())
                    *release = std::async(std::launch::async,
                                          [mapping = std::move(view)]() mutable { mapping.reset(); });
                return result;
            }
        }
    }
#endif
    auto size = std::filesystem::file_size(path);
    if (!size || size > limit)
        throw std::runtime_error("Invalid model size");
    auto bytes = std::make_unique_for_overwrite<uint8_t[]>(size);
    if (!std::ifstream(path, std::ios::binary).read(reinterpret_cast<char *>(bytes.get()), size))
        throw std::runtime_error("Cannot read " + path.string());
    return parse({bytes.get(), size_t(size)}, false);
}
} // namespace hairdeck
