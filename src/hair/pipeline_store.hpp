#pragma once

#include <vulkan/vulkan.hpp>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <span>
#include <string>
#include <vector>

namespace hairdeck
{
// Application-private, disposable cache. Only use a trusted per-user directory.
// Store the exact post-specialization GLSL alongside SPIR-V. Vulkan's opaque
// pipeline data is independent of the shader compiler and may be header-only.
class PipelineStore
{
    using Path = std::filesystem::path;
    using Bytes = std::vector<uint8_t>;
    using Words = std::vector<uint32_t>;
    using Clock = std::chrono::steady_clock;
    static constexpr size_t limit = 32u << 20;
    static constexpr uint32_t maxEntries = 512;
    Path path;
    vk::UniquePipelineCache cache;
    std::map<std::string, Words> shaders;
    bool dirty = false;
    bool driverOnly = false;
    size_t hits = 0, loaded = 0, saved = 0;
    std::chrono::duration<double, std::milli> loadTime{};

    static Path directory()
    {
        if (const auto *p = std::getenv("AVATELIER_HAIRDECK_CACHE_DIR"))
            return p;
#ifdef _WIN32
        if (const auto *p = std::getenv("LOCALAPPDATA"))
            return Path(p) / "Avatelier" / "HairDeck";
#else
        if (const auto *p = std::getenv("XDG_CACHE_HOME"))
            return Path(p) / "avatelier" / "hairdeck";
        if (const auto *p = std::getenv("HOME"))
            return Path(p) / ".cache" / "avatelier" / "hairdeck";
#endif
        return {};
    }

    static std::string key(const vk::PhysicalDeviceProperties &p)
    {
        std::string id = "v1-" + std::to_string(p.vendorID) + "-" + std::to_string(p.deviceID) + "-" +
                         std::to_string(p.driverVersion) + "-" + std::to_string(sizeof(void *)) + "-";
        for (auto b : p.pipelineCacheUUID)
        {
            id += "0123456789abcdef"[b >> 4];
            id += "0123456789abcdef"[b & 15];
        }
        return id + "-" HAIRDECK_SHADERC_ID;
    }

    // Detect torn writes and accidental corruption before handing bytes to the driver.
    static uint32_t checksum(std::span<const uint8_t> bytes)
    {
        uint32_t result = 2166136261u;
        for (auto b : bytes)
            result = (result ^ b) * 16777619u;
        return result;
    }

    struct Reader
    {
        std::span<const uint8_t> data;
        std::span<const uint8_t> take(size_t n)
        {
            if (n > data.size())
                throw std::runtime_error("truncated record");
            auto part = data.first(n);
            data = data.subspan(n);
            return part;
        }
        uint32_t word()
        {
            uint32_t n;
            std::memcpy(&n, take(4).data(), 4);
            return n;
        }
    };

    void restore(vk::Device device, const vk::PhysicalDeviceProperties &p)
    {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        if (!in)
            return;
        auto size = in.tellg();
        if (size < 12 || size > std::streamoff(limit))
            throw std::runtime_error("invalid cache size");
        Bytes file(static_cast<size_t>(size));
        if (!in.seekg(0).read(reinterpret_cast<char *>(file.data()), size))
            throw std::runtime_error("cache read failed");
        Reader r{file};
        const auto expected = r.word();
        if (expected != checksum(r.data))
            throw std::runtime_error("cache checksum mismatch");
        auto id = key(p);
        if (std::memcmp(r.take(id.size()).data(), id.data(), id.size()))
            throw std::runtime_error("incompatible device or compiler");
        auto blob = r.take(r.word());
        if (!blob.empty())
        {
            Reader header{blob};
            if (header.word() != 32 || header.word() != VK_PIPELINE_CACHE_HEADER_VERSION_ONE ||
                header.word() != p.vendorID || header.word() != p.deviceID ||
                std::memcmp(header.take(VK_UUID_SIZE).data(), p.pipelineCacheUUID.data(), VK_UUID_SIZE))
                throw std::runtime_error("invalid Vulkan cache header");
        }
        auto count = r.word();
        if (count > maxEntries)
            throw std::runtime_error("too many shader records");
        std::map<std::string, Words> entries;
        for (uint32_t i = 0; i < count; ++i)
        {
            auto source = r.take(r.word());
            auto binary = r.take(r.word());
            if (source.empty() || binary.size() < 20 || binary.size() % 4 ||
                Reader{binary}.word() != 0x07230203)
                throw std::runtime_error("invalid shader record");
            Words words(binary.size() / 4);
            std::memcpy(words.data(), binary.data(), binary.size());
            entries.emplace(std::string(reinterpret_cast<const char *>(source.data()), source.size()),
                            std::move(words));
        }
        if (!r.data.empty())
            throw std::runtime_error("unexpected cache tail");
        cache = device.createPipelineCacheUnique({{}, blob.size(), blob.empty() ? nullptr : blob.data()});
        loaded = blob.size();
        shaders.swap(entries);
    }

    void write(vk::Device device)
    {
        auto blob = device.getPipelineCacheData(*cache);
        if (blob.size() > limit || shaders.size() > maxEntries)
            return;
        Bytes file(4);
        auto append = [&](const void *ptr, size_t n) {
            if (n > limit - file.size())
                throw std::runtime_error("cache size limit");
            const auto *data = static_cast<const uint8_t *>(ptr);
            if (n)
                file.insert(file.end(), data, data + n);
        };
        auto record = [&](const void *ptr, size_t n) {
            auto size = static_cast<uint32_t>(n);
            append(&size, 4);
            append(ptr, n);
        };
        auto id = path.stem().string();
        append(id.data(), id.size());
        record(blob.data(), blob.size());
        uint32_t count = static_cast<uint32_t>(shaders.size());
        append(&count, 4);
        for (auto &[source, binary] : shaders)
        {
            record(source.data(), source.size());
            record(binary.data(), binary.size() * 4);
        }
        auto sum = checksum(std::span(file).subspan(4));
        std::memcpy(file.data(), &sum, 4);
        std::filesystem::create_directories(path.parent_path());
        Path tmp = path;
        tmp += "." + std::to_string(std::random_device{}()) + ".tmp";
        try
        {
            std::ofstream out;
            out.exceptions(std::ios::badbit | std::ios::failbit);
            out.open(tmp, std::ios::binary | std::ios::trunc);
            out.write(reinterpret_cast<const char *>(file.data()), file.size());
            out.close();
            std::filesystem::rename(tmp, path);
            saved = blob.size();
        }
        catch (...)
        {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            throw;
        }
    }

  public:
    void open(vk::Device device, const vk::PhysicalDeviceProperties &p)
    {
        if (std::getenv("AVATELIER_HAIRDECK_NO_DISK_CACHE"))
            return;
        auto start = Clock::now();
        driverOnly = std::getenv("AVATELIER_HAIRDECK_DRIVER_ONLY") != nullptr;
        try
        {
            auto root = directory();
            if (root.empty())
                return;
            path = root / (key(p) + ".bin");
            restore(device, p);
        }
        catch (const std::exception &e)
        {
            std::cerr << "Ignoring HairDeck cache: " << e.what() << '\n';
        }
        if (!cache && !path.empty())
        {
            try
            {
                cache = device.createPipelineCacheUnique({});
            }
            catch (const std::exception &e)
            {
                std::cerr << "Vulkan cache unavailable: " << e.what() << '\n';
            }
        }
        loadTime = Clock::now() - start;
    }
    vk::PipelineCache handle() const
    {
        return cache ? *cache : vk::PipelineCache{};
    }
    const Words *find(const std::string &source)
    {
        if (!cache || driverOnly)
            return nullptr;
        auto it = shaders.find(source);
        if (it == shaders.end())
            return nullptr;
        ++hits;
        return &it->second;
    }
    void remember(const std::string &source, Words words)
    {
        if (!cache)
            return;
        dirty = true;
        if (!driverOnly && shaders.size() < maxEntries)
            shaders.emplace(source, std::move(words));
    }
    void finish(vk::Device device) noexcept
    {
        auto start = Clock::now();
        if (cache && dirty)
            try
            {
                write(device);
            }
            catch (const std::exception &e)
            {
                std::cerr << "HairDeck cache not saved: " << e.what() << '\n';
            }
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
            std::cerr << "disk_hits=" << hits << " vk_loaded=" << loaded << " vk_saved=" << saved
                      << " cache_read_ms=" << loadTime.count() << " cache_write_ms="
                      << std::chrono::duration<double, std::milli>(Clock::now() - start).count() << '\n';
    }
};
} // namespace hairdeck
