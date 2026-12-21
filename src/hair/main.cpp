#include <future>
#include "mesh.hpp"
#include "model_file.hpp"
#include "tensor/OnnxCompute.h"
#include "tensor/OnnxModel.h"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace eve::tensor;
using Bytes = std::vector<uint8_t>;
using Path = std::filesystem::path;
#ifdef AVATELIER_HAIRDECK_VULKAN
std::unique_ptr<OnnxCompute> makeCompute(bool fastStart);
std::unique_ptr<OnnxCompute> makeCompute();
#endif

namespace
{
constexpr size_t maxBytes = 768ull << 20;

Bytes read(const Path &file, size_t expected = 0)
{
    auto size = std::filesystem::file_size(file);
    if (!size || size > maxBytes || (expected && size != expected))
        throw std::runtime_error("Invalid file size: " + file.string());
    Bytes bytes(size);
    if (!std::ifstream(file, std::ios::binary).read(reinterpret_cast<char *>(bytes.data()), size))
        throw std::runtime_error("Cannot read " + file.string());
    return bytes;
}

template <class T> T checked(eve::Result<T> result)
{
    if (!result.ok())
        throw std::runtime_error(result.status().describe());
    return std::move(result.value());
}

std::vector<float> floats(const Bytes &b, size_t count)
{
    if (b.size() != count * sizeof(float))
        throw std::runtime_error("Invalid tensor size");
    std::vector<float> v(count);
    std::memcpy(v.data(), b.data(), b.size());
    for (float x : v)
        if (!std::isfinite(x))
            throw std::runtime_error("Nonfinite tensor");
    return v;
}

unsigned number(std::string_view s)
{
    unsigned n;
    auto end = s.data() + s.size();
    auto r = std::from_chars(s.data(), end, n);
    if (r.ec != std::errc{} || r.ptr != end)
        throw std::runtime_error("Expected unsigned integer");
    return n;
}

int compare(const std::vector<float> &actual, const Path &file)
{
    auto ref = floats(read(file, actual.size() * 4), actual.size());
    double diff = 0, norm = 0;
    for (size_t i = 0; i < ref.size(); ++i)
    {
        double d = actual[i] - ref[i];
        diff += d * d;
        norm += double(ref[i]) * ref[i];
    }
    double error = std::sqrt(diff / std::max(norm, 1e-20));
    std::cout << "relative L2 " << error << std::endl;
    return error < 1e-4 ? 0 : 1;
}
} // namespace

OnnxNamedTensor input(std::string key, std::vector<int64_t> shape, const std::vector<float> &values)
{
    Bytes b(values.size() * 4);
    std::memcpy(b.data(), values.data(), b.size());
    return {key, {OnnxElement::Float32, shape, std::move(b)}};
}

std::vector<float> execute(OnnxModel &model, OnnxCompute *gpu, const std::vector<OnnxNamedTensor> &feeds,
                           std::vector<int64_t> shape)
{
    std::vector<OnnxNamedTensor> outputs;
    if (gpu)
    {
        auto result = checked(model.runGpu(feeds, *gpu));
        auto s = result.transfers;
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
            std::cout << result.dispatches << " kernels " << s.submissions << " submits " << s.uploadedBytes
                      << " up " << s.downloadedBytes << " down " << s.bufferAllocations << " allocations\n";
        outputs = std::move(result.outputs);
    }
    else
        outputs = checked(model.run(feeds));
    const auto &out = outputs.at(0).tensor;
    if (out.element != OnnxElement::Float32 || out.shape != shape)
        throw std::runtime_error("Unexpected model output");
    size_t count = 1;
    for (auto d : shape)
        count *= d;
    return floats(out.bytes, count);
}

struct CardDecoder
{
    Path dir;
    OnnxCompute *gpu;
    std::unique_ptr<OnnxModel> decoder = checked(hairdeck::loadModel(dir / "decoder.onnx"));
    std::unique_ptr<OnnxModel> length;
    std::vector<float> norm;
    int decode(const std::vector<float> &x, const Path &destination)
    {
        if (x.empty())
        {
            std::vector<OnnxNamedTensor> feeds;
            for (auto key : {"z", "u", "mask"})
            {
                int width = std::string_view(key) == "z" ? 32 : 128;
                feeds.push_back({key,
                                 {OnnxElement::Float32,
                                  {8, width},
                                  read(dir / ("decoder." + std::string(key) + ".bin"), 8 * width * 4)}});
            }
            return compare(execute(*decoder, gpu, feeds, {8, 128, 5}), dir / "decoder.ref");
        }
        if (!length)
            length = checked(hairdeck::loadModel(dir / "length.onnx"));

        if (norm.empty())
            norm = floats(read(dir / "normalization.bin", 70 * 4), 70);
        std::vector<hairdeck::Card> cards;
        std::vector<std::array<float, 3>> roots;
        std::vector<float> latents;
        for (int i = 0; i < 192; ++i)
        {
            auto p = x.data() + 40 * i;
            if (p[39] <= 0)
                continue;
            cards.push_back({{p[35], p[36], p[37]}, p[38] > 0, {}});
            auto &r = roots.emplace_back();
            for (int j = 0; j < 35; ++j)
            {
                float v = p[j] * norm[35 + j] + norm[j];
                if (j < 3)
                    r[j] = v;
                else
                    latents.push_back(v);
            }
        }
        if (cards.empty())
            throw std::runtime_error("No active hair cards");
        // The released point-count head is independent per row. Pad the final batch.
        for (size_t start = 0; start < cards.size(); start += 90)
        {
            size_t rows = std::min<size_t>(90, cards.size() - start);
            std::vector<float> z(90 * 32);
            std::copy_n(latents.data() + start * 32, rows * 32, z.data());
            auto logits = execute(*length, gpu, {input("x", {90, 32}, z)}, {90, 128});
            for (size_t i = 0; i < rows; ++i)
            {
                auto p = logits.data() + 128 * i;
                cards[start + i].points.resize(std::max<int>(3, 1 + int(std::max_element(p, p + 128) - p)));
            }
        }
        for (size_t start = 0; start < cards.size(); start += 8)
        {
            size_t rows = std::min<size_t>(8, cards.size() - start);
            std::vector<float> z(8 * 32), u(8 * 128), mask(8 * 128, -10000);
            std::copy_n(latents.data() + start * 32, rows * 32, z.data());
            for (size_t i = 0; i < 8; ++i)
            {
                size_t n = i < rows ? cards[start + i].points.size() : 3;
                for (size_t j = 0; j < n; ++j)
                {
                    u[128 * i + j] = float(j) / (n - 1);
                    mask[128 * i + j] = 0;
                }
            }
            auto seq =
                execute(*decoder, gpu,
                        {input("z", {8, 32}, z), input("u", {8, 128}, u), input("mask", {8, 128}, mask)},
                        {8, 128, 5});
            for (size_t i = 0; i < rows; ++i)
            {
                auto &points = cards[start + i].points;
                for (size_t j = 0; j < points.size(); ++j)
                {
                    auto p = seq.data() + 5 * (128 * i + j);
                    for (int k = 0; k < 3; ++k)
                        points[j].position[k] = p[k] + roots[start + i][k];
                    points[j].width = std::max(0.f, p[3]);
                    points[j].thickness = std::max(0.f, p[4]);
                }
            }
        }
        hairdeck::writeHair(destination, cards);
        std::cout << cards.size() << " cards" << std::endl;
        return 0;
    }
};

int main(int argc, char **argv)
try
{
    if (argc < 3)
        throw std::runtime_error("MODEL_DIR check-length|check-decoder|check|decode TOKENS HAIR.glb|sample "
                                 "TOKENS [STEPS [SEED]]|generate HAIR.glb [STEPS [SEED ...]]");
    Path dir = argv[1];
    std::string mode = argv[2];
    bool length = mode == "check-length", sample = mode == "sample" || mode == "generate";
    std::unique_ptr<OnnxCompute> gpu;
#ifdef AVATELIER_HAIRDECK_VULKAN
    if (mode == "check-decoder" || mode == "decode")
        gpu = makeCompute();
#endif
    if (mode == "check-decoder" && argc == 3)
        return CardDecoder{dir, gpu.get()}.decode({}, {});
    if (mode == "decode" && argc == 5)
        return CardDecoder{dir, gpu.get()}.decode(floats(read(argv[3], 192 * 40 * 4), 192 * 40), argv[4]);
    if ((sample && (argc < 4 || (mode == "sample" && argc > 6))) ||
        (!sample && (argc != 3 || (!length && mode != "check"))))
        throw std::runtime_error("Invalid mode or arguments");
    unsigned steps = sample ? (argc >= 5 ? number(argv[4]) : 50) : 1;
    if (!steps || steps > 1000)
        throw std::runtime_error("Expected 1..1000 steps");
    std::string name = length ? "length" : "dit";
    std::future<void> release;
#if defined(_WIN32) && defined(AVATELIER_HAIRDECK_VULKAN)
    const bool fastStart = !length && std::getenv("AVATELIER_HAIRDECK_R9700");
#else
    constexpr bool fastStart = false;
#endif
    auto load = [&] {
        const auto loadStart = std::chrono::steady_clock::now();
        auto model =
            checked(hairdeck::loadModel(dir / (name + ".onnx"), maxBytes, fastStart ? &release : nullptr));
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
            std::cerr << "model_ms="
                      << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                                   loadStart)
                             .count()
                      << '\n';
        return model;
    };
    std::unique_ptr<OnnxModel> model;
#ifdef AVATELIER_HAIRDECK_VULKAN
    if (!length)
    {
#ifdef _WIN32
        // Opt-in for mixed-driver workstations. Preserve explicit loader policy.
        if (fastStart && !std::getenv("VK_LOADER_LAYERS_DISABLE"))
            _putenv_s("VK_LOADER_LAYERS_DISABLE", "VK_LAYER_NV_optimus");
#endif
        auto pending = std::async(std::launch::async, load);
        gpu = makeCompute(fastStart);
        model = pending.get();
    }
    else
#endif
        model = load();
    auto info = model->info();
    if (!info.unsupportedNodes.empty())
        throw std::runtime_error(info.unsupportedNodes.front());
    std::cout << info.nodeCount << " nodes, " << info.initializerBytes << " initializer bytes" << std::endl;
    std::vector<OnnxNamedTensor> feeds;
    auto feed = [&](std::string key, std::vector<int64_t> shape) {
        size_t size = 4;
        for (auto dim : shape)
            size *= dim;
        feeds.push_back({key, {OnnxElement::Float32, shape, read(dir / (name + "." + key + ".bin"), size)}});
    };
    if (length)
        feed("x", {90, 32});
    else
    {
        feed("x", {1, 192, 40});
        feed("t", {1});
        // Earlier exports still require the null context as a third feed.
        if (std::find(info.inputs.begin(), info.inputs.end(), "ctx") != info.inputs.end())
            feed("ctx", {1, 789, 768});
    }
    auto x = floats(feeds[0].tensor.bytes, length ? 90 * 32 : 192 * 40);
    // Complete diffusion for every seed before releasing the large DiT.
    // Only the final token arrays (30 KiB per style) survive into decoding.
    std::vector<std::vector<float>> styles;
    std::vector<unsigned> seeds;
    for (int i = 5; i < argc; ++i)
    {
        auto seed = number(argv[i]);
        if (std::find(seeds.begin(), seeds.end(), seed) != seeds.end())
            throw std::runtime_error("Duplicate seed");
        seeds.push_back(seed);
    }
    for (size_t style = 0; style < std::max<size_t>(1, seeds.size()); ++style)
    {
        if (!seeds.empty())
        {
            std::mt19937 rng(seeds[style]);
            std::normal_distribution<float> normal;
            for (auto &v : x)
                v = normal(rng);
        }
        for (unsigned i = 0; i < steps; ++i)
        {
            if (sample)
            {
                float t = float(steps - i) / steps;
                std::memcpy(feeds[1].tensor.bytes.data(), &t, 4);
                std::memcpy(feeds[0].tensor.bytes.data(), x.data(), x.size() * 4);
            }
            auto start = std::chrono::steady_clock::now();
            auto v = execute(*model, gpu.get(), feeds,
                             length ? std::vector<int64_t>{90, 128} : feeds[0].tensor.shape);
            std::cout << i + 1 << "/" << steps << " "
                      << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
                      << " s" << std::endl;
            if (!sample)
                return compare(v, dir / (name + ".ref"));
            for (size_t j = 0; j < x.size(); ++j)
            {
                x[j] -= v[j] / steps;
                if (!std::isfinite(x[j]))
                    throw std::runtime_error("Nonfinite Euler update");
            }
        }
        if (mode == "generate")
            styles.push_back(x);
    }
    if (mode == "generate")
    {
        model.reset();
        CardDecoder decoder{dir, gpu.get()};
        for (size_t i = 0; i < styles.size(); ++i)
        {
            Path dest = argv[3];
            if (styles.size() > 1)
                dest.replace_filename(dest.stem().string() + "-" + std::to_string(seeds[i]) +
                                      dest.extension().string());
            std::cout << dest << std::endl;
            decoder.decode(styles[i], dest);
        }
        return 0;
    }
    std::ofstream file(argv[3], std::ios::binary);
    file.write(reinterpret_cast<const char *>(x.data()), x.size() * 4);
    file.close();
    if (!file)
        throw std::runtime_error("Cannot write tokens");
    return 0;
}
catch (const std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 1;
}
