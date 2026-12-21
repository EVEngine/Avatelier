#pragma once
#include <Poco/RegularExpression.h>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <json.hpp>
#include <limits>
#include <unordered_map>

namespace km
{
using Path = std::filesystem::path;
using Json = nlohmann::json;
using Vec = std::vector<float>;
inline void check(bool ok, const std::string &msg)
{
    if (!ok)
        throw std::runtime_error(msg);
}
inline std::ifstream input(const Path &path)
{
    std::ifstream f(path, std::ios::binary);
    check(bool(f), "Cannot open " + path.string());
    f.exceptions(std::ios::failbit | std::ios::badbit);
    return f;
}
inline Vec stats(const Path &folder, int count)
{
    Vec out;
    for (auto name : {"mean.npy", "std.npy"})
    {
        auto f = input(folder / name);
        char prefix[8];
        f.read(prefix, 8);
        check(!memcmp(prefix, "\x93NUMPY\1\0", 8), "Expected NPY 1.0");
        uint16_t len;
        f.read(reinterpret_cast<char *>(&len), 2);
        std::string header(len, ' ');
        f.read(header.data(), len);
        check(header.find("'<f8'") != std::string::npos &&
                  header.find("(" + std::to_string(count) + ",)") != std::string::npos,
              "Bad motion statistics");
        for (int i = 0; i < count; i++)
        {
            double v;
            f.read(reinterpret_cast<char *>(&v), 8);
            check(std::isfinite(v) && (out.size() < size_t(count) || v > 0), "Invalid motion statistics");
            out.push_back(float(v));
        }
    }
    return out;
}
struct Tokenizer
{
    using Regex = Poco::RegularExpression;
    struct Merge
    {
        int rank, id;
    };
    std::unordered_map<uint64_t, Merge> pairs;
    std::array<int, 256> bytes{};
    std::unique_ptr<Regex> split;
    static uint64_t key(int a, int b)
    {
        return (uint64_t(a) << 32) | uint32_t(b);
    }
    explicit Tokenizer(const Path &file)
    {
        auto f = input(file);
        Json doc = Json::parse(f);
        auto &model = doc.at("model");
        auto &vocab = model.at("vocab");
        auto id = [&](const std::string &s) {
            int i = vocab.at(s).get<int>();
            check(i >= 0 && i < 128000, "Invalid token");
            return i;
        };
        int extra = 256;
        for (int b = 0; b < 256; b++)
        {
            int c = (b >= 33 && b <= 126) || (b >= 161 && b <= 172) || b >= 174 ? b : extra++;
            std::string name;
            if (c < 128)
                name += char(c);
            else
            {
                name += char(192 | (c >> 6));
                name += char(128 | (c & 63));
            }
            bytes[b] = id(name);
        }
        int rank = 0;
        for (auto &pair : model.at("merges"))
        {
            auto l = pair.at(0).get<std::string>(), r = pair.at(1).get<std::string>();
            pairs.emplace(key(id(l), id(r)), Merge{rank++, id(l + r)});
        }
        split = std::make_unique<Regex>(
            doc.at("pre_tokenizer").at("pretokenizers").at(0).at("pattern").at("Regex").get<std::string>(),
            Regex::RE_UTF8);
        check(id("user") == 882, "Expected Llama 3 vocabulary");
    }
    Vec operator()(const std::string &prompt) const
    {
        check(!prompt.empty() && prompt.size() <= 8192, "Empty or oversized prompt");
        Vec ids{128000, 128006, 882, 128007, 271};
        for (size_t pos = 0; pos < prompt.size();)
        {
            Regex::Match m;
            check(split->match(prompt, pos, m) > 0 && m.offset == pos && m.length > 0, "Invalid UTF-8 prompt");
            std::vector<int> part;
            for (size_t i = 0; i < m.length; i++)
                part.push_back(bytes[(unsigned char)prompt[pos++]]);
            while (part.size() > 1)
            {
                Merge best{INT_MAX, 0};
                size_t index = 0;
                for (size_t i = 1; i < part.size(); i++)
                {
                    auto it = pairs.find(key(part[i - 1], part[i]));
                    if (it != pairs.end() && it->second.rank < best.rank)
                    {
                        best = it->second;
                        index = i;
                    }
                }
                if (!index)
                    break;
                part[index - 1] = best.id;
                part.erase(part.begin() + index);
            }
            ids.insert(ids.end(), part.begin(), part.end());
            check(ids.size() < 512, "Prompt exceeds 512 tokens with template");
        }
        ids.push_back(128009);
        return ids;
    }
};
template <class Fn> void tensors(const Path &path, bool half, Fn add)
{
    auto in = input(path);
    auto size = std::filesystem::file_size(path);
    uint64_t length;
    in.read(reinterpret_cast<char *>(&length), 8);
    check(length > 0 && length < (1 << 24) && length + 8 <= size, "Invalid safetensors header");
    std::string data(length, ' ');
    in.read(data.data(), length);
    auto json = Json::parse(data);
    for (auto it = json.begin(); it != json.end(); ++it)
    {
        if (it.key() == "__metadata__")
            continue;
        auto &entry = it.value();
        auto shape = entry.at("shape").get<std::vector<int>>();
        auto range = entry.at("data_offsets").get<std::vector<uint64_t>>();
        check((shape.size() == 1 || shape.size() == 2) && entry.at("dtype") == (half ? "F16" : "F32") &&
                  range.size() == 2,
              "Invalid tensor " + it.key());
        int rows = shape.front(), cols = shape.size() == 2 ? shape.back() : 1;
        uint64_t bytes = uint64_t(rows) * cols * (half ? 2 : 4);
        check(rows > 0 && cols > 0 && rows <= 128256 && cols <= 14336 && range[1] <= size - length - 8 &&
                  range[1] >= range[0] && range[1] - range[0] == bytes,
              "Invalid shape " + it.key());
        in.seekg(8 + length + range[0]);
        add(it.key(), rows, cols, in);
    }
}
} // namespace km
