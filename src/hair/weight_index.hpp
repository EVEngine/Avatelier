#pragma once
#include "tensor/OnnxInternal.h"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>

namespace hairdeck
{
using View = std::span<const uint8_t>;

// Owns the mapping, including when the async loader has already returned.
// CPU consumers can still request a normal owning vector through ByteStorage.
struct MappedWeight final : eve::tensor::OnnxDeviceStorage
{
    std::shared_ptr<const void> owner;
    View bytes;
    eve::Result<std::vector<uint8_t>> readback() const override
    {
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
            std::cerr << "native_readback=" << bytes.size() << "\n";
        return eve::Result<std::vector<uint8_t>>::success(std::vector<uint8_t>(bytes.begin(), bytes.end()));
    }
};

class WeightIndex
{
    // Disposable Windows-local format. Raw FP32 bytes always come from the
    // current file, so replacing only the payload never returns stale values.
    struct Record
    {
        uint64_t metadata, offset, length, rank, nameSize;
        std::array<int64_t, 6> shape;
        std::array<char, 256> name;
    };
    using Path = std::filesystem::path;
    Path path;
    std::shared_ptr<const void> owner;
    std::vector<Record> records;
    size_t cursor = 0, hits = 0, mapped = 0;
    bool dirty = false;
    static uint64_t hash(View data, uint64_t h = 14695981039346656037ull)
    {
        for (auto byte : data)
            h = (h ^ byte) * 1099511628211ull;
        return h;
    }
    static uint64_t signature(View data, const Record &r)
    {
        return hash(data.subspan(r.offset + r.length), hash(data.first(r.offset)));
    }
    uint64_t checksum() const
    {
        return hash({reinterpret_cast<const uint8_t *>(records.data()), records.size() * sizeof(Record)});
    }
    void open(const Path &model)
    {
        if (auto root = std::getenv("AVATELIER_HAIRDECK_CACHE_DIR"))
            path = root;
        else if (auto root = std::getenv("LOCALAPPDATA"))
            path = Path(root) / "Avatelier" / "HairDeck";
        if (path.empty())
            return;
        path /= model.stem().string() + "-fp32-v1.weights";
        std::ifstream file(path, std::ios::binary | std::ios::ate);
        auto size = file.tellg();
        if (size <= 8 || size > 8 + 4096 * sizeof(Record) || (size - std::streamoff(8)) % sizeof(Record))
            return;
        records.resize((size_t(size) - 8) / sizeof(Record));
        uint64_t expected;
        file.seekg(0);
        if (!file.read(reinterpret_cast<char *>(&expected), 8) ||
            !file.read(reinterpret_cast<char *>(records.data()), records.size() * sizeof(Record)) ||
            checksum() != expected)
            records.clear();
    }
    void save()
    {
        std::filesystem::create_directories(path.parent_path());
        Path tmp = path;
        tmp += "." + std::to_string(std::random_device{}()) + ".tmp";
        auto digest = checksum();
        std::ofstream file(tmp, std::ios::binary | std::ios::trunc);
        file.write(reinterpret_cast<const char *>(&digest), 8);
        file.write(reinterpret_cast<const char *>(records.data()), records.size() * sizeof(Record));
        file.close();
        std::error_code ec;
        if (file)
            std::filesystem::rename(tmp, path, ec);
        if (!file || ec)
            std::filesystem::remove(tmp, ec);
    }

  public:
    inline static thread_local WeightIndex *active = nullptr;
    explicit WeightIndex(const Path &model, std::shared_ptr<const void> mapping) : owner(std::move(mapping))
    {
        try
        {
            open(model);
        }
        catch (const std::exception &)
        {
            records.clear();
            path.clear();
        }
        if (!path.empty())
            active = this;
    }
    ~WeightIndex()
    {
        active = nullptr;
    }
    void finish(View file)
    {
        // Fault in the read-only mapping on the loader thread while the main
        // thread initializes Vulkan. Avoid serial faults inside the upload loop.
        if (mapped)
        {
            auto data = static_cast<const volatile uint8_t *>(file.data());
            for (size_t offset = 0; offset < file.size(); offset += 4096)
                (void)data[offset];
        }
        if (dirty && cursor)
        {
            records.resize(cursor);
            try
            {
                save();
            }
            catch (const std::exception &)
            {
            }
        }
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
            std::cerr << "native_hits=" << hits << " mapped_weights=" << mapped << " index_entries=" << cursor
                      << '\n';
    }
    template <class Reader, class Parse>
    static std::pair<std::string, eve::tensor::onnx_detail::RuntimeTensor> initializer(View data, Parse parse)
    {
        using namespace eve::tensor;
        using namespace eve::tensor::onnx_detail;
        if (!active || data.size() < 4096 || active->cursor >= 4096)
            return parse(data);
        auto &index = *active;
        auto &table = index.records;
        size_t i = index.cursor;
        if (i < table.size())
        {
            const auto &r = table[i];
            if (r.offset <= data.size() && r.length && r.length <= data.size() - r.offset &&
                data.size() - r.length <= 4096 && r.rank <= 6 && r.nameSize && r.nameSize <= r.name.size() &&
                signature(data, r) == r.metadata)
            {
                auto storage = std::make_shared<MappedWeight>();
                storage->owner = index.owner;
                storage->bytes = data.subspan(r.offset, r.length);
                RuntimeTensor value{OnnxElement::Float32,
                                    {r.shape.begin(), r.shape.begin() + r.rank},
                                    ByteStorage(OnnxBuffer{{}, storage, size_t(r.length), true})};
                validate(value);
                ++index.cursor;
                ++index.hits;
                index.mapped += r.length;
                return {std::string(r.name.data(), r.nameSize), std::move(value)};
            }
        }
        auto result = parse(data);
        const auto &[name, value] = result;
        if (value.element != OnnxElement::Float32 || name.empty() || name.size() > 256 ||
            value.shape.size() > 6)
            return result;
        Reader reader(data);
        while (!reader.empty())
        {
            auto field = reader.next();
            if (field.id != 9 || field.bytes.empty() || data.size() - field.bytes.size() > 4096)
                continue;
            Record r{};
            r.offset = field.bytes.data() - data.data();
            r.length = field.bytes.size();
            r.metadata = signature(data, r);
            r.rank = value.shape.size();
            r.nameSize = name.size();
            std::copy(name.begin(), name.end(), r.name.begin());
            std::copy(value.shape.begin(), value.shape.end(), r.shape.begin());
            if (i == table.size())
                table.push_back(r);
            else
                table[i] = r;
            ++index.cursor;
            index.dirty = true;
            break;
        }
        return result;
    }
};
} // namespace hairdeck
