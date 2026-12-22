#include "reference_tables.hpp"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <cstdlib>
namespace avatelier::detail
{
static_assert(sizeof(std::array<int, 3>) == 12);
static_assert(sizeof(std::array<unsigned short, 3>) == 6);
namespace
{
struct Reader
{
    const unsigned char *p;
    const unsigned char *end;
    std::string path;
    [[noreturn]] void fail(const char *why) const
    {
        throw std::runtime_error(path + ": " + why);
    }
    void need(size_t n)
    {
        if (static_cast<size_t>(end - p) < n)
            fail("truncated body reference");
    }
    void magic(const char *tag)
    {
        need(8);
        if (std::memcmp(p, tag, 8) != 0)
            fail("unexpected body reference type");
        p += 8;
    }
    template <class T> T pod()
    {
        T v{};
        need(sizeof(T));
        std::memcpy(&v, p, sizeof(T));
        p += sizeof(T);
        return v;
    }
    std::string name()
    {
        auto n = pod<std::uint16_t>();
        need(n);
        std::string s(reinterpret_cast<const char *>(p), n);
        p += n;
        return s;
    }
    template <class T> void fill(T *out, size_t count)
    {
        if (count > (static_cast<size_t>(-1) / sizeof(T)))
            fail("body reference is too large");
        need(count * sizeof(T));
        std::memcpy(out, p, count * sizeof(T));
        p += count * sizeof(T);
    }
    void finish()
    {
        if (p != end)
            fail("trailing bytes in body reference");
    }
    void cap(std::uint32_t count, std::uint32_t max)
    {
        if (count > max)
            fail("body reference is too large");
    }
};
std::filesystem::path locate(const char *file)
{
    namespace fs = std::filesystem;
    auto found = [&](const fs::path &dir) {
        std::error_code ec;
        auto path = dir / file;
        return fs::is_regular_file(path, ec) ? path : fs::path{};
    };
    if (const char *dir = std::getenv("AVATELIER_DATA"))
        if (auto path = found(dir); !path.empty())
            return path;
    if (const char *root = std::getenv("AVATELIER_ROOT"))
        if (auto path = found(fs::path(root) / "data" / "body"); !path.empty())
            return path;
    std::error_code ec;
    for (auto dir = fs::current_path(ec); !ec;)
    {
        if (auto path = found(dir / "data" / "body"); !path.empty())
            return path;
        auto parent = dir.parent_path();
        if (parent == dir)
            break;
        dir = parent;
    }
#ifdef AVATELIER_SOURCE_DIR
    if (auto path = found(fs::path(AVATELIER_SOURCE_DIR) / "data" / "body"); !path.empty())
        return path;
#endif
    throw std::runtime_error(std::string("missing ") + file +
                             "; set AVATELIER_DATA to the data/body directory");
}
Reader open(const char *file)
{
    auto path = locate(file);
    std::ifstream in(path, std::ios::binary);
    if (!in)
        throw std::runtime_error("cannot open " + path.string());
    static thread_local std::string bytes;
    bytes.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    auto *data = reinterpret_cast<const unsigned char *>(bytes.data());
    return {data, data + bytes.size(), path.string()};
}
void check_mesh(const IntMesh &mesh, const std::string &path)
{
    for (const auto &face : mesh.faces)
        for (int index : face)
            if (index < 0 || static_cast<size_t>(index) >= mesh.xyz.size())
                throw std::runtime_error(path + ": face index out of range");
}
IntMesh read_mesh(Reader &in, std::uint32_t vertices, std::uint32_t faces)
{
    in.cap(vertices, 5000000);
    in.cap(faces, 5000000);
    IntMesh mesh;
    mesh.xyz.resize(vertices);
    mesh.faces.resize(faces);
    if (vertices)
        in.fill(mesh.xyz.data(), vertices);
    if (faces)
        in.fill(mesh.faces.data(), faces);
    check_mesh(mesh, in.path);
    return mesh;
}
} // namespace
std::filesystem::path data_file(const char *relative)
{
    namespace fs = std::filesystem;
    auto found = [&](const fs::path &path) {
        std::error_code ec;
        return fs::is_regular_file(path, ec) ? path : fs::path{};
    };
    auto name = fs::path(relative).filename();
    if (const char *dir = std::getenv("AVATELIER_DATA"))
    {
        if (auto path = found(fs::path(dir) / relative); !path.empty())
            return path;
        if (auto path = found(fs::path(dir) / name); !path.empty())
            return path;
    }
    if (const char *root = std::getenv("AVATELIER_ROOT"))
        if (auto path = found(fs::path(root) / "data" / relative); !path.empty())
            return path;
    std::error_code ec;
    for (auto dir = fs::current_path(ec); !ec;)
    {
        if (auto path = found(dir / "data" / relative); !path.empty())
            return path;
        auto parent = dir.parent_path();
        if (parent == dir)
            break;
        dir = parent;
    }
#ifdef AVATELIER_SOURCE_DIR
    if (auto path = found(fs::path(AVATELIER_SOURCE_DIR) / "data" / relative); !path.empty())
        return path;
#endif
    throw std::runtime_error(std::string("missing data/") + relative +
                             "; set AVATELIER_DATA to the data directory");
}
const FemurAnchor &FemurTable::anchor(std::string_view name) const
{
    for (const auto &item : anchors)
        if (item.first == name)
            return item.second;
    throw std::out_of_range("unknown femur anchor: " + std::string(name));
}
const FemurTable &femur_table()
{
    static const FemurTable table = [] {
        auto in = open("femur.bin");
        in.magic("AVFEM01");
        auto vertices = in.pod<std::uint32_t>();
        auto faces = in.pod<std::uint32_t>();
        auto anchors = in.pod<std::uint32_t>();
        in.cap(anchors, 256);
        FemurTable out;
        out.mesh = read_mesh(in, vertices, faces);
        for (std::uint32_t i = 0; i < anchors; ++i)
        {
            FemurAnchor anchor;
            auto name = in.name();
            anchor.face = in.pod<std::uint32_t>();
            for (double &w : anchor.weight)
                w = in.pod<double>();
            if (anchor.face >= out.mesh.faces.size() || !std::isfinite(anchor.weight[0]) ||
                !std::isfinite(anchor.weight[1]) || !std::isfinite(anchor.weight[2]))
                in.fail("invalid femur anchor");
            out.anchors.emplace_back(std::move(name), anchor);
        }
        in.finish();
        return out;
    }();
    return table;
}
const LegTable &leg_table()
{
    static const LegTable table = [] {
        auto in = open("leg_bones.bin");
        in.magic("AVLEG01");
        auto count = in.pod<std::uint32_t>();
        in.cap(count, 16);
        LegTable out;
        for (std::uint32_t i = 0; i < count; ++i)
        {
            auto name = in.name();
            auto vertices = in.pod<std::uint32_t>();
            auto faces = in.pod<std::uint32_t>();
            auto mesh = read_mesh(in, vertices, faces);
            IntMesh *slot = name == "sacrum"    ? &out.sacrum
                            : name == "pelvis"  ? &out.pelvis
                            : name == "tibia"   ? &out.tibia
                            : name == "fibula"  ? &out.fibula
                                                : nullptr;
            if (!slot || !slot->xyz.empty())
                in.fail("unexpected leg mesh");
            *slot = std::move(mesh);
        }
        if (out.sacrum.xyz.empty() || out.pelvis.xyz.empty() || out.tibia.xyz.empty() || out.fibula.xyz.empty())
            in.fail("incomplete leg reference");
        in.finish();
        return out;
    }();
    return table;
}
const SkullTable &skull_table()
{
    static const SkullTable table = [] {
        auto in = open("skull.bin");
        in.magic("AVSKU01");
        auto parts = in.pod<std::uint32_t>();
        auto coords = in.pod<std::uint32_t>();
        in.cap(parts, 256);
        in.cap(coords, 20000000);
        SkullTable out;
        out.coords.resize(coords);
        if (coords)
            in.fill(out.coords.data(), coords);
        std::size_t cursor = 0;
        for (std::uint32_t i = 0; i < parts; ++i)
        {
            SkullPart part;
            part.name = in.name();
            part.vertices = in.pod<std::int32_t>();
            part.faces = in.pod<std::int32_t>();
            if (part.vertices < 0 || part.faces < 0)
                in.fail("invalid skull part");
            auto used = (static_cast<std::size_t>(part.vertices) + static_cast<std::size_t>(part.faces)) * 3;
            if (cursor + used > out.coords.size())
                in.fail("skull part overruns coordinates");
            const short *data = out.coords.data() + cursor + static_cast<std::size_t>(part.vertices) * 3;
            for (int f = 0; f < part.faces; ++f)
                for (int k = 0; k < 3; ++k)
                    if (data[3 * f + k] < 0 || data[3 * f + k] >= part.vertices)
                        in.fail("skull face index out of range");
            part.offset = cursor;
            cursor += used;
            out.parts.push_back(std::move(part));
        }
        if (cursor != out.coords.size())
            in.fail("unused skull coordinates");
        in.finish();
        return out;
    }();
    return table;
}
const DisplayTable &display_table()
{
    static const DisplayTable table = [] {
        auto in = open("display_bones.bin");
        in.magic("AVDIS01");
        auto triples = in.pod<std::uint32_t>();
        auto bones = in.pod<std::uint32_t>();
        in.cap(triples, 20000000);
        in.cap(bones, 1024);
        DisplayTable out;
        out.triples.resize(triples);
        if (triples)
            in.fill(out.triples.data(), triples);
        std::size_t cursor = 0;
        for (std::uint32_t i = 0; i < bones; ++i)
        {
            DisplayBone bone;
            bone.key = in.name();
            bone.vertices = in.pod<std::int32_t>();
            bone.faces = in.pod<std::int32_t>();
            for (double &v : bone.origin)
                v = in.pod<double>();
            for (double &v : bone.span)
                v = in.pod<double>();
            auto shaft = in.pod<std::uint8_t>();
            if (bone.vertices < 0 || bone.faces < 0 || shaft > 1)
                in.fail("invalid display bone");
            auto used = static_cast<std::size_t>(bone.vertices) + static_cast<std::size_t>(bone.faces);
            if (cursor + used > out.triples.size())
                in.fail("display bone overruns triples");
            for (int f = 0; f < bone.faces; ++f)
                for (unsigned short index : out.triples[cursor + bone.vertices + f])
                    if (index >= bone.vertices)
                        in.fail("display face index out of range");
            bone.shaft = shaft != 0;
            bone.offset = cursor;
            cursor += used;
            out.bones.push_back(std::move(bone));
        }
        if (cursor != out.triples.size())
            in.fail("unused display triples");
        in.finish();
        return out;
    }();
    return table;
}
const double (&arm_atlas())[11][25][16]
{
    static double values[11][25][16]{};
    static const bool ready = [&] {
        auto in = open("arm_atlas.bin");
        in.magic("AVATL01");
        if (in.pod<std::uint32_t>() != 11 || in.pod<std::uint32_t>() != 25 || in.pod<std::uint32_t>() != 16)
            in.fail("unexpected arm atlas shape");
        in.fill(&values[0][0][0], 11 * 25 * 16);
        for (const auto &head : values)
            for (const auto &row : head)
                for (double sample : row)
                    if (!std::isfinite(sample))
                        in.fail("non-finite arm atlas sample");
        in.finish();
        return true;
    }();
    (void)ready;
    return values;
}
} // namespace avatelier::detail
