#include "avatelier/character.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace avatelier
{
namespace
{
using Matrix = std::array<float, 16>;
struct Stream
{
    std::string binary;
    std::ostringstream views, accessors;
    int count = 0;
    template <typename T>
    void push(const std::vector<T> &data, int type, const char *shape, int target, std::string bounds = {})
    {
        if (count++)
        {
            views << ',';
            accessors << ',';
        }
        views << R"({"buffer":0,"byteOffset":)" << binary.size() << R"(,"byteLength":)" << data.size() * sizeof(T);
        if (target)
            views << R"(,"target":)" << target;
        views << '}';
        accessors << R"({"bufferView":)" << count - 1 << R"(,"componentType":)" << type << R"(,"count":)" << data.size()
                  << R"(,"type":")" << shape << '"' << bounds << '}';
        binary.append(reinterpret_cast<const char *>(data.data()), sizeof(T) * data.size());
    }
};
void word(std::ostream &os, std::uint32_t x)
{
    os.write(reinterpret_cast<const char *>(&x), 4);
}
} // namespace
void write_glb(const Character &mesh, std::ostream &os)
{
    static_assert(std::endian::native == std::endian::little && sizeof(float) == 4);
    if (mesh.positions.empty() || mesh.positions.size() != mesh.normals.size() ||
        mesh.positions.size() != mesh.skin.size() || mesh.triangles.empty() || mesh.skeleton.joints.empty())
        throw std::invalid_argument("inconsistent character");
    auto &joints = mesh.skeleton.joints;
    Stream bin;
    std::ostringstream json, bounds;
    for (auto *stream : {&json, &bounds, &bin.views, &bin.accessors})
    {
        stream->imbue(std::locale::classic());
        *stream << std::setprecision(10);
    }
    auto lo = mesh.positions[0], hi = lo;
    for (auto p : mesh.positions)
        for (int j = 0; j < 3; j++)
        {
            lo[j] = std::min(lo[j], p[j]);
            hi[j] = std::max(hi[j], p[j]);
        }
    bounds << R"(,"min":[)" << lo[0] << ',' << lo[1] << ',' << lo[2] << R"(],"max":[)" << hi[0] << ',' << hi[1] << ','
           << hi[2] << ']';
    bin.push(mesh.positions, 5126, "VEC3", 34962, bounds.str());
    bin.push(mesh.normals, 5126, "VEC3", 34962);
    std::vector<std::array<std::uint16_t, 4>> ids;
    std::vector<std::array<float, 4>> weights;
    for (auto &sw : mesh.skin)
    {
        ids.push_back(sw.joints);
        weights.push_back(sw.weights);
    }
    bin.push(ids, 5123, "VEC4", 34962);
    bin.push(weights, 5126, "VEC4", 34962);
    std::vector<std::uint32_t> indices;
    for (auto t : mesh.triangles)
        indices.insert(indices.end(), t.begin(), t.end());
    bin.push(indices, 5125, "SCALAR", 34963);
    std::vector<Matrix> inverse;
    json
        << R"({"asset":{"version":"2.0","generator":"Avatelier"},"scene":0,"scenes":[{"nodes":[0,1]}],"nodes":[{"name":"Body","mesh":0,"skin":0})";
    for (int i = 0; i < int(joints.size()); i++)
    {
        auto &j = joints[i];
        auto a = j.local_mm, b = j.world_mm;
        inverse.push_back(
            {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, float(-b.x * .001), float(-b.y * .001), float(-b.z * .001), 1});
        json << R"(,{"name":)" << std::quoted(j.name) << R"(,"translation":[)" << a.x * .001 << ',' << a.y * .001 << ','
             << a.z * .001 << ']';
        bool first = true;
        for (int k = i + 1; k < int(joints.size()); k++)
            if (joints[k].parent == i)
            {
                json << (first ? R"(,"children":[)" : ",") << k + 1;
                first = false;
            }
        if (!first)
            json << ']';
        json << '}';
    }
    bin.push(inverse, 5126, "MAT4", 0);
    json << R"(],"skins":[{"skeleton":1,"inverseBindMatrices":5,"joints":[)";
    for (unsigned i = 0; i < joints.size(); i++)
        json << (i ? "," : "") << i + 1;
    json
        << R"(]}],"meshes":[{"primitives":[{"attributes":{"POSITION":0,"NORMAL":1,"JOINTS_0":2,"WEIGHTS_0":3},"indices":4}]}],"buffers":[{"byteLength":)"
        << bin.binary.size() << R"(}],"bufferViews":[)" << bin.views.str() << R"(],"accessors":[)"
        << bin.accessors.str() << "]}";
    auto text = json.str();
    while (text.size() % 4)
        text += ' ';
    word(os, 0x46546c67);
    word(os, 2);
    word(os, std::uint32_t(28 + text.size() + bin.binary.size()));
    word(os, std::uint32_t(text.size()));
    word(os, 0x4e4f534a);
    os << text;
    word(os, std::uint32_t(bin.binary.size()));
    word(os, 0x004e4942);
    os << bin.binary;
    if (!os)
        throw std::runtime_error("GLB write failed");
}
} // namespace avatelier
