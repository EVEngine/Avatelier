#include "mesh.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace hairdeck
{
namespace
{
using Vec = std::array<float, 3>;
Vec add(Vec a, Vec b, float scale = 1)
{
    for (int k = 0; k < 3; ++k)
        a[k] += scale * b[k];
    return a;
}
float dot(Vec a, Vec b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
Vec cross(Vec a, Vec b)
{
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
Vec unit(Vec a, Vec fallback)
{
    float len = std::sqrt(dot(a, a));
    return len > 1e-9f ? add({}, a, 1 / len) : fallback;
}
struct Mesh
{
    std::vector<Vec> positions;
    std::vector<std::array<float, 2>> uv;
    std::vector<uint32_t> indices;
    void face(uint32_t a, uint32_t b, uint32_t c)
    {
        auto n = cross(add(positions[b], positions[a], -1), add(positions[c], positions[a], -1));
        if (dot(n, n) > 1e-28f)
            indices.insert(indices.end(), {a, b, c});
    }

    void append(const Card &card)
    {
        const auto &points = card.points;
        size_t n = points.size();
        std::vector<float> arc(n);
        for (size_t i = 1; i < n; ++i)
        {
            auto delta = add(points[i].position, points[i - 1].position, -1);
            arc[i] = arc[i - 1] + std::sqrt(dot(delta, delta));
        }
        if (arc.back() < 1e-8f)
            return;
        Vec width = card.direction, previous = {0, 1, 0};
        for (size_t i = 0; i < n; ++i)
        {
            // Five-point tangents follow the HairDeck card convention (toward the root).
            Vec d = add(points.back().position, points.front().position, -1);
            if (n >= 5)
            {
                size_t j = std::clamp<size_t>(i, 2, n - 3) - 2;
                d = add(points[j + 4].position, points[j].position, -1);
                d = add(d, add(points[j + 1].position, points[j + 3].position, -1), 8);
            }
            Vec t = unit(d, previous);
            // Shortest rotation transports the width direction without an extra twist.
            if (i)
            {
                Vec axis = cross(previous, t);
                float c = std::clamp(dot(previous, t), -1.f, 1.f);
                if (c > -.999999f)
                    width = add(add(width, cross(axis, width)), cross(axis, cross(axis, width)), 1 / (1 + c));
            }
            previous = t;
            auto fallback = unit(cross(t, Vec{0, 1, 0}), {1, 0, 0});
            width = unit(add(width, t, -dot(width, t)), fallback);
            Vec normal = cross(width, t);
            auto &p = points[i];
            uint32_t base = uint32_t(positions.size());
            positions.push_back(add(p.position, width, p.width / 2));
            positions.push_back(add(p.position, normal, p.thickness / (card.triangular ? 3 : 2)));
            positions.push_back(add(p.position, width, -p.width / 2));
            positions.push_back(add(p.position, normal, -p.thickness / (card.triangular ? 6 : 2)));
            for (float u : {0.f, .5f, 1.f, .5f})
                uv.push_back({u, arc[i] / arc.back()});
            if (!i)
            {
                face(base, base + 2, base + 1);
                face(base, base + 3, base + 2);
            }
            else
            {
                for (uint32_t k = 0; k < 4; ++k)
                {
                    auto a = base + k, b = base + (k + 1) % 4;
                    face(a, a - 4, b);
                    face(b - 4, b, a - 4);
                }
            }
            if (i + 1 == n)
            {
                face(base, base + 1, base + 2);
                face(base, base + 2, base + 3);
            }
        }
    }
};
} // namespace

void writeHair(const std::filesystem::path &path, const std::vector<Card> &cards)
{
    static_assert(std::endian::native == std::endian::little && sizeof(Vec) == 12);
    Mesh m;
    for (auto &card : cards)
        m.append(card);
    if (m.indices.empty())
        throw std::runtime_error("No drawable hair");
    Vec lo = m.positions.front(), hi = lo;
    for (auto p : m.positions)
        for (int k = 0; k < 3; ++k)
        {
            if (!std::isfinite(p[k]))
                throw std::runtime_error("Invalid vertex");
            lo[k] = std::min(lo[k], p[k]);
            hi[k] = std::max(hi[k], p[k]);
        }
    auto n = m.positions.size();
    uint32_t xyz = uint32_t(12 * n), uv = uint32_t(8 * n), idx = uint32_t(m.indices.size() * 4);
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::setprecision(std::numeric_limits<float>::max_digits10);
    json
        << R"({"asset":{"version":"2.0","generator":"Avatelier HairDeck"},"scene":0,"scenes":[{"nodes":[0]}],)"
        << R"("nodes":[{"mesh":0,"name":"hair_cards"}],"meshes":[{"primitives":[{"attributes":{"POSITION":0,"TEXCOORD_0":1},"indices":2,"material":0}]}],)"
        << R"("materials":[{"doubleSided":true,"pbrMetallicRoughness":{"baseColorFactor":[0.34,0.11,0.064,1],"metallicFactor":0,"roughnessFactor":0.75}}],)"
        << R"("buffers":[{"byteLength":)" << xyz + uv + idx
        << R"(}],"bufferViews":[{"buffer":0,"byteLength":)" << xyz << R"(},{"buffer":0,"byteOffset":)" << xyz
        << R"(,"byteLength":)" << uv << R"(},{"buffer":0,"byteOffset":)" << xyz + uv << R"(,"byteLength":)"
        << idx << R"(}],"accessors":[{"bufferView":0,"componentType":5126,"type":"VEC3","count":)" << n
        << R"(,"min":[)" << lo[0] << ',' << lo[1] << ',' << lo[2] << R"(],"max":[)" << hi[0] << ',' << hi[1]
        << ',' << hi[2] << R"(]},{"bufferView":1,"componentType":5126,"type":"VEC2","count":)" << n
        << R"(},{"bufferView":2,"componentType":5125,"type":"SCALAR","count":)" << m.indices.size() << "}]}";
    auto text = json.str();
    while (text.size() % 4)
        text += ' ';
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(path, std::ios::binary);
    auto word = [&](uint32_t value) { out.write(reinterpret_cast<const char *>(&value), 4); };
    word(0x46546c67);
    word(2);
    word(28 + uint32_t(text.size()) + xyz + uv + idx);
    word(uint32_t(text.size()));
    word(0x4e4f534a);
    out << text;
    word(xyz + uv + idx);
    word(0x004e4942);
    out.write(reinterpret_cast<const char *>(m.positions.data()), xyz);
    out.write(reinterpret_cast<const char *>(m.uv.data()), uv);
    out.write(reinterpret_cast<const char *>(m.indices.data()), idx);
    out.close();
    std::cout << n << " vertices, " << m.indices.size() / 3 << " triangles\n";
}
} // namespace hairdeck
