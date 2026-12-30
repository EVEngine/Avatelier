#include "avatelier/body/engine.hpp"
#include "avatelier/body/anatomy.hpp"
#include "avatelier/body/body.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <locale>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace avatelier
{
namespace
{
constexpr std::uint32_t momentum_joints = 127;
constexpr std::uint32_t metahuman_vertices = 54412;
constexpr std::uint32_t metahuman_joints = 342;
constexpr std::array<std::uint32_t, 7> momentum_vertices{73639, 18439, 10661, 4899, 2461, 971, 595};

std::string read_file(std::string_view path)
{
    std::ifstream input(std::string(path), std::ios::binary);
    if (!input)
        throw std::invalid_argument("cannot open file");
    std::ostringstream text;
    text << input.rdbuf();
    return text.str();
}

std::uint32_t rotr(std::uint32_t x, std::uint32_t n)
{
    return (x >> n) | (x << (32 - n));
}

std::string sha256_hex(std::string_view data)
{
    static constexpr std::uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    std::uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    std::string message(data);
    const auto bit_length = static_cast<std::uint64_t>(message.size()) * 8;
    message.push_back(static_cast<char>(0x80));
    while (message.size() % 64 != 56)
        message.push_back(0);
    for (int i = 7; i >= 0; --i)
        message.push_back(static_cast<char>((bit_length >> (i * 8)) & 0xff));
    for (size_t offset = 0; offset < message.size(); offset += 64)
    {
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i)
        {
            w[i] = (static_cast<unsigned char>(message[offset + 4 * i]) << 24) |
                   (static_cast<unsigned char>(message[offset + 4 * i + 1]) << 16) |
                   (static_cast<unsigned char>(message[offset + 4 * i + 2]) << 8) |
                   static_cast<unsigned char>(message[offset + 4 * i + 3]);
        }
        for (int i = 16; i < 64; ++i)
        {
            const auto s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const auto s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i)
        {
            const auto S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const auto ch = (e & f) ^ ((~e) & g);
            const auto temp1 = hh + S1 + ch + k[i] + w[i];
            const auto S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const auto maj = (a & b) ^ (a & c) ^ (b & c);
            const auto temp2 = S0 + maj;
            hh = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }
        h[0] += a;
        h[1] += b;
        h[2] += c;
        h[3] += d;
        h[4] += e;
        h[5] += f;
        h[6] += g;
        h[7] += hh;
    }
    std::ostringstream out;
    out << std::hex << std::setfill('0');
    for (auto value : h)
        out << std::setw(8) << value;
    return out.str();
}

struct Json
{
    enum class Kind
    {
        nul,
        boolean,
        number,
        string,
        array,
        object
    } kind = Kind::nul;
    bool boolean = false;
    double number = 0;
    std::string string;
    std::vector<Json> array;
    std::vector<std::pair<std::string, std::unique_ptr<Json>>> object;
    const Json *find(std::string_view key) const
    {
        for (const auto &item : object)
            if (item.first == key)
                return item.second.get();
        return nullptr;
    }
};

struct JsonParser
{
    std::string_view text;
    size_t i = 0;
    void skip()
    {
        while (i < text.size() && (text[i] == ' ' || text[i] == '\n' || text[i] == '\r' || text[i] == '\t'))
            ++i;
    }
    char peek()
    {
        skip();
        if (i >= text.size())
            throw std::invalid_argument("truncated JSON");
        return text[i];
    }
    char take()
    {
        const char ch = peek();
        ++i;
        return ch;
    }
    Json parse()
    {
        const char ch = peek();
        if (ch == '{')
            return parse_object();
        if (ch == '[')
            return parse_array();
        if (ch == '"')
            return parse_string();
        if (ch == 't' || ch == 'f')
            return parse_bool();
        if (ch == 'n')
            return parse_null();
        return parse_number();
    }
    Json parse_object()
    {
        Json out;
        out.kind = Json::Kind::object;
        take();
        skip();
        if (peek() == '}')
        {
            take();
            return out;
        }
        while (true)
        {
            auto key = parse_string();
            if (take() != ':')
                throw std::invalid_argument("expected JSON colon");
            out.object.push_back({key.string, std::make_unique<Json>(parse())});
            const char ch = take();
            if (ch == '}')
                return out;
            if (ch != ',')
                throw std::invalid_argument("expected JSON comma");
        }
    }
    Json parse_array()
    {
        Json out;
        out.kind = Json::Kind::array;
        take();
        skip();
        if (peek() == ']')
        {
            take();
            return out;
        }
        while (true)
        {
            out.array.push_back(parse());
            const char ch = take();
            if (ch == ']')
                return out;
            if (ch != ',')
                throw std::invalid_argument("expected JSON comma");
        }
    }
    Json parse_string()
    {
        if (take() != '"')
            throw std::invalid_argument("expected JSON string");
        Json out;
        out.kind = Json::Kind::string;
        while (i < text.size())
        {
            const char ch = text[i++];
            if (ch == '"')
                return out;
            if (ch == '\\')
            {
                if (i >= text.size())
                    throw std::invalid_argument("truncated JSON string");
                const char esc = text[i++];
                out.string.push_back(esc == 'n' ? '\n' : esc == 't' ? '\t' : esc);
            }
            else
                out.string.push_back(ch);
        }
        throw std::invalid_argument("truncated JSON string");
    }
    Json parse_bool()
    {
        Json out;
        out.kind = Json::Kind::boolean;
        if (text.substr(i, 4) == "true")
        {
            i += 4;
            out.boolean = true;
            return out;
        }
        if (text.substr(i, 5) == "false")
        {
            i += 5;
            return out;
        }
        throw std::invalid_argument("invalid JSON boolean");
    }
    Json parse_null()
    {
        if (text.substr(i, 4) != "null")
            throw std::invalid_argument("invalid JSON null");
        i += 4;
        return {};
    }
    Json parse_number()
    {
        skip();
        const size_t start = i;
        if (i < text.size() && (text[i] == '-' || text[i] == '+'))
            ++i;
        while (i < text.size() && ((text[i] >= '0' && text[i] <= '9') || text[i] == '.' || text[i] == 'e' || text[i] == 'E' ||
                                   text[i] == '+' || text[i] == '-'))
            ++i;
        Json out;
        out.kind = Json::Kind::number;
        out.number = std::strtod(std::string(text.substr(start, i - start)).c_str(), nullptr);
        if (start == i)
            throw std::invalid_argument("invalid JSON number");
        return out;
    }
};

Json parse_json(std::string_view text)
{
    JsonParser parser{text};
    auto value = parser.parse();
    parser.skip();
    if (parser.i != text.size())
        throw std::invalid_argument("trailing JSON data");
    return value;
}

std::string require_string(const Json &object, const char *key)
{
    const auto *value = object.find(key);
    if (!value || value->kind != Json::Kind::string || value->string.empty())
        throw std::invalid_argument(std::string("missing ") + key);
    return value->string;
}

double require_number(const Json &object, const char *key)
{
    const auto *value = object.find(key);
    if (!value || value->kind != Json::Kind::number)
        throw std::invalid_argument(std::string("missing ") + key);
    return value->number;
}

std::string join_path(std::string_view directory, std::string_view name)
{
    std::string path(directory);
    if (!path.empty() && path.back() != '/' && path.back() != '\\')
        path.push_back('/');
    path += name;
    return path;
}

bool native_momentum_vertices(std::uint32_t count)
{
    return std::find(momentum_vertices.begin(), momentum_vertices.end(), count) != momentum_vertices.end();
}

void check_native_topology(const EnginePackage &package, std::uint32_t vertices, std::uint32_t joints)
{
    if (package.profile != "native")
        return;
    if (package.engine == BodyEngineId::momentum && (joints != momentum_joints || !native_momentum_vertices(vertices)))
        throw std::invalid_argument("momentum native topology mismatch");
    if (package.engine == BodyEngineId::metahuman && (vertices != metahuman_vertices || joints != metahuman_joints))
        throw std::invalid_argument("metahuman native topology mismatch");
}

std::uint32_t u32(const std::string &bytes, size_t offset)
{
    if (offset + 4 > bytes.size())
        throw std::invalid_argument("truncated GLB");
    std::uint32_t value = 0;
    std::memcpy(&value, bytes.data() + offset, 4);
    return value;
}

const Json &require_child(const Json &object, const char *key, Json::Kind kind)
{
    const auto *value = object.find(key);
    if (!value || value->kind != kind)
        throw std::invalid_argument(std::string("GLB missing ") + key);
    return *value;
}

template <typename T>
T read_le(const std::string &bin, size_t offset)
{
    if (offset + sizeof(T) > bin.size())
        throw std::invalid_argument("truncated GLB buffer");
    T value{};
    std::memcpy(&value, bin.data() + offset, sizeof(T));
    return value;
}

bool plain_file_name(std::string_view name)
{
    return !name.empty() && name != "." && name != ".." && name.find('/') == std::string_view::npos &&
           name.find('\\') == std::string_view::npos;
}

std::string lowercase_hex(std::string text)
{
    for (char &ch : text)
    {
        if (ch >= 'A' && ch <= 'F')
            ch = static_cast<char>(ch - 'A' + 'a');
        else if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f')))
            throw std::invalid_argument("sha256 must be 64 hex characters");
    }
    return text;
}

struct Mat4
{
    double m[16]{};
};

Mat4 identity_matrix()
{
    Mat4 out;
    out.m[0] = out.m[5] = out.m[10] = out.m[15] = 1;
    return out;
}

Mat4 multiply(const Mat4 &a, const Mat4 &b)
{
    Mat4 out;
    for (int col = 0; col < 4; ++col)
        for (int row = 0; row < 4; ++row)
            for (int k = 0; k < 4; ++k)
                out.m[col * 4 + row] += a.m[k * 4 + row] * b.m[col * 4 + k];
    return out;
}

Mat4 translation_matrix(double x, double y, double z)
{
    Mat4 out = identity_matrix();
    out.m[12] = x;
    out.m[13] = y;
    out.m[14] = z;
    return out;
}

Mat4 scale_matrix(double x, double y, double z)
{
    Mat4 out = identity_matrix();
    out.m[0] = x;
    out.m[5] = y;
    out.m[10] = z;
    return out;
}

Mat4 rotation_matrix(double x, double y, double z, double w)
{
    const double n = std::sqrt(x * x + y * y + z * z + w * w);
    if (!(n > 0))
        throw std::invalid_argument("GLB rotation is invalid");
    x /= n;
    y /= n;
    z /= n;
    w /= n;
    Mat4 out = identity_matrix();
    out.m[0] = 1 - 2 * (y * y + z * z);
    out.m[1] = 2 * (x * y + z * w);
    out.m[2] = 2 * (x * z - y * w);
    out.m[4] = 2 * (x * y - z * w);
    out.m[5] = 1 - 2 * (x * x + z * z);
    out.m[6] = 2 * (y * z + x * w);
    out.m[8] = 2 * (x * z + y * w);
    out.m[9] = 2 * (y * z - x * w);
    out.m[10] = 1 - 2 * (x * x + y * y);
    return out;
}

double json_number(const Json &value)
{
    if (value.kind != Json::Kind::number)
        throw std::invalid_argument("GLB transform is not numeric");
    return value.number;
}

Mat4 local_matrix(const Json &node)
{
    if (const auto *matrix = node.find("matrix"))
    {
        if (matrix->kind != Json::Kind::array || matrix->array.size() != 16)
            throw std::invalid_argument("GLB matrix must have 16 numbers");
        Mat4 out;
        for (int i = 0; i < 16; ++i)
            out.m[i] = json_number(matrix->array[static_cast<size_t>(i)]);
        return out;
    }
    double tx = 0, ty = 0, tz = 0, sx = 1, sy = 1, sz = 1, qx = 0, qy = 0, qz = 0, qw = 1;
    if (const auto *t = node.find("translation"); t && t->kind == Json::Kind::array && t->array.size() == 3)
    {
        tx = json_number(t->array[0]);
        ty = json_number(t->array[1]);
        tz = json_number(t->array[2]);
    }
    if (const auto *s = node.find("scale"); s && s->kind == Json::Kind::array && s->array.size() == 3)
    {
        sx = json_number(s->array[0]);
        sy = json_number(s->array[1]);
        sz = json_number(s->array[2]);
    }
    if (const auto *r = node.find("rotation"); r && r->kind == Json::Kind::array && r->array.size() == 4)
    {
        qx = json_number(r->array[0]);
        qy = json_number(r->array[1]);
        qz = json_number(r->array[2]);
        qw = json_number(r->array[3]);
    }
    return multiply(translation_matrix(tx, ty, tz), multiply(rotation_matrix(qx, qy, qz, qw), scale_matrix(sx, sy, sz)));
}

size_t component_bytes(int component)
{
    if (component == 5121)
        return 1;
    if (component == 5123)
        return 2;
    if (component == 5125 || component == 5126)
        return 4;
    throw std::invalid_argument("unsupported GLB component type");
}

size_t type_components(std::string_view type)
{
    if (type == "SCALAR")
        return 1;
    if (type == "VEC2")
        return 2;
    if (type == "VEC3")
        return 3;
    if (type == "VEC4")
        return 4;
    throw std::invalid_argument("unsupported GLB accessor type");
}

struct AccessorView
{
    size_t start = 0;
    size_t stride = 0;
    size_t count = 0;
    int component = 0;
    bool normalized = false;
};

AccessorView accessor_view(const Json &acc, const Json &views, const std::string &bin, std::string_view expected)
{
    if (acc.find("sparse"))
        throw std::invalid_argument("sparse GLB accessors are unsupported");
    const auto *type = acc.find("type");
    if (!type || type->kind != Json::Kind::string || type->string != expected)
        throw std::invalid_argument("unexpected GLB accessor type");
    AccessorView out;
    out.component = static_cast<int>(require_number(acc, "componentType"));
    out.count = static_cast<size_t>(require_number(acc, "count"));
    if (const auto *normalized = acc.find("normalized"); normalized && normalized->kind == Json::Kind::boolean)
        out.normalized = normalized->boolean;
    const size_t element = component_bytes(out.component) * type_components(expected);
    const int view = static_cast<int>(require_number(acc, "bufferView"));
    if (view < 0 || static_cast<size_t>(view) >= views.array.size())
        throw std::invalid_argument("GLB bufferView out of range");
    const auto &item = views.array[static_cast<size_t>(view)];
    const size_t view_start = item.find("byteOffset") ? static_cast<size_t>(item.find("byteOffset")->number) : 0;
    const size_t view_length = static_cast<size_t>(require_number(item, "byteLength"));
    const size_t extra = acc.find("byteOffset") ? static_cast<size_t>(acc.find("byteOffset")->number) : 0;
    out.stride = element;
    if (const auto *stride = item.find("byteStride"); stride && stride->kind == Json::Kind::number && stride->number > 0)
        out.stride = static_cast<size_t>(stride->number);
    if (out.stride < element)
        throw std::invalid_argument("GLB byteStride is short");
    out.start = view_start + extra;
    if (out.count && (extra > view_length || out.start + (out.count - 1) * out.stride + element > view_start + view_length ||
                      out.start + (out.count - 1) * out.stride + element > bin.size()))
        throw std::invalid_argument("GLB buffer is short");
    return out;
}

Character read_bind_glb(const std::string &bytes)
{
    static_assert(std::endian::native == std::endian::little && sizeof(float) == 4);
    if (bytes.size() < 20 || bytes.substr(0, 4) != "glTF")
        throw std::invalid_argument("expected a GLB mesh");
    if (u32(bytes, 4) != 2)
        throw std::invalid_argument("unsupported GLB version");
    size_t offset = 12;
    std::string json, bin;
    while (offset + 8 <= bytes.size())
    {
        const auto length = u32(bytes, offset);
        const auto type = u32(bytes, offset + 4);
        offset += 8;
        if (offset + length > bytes.size())
            throw std::invalid_argument("truncated GLB chunk");
        if (type == 0x4E4F534A)
            json = bytes.substr(offset, length);
        else if (type == 0x004E4942)
            bin = bytes.substr(offset, length);
        offset += length;
    }
    const auto root = parse_json(json);
    const auto &meshes = require_child(root, "meshes", Json::Kind::array);
    const auto &accessors = require_child(root, "accessors", Json::Kind::array);
    const auto &views = require_child(root, "bufferViews", Json::Kind::array);
    const auto &nodes = require_child(root, "nodes", Json::Kind::array);
    const auto &skins = require_child(root, "skins", Json::Kind::array);
    if (meshes.array.empty() || skins.array.empty())
        throw std::invalid_argument("GLB needs a skinned mesh");
    const auto *primitives = meshes.array[0].find("primitives");
    if (!primitives || primitives->kind != Json::Kind::array || primitives->array.empty())
        throw std::invalid_argument("GLB mesh has no primitives");
    const auto &primitive = primitives->array[0];
    const auto &attributes = require_child(primitive, "attributes", Json::Kind::object);
    auto accessor = [&](int index) -> const Json & {
        if (index < 0 || static_cast<size_t>(index) >= accessors.array.size())
            throw std::invalid_argument("GLB accessor out of range");
        return accessors.array[static_cast<size_t>(index)];
    };
    auto read_vec3 = [&](int index) {
        const auto layout = accessor_view(accessor(index), views, bin, "VEC3");
        if (layout.component != 5126)
            throw std::invalid_argument("GLB positions must be float");
        std::vector<Vec3> out(layout.count);
        for (size_t i = 0; i < layout.count; ++i)
            for (int k = 0; k < 3; ++k)
                out[i][k] = read_le<float>(bin, layout.start + i * layout.stride + static_cast<size_t>(k) * 4);
        return out;
    };
    Character body;
    body.positions = read_vec3(static_cast<int>(require_number(attributes, "POSITION")));
    if (attributes.find("NORMAL"))
        body.normals = read_vec3(static_cast<int>(require_number(attributes, "NORMAL")));
    const auto index_layout = accessor_view(accessor(static_cast<int>(require_number(primitive, "indices"))), views, bin, "SCALAR");
    if (index_layout.count % 3)
        throw std::invalid_argument("GLB indices are not triangles");
    body.triangles.resize(index_layout.count / 3);
    for (size_t i = 0; i < body.triangles.size(); ++i)
        for (int k = 0; k < 3; ++k)
        {
            const size_t at = index_layout.start + (i * 3 + static_cast<size_t>(k)) * index_layout.stride;
            std::uint32_t id = 0;
            if (index_layout.component == 5125)
                id = read_le<std::uint32_t>(bin, at);
            else if (index_layout.component == 5123)
                id = read_le<std::uint16_t>(bin, at);
            else if (index_layout.component == 5121)
                id = read_le<std::uint8_t>(bin, at);
            else
                throw std::invalid_argument("unsupported GLB index type");
            if (id >= body.positions.size())
                throw std::invalid_argument("GLB index out of range");
            body.triangles[i][k] = id;
        }
    const auto joint_layout =
        accessor_view(accessor(static_cast<int>(require_number(attributes, "JOINTS_0"))), views, bin, "VEC4");
    const auto weight_layout =
        accessor_view(accessor(static_cast<int>(require_number(attributes, "WEIGHTS_0"))), views, bin, "VEC4");
    if (joint_layout.count != body.positions.size() || weight_layout.count != body.positions.size())
        throw std::invalid_argument("GLB skin buffers do not match the mesh");
    body.skin.resize(body.positions.size());
    const auto &skin = skins.array[0];
    const auto &joint_nodes = require_child(skin, "joints", Json::Kind::array);
    if (joint_nodes.array.size() > 65535)
        throw std::invalid_argument("GLB skin has too many joints");
    for (size_t i = 0; i < body.positions.size(); ++i)
        for (int k = 0; k < 4; ++k)
        {
            const size_t joint_at = joint_layout.start + i * joint_layout.stride + static_cast<size_t>(k) * component_bytes(joint_layout.component);
            std::uint32_t joint = 0;
            if (joint_layout.component == 5123)
                joint = read_le<std::uint16_t>(bin, joint_at);
            else if (joint_layout.component == 5121)
                joint = read_le<std::uint8_t>(bin, joint_at);
            else
                throw std::invalid_argument("unsupported GLB joint index type");
            if (joint >= joint_nodes.array.size())
                throw std::invalid_argument("GLB joint index out of range");
            body.skin[i].joints[static_cast<size_t>(k)] = static_cast<std::uint16_t>(joint);
            const size_t weight_at =
                weight_layout.start + i * weight_layout.stride + static_cast<size_t>(k) * component_bytes(weight_layout.component);
            if (weight_layout.component == 5126)
                body.skin[i].weights[static_cast<size_t>(k)] = read_le<float>(bin, weight_at);
            else if (weight_layout.normalized && weight_layout.component == 5121)
                body.skin[i].weights[static_cast<size_t>(k)] = read_le<std::uint8_t>(bin, weight_at) / 255.f;
            else if (weight_layout.normalized && weight_layout.component == 5123)
                body.skin[i].weights[static_cast<size_t>(k)] = read_le<std::uint16_t>(bin, weight_at) / 65535.f;
            else
                throw std::invalid_argument("unsupported GLB weight type");
        }
    std::vector<int> node_parent(nodes.array.size(), -1);
    for (size_t n = 0; n < nodes.array.size(); ++n)
        if (const auto *children = nodes.array[n].find("children"); children && children->kind == Json::Kind::array)
            for (const auto &child : children->array)
            {
                const int id = static_cast<int>(child.number);
                if (id < 0 || static_cast<size_t>(id) >= nodes.array.size())
                    throw std::invalid_argument("GLB child out of range");
                if (node_parent[static_cast<size_t>(id)] >= 0)
                    throw std::invalid_argument("GLB node has two parents");
                node_parent[static_cast<size_t>(id)] = static_cast<int>(n);
            }
    std::vector<Mat4> world(nodes.array.size());
    std::vector<char> state(nodes.array.size(), 0);
    auto compute_world = [&](auto &&self, size_t n) -> void {
        if (state[n] == 2)
            return;
        if (state[n] == 1)
            throw std::invalid_argument("GLB node cycle");
        state[n] = 1;
        const Mat4 local = local_matrix(nodes.array[n]);
        if (node_parent[n] >= 0)
        {
            self(self, static_cast<size_t>(node_parent[n]));
            world[n] = multiply(world[static_cast<size_t>(node_parent[n])], local);
        }
        else
            world[n] = local;
        state[n] = 2;
    };
    for (size_t n = 0; n < nodes.array.size(); ++n)
        compute_world(compute_world, n);
    std::vector<int> node_to_joint(nodes.array.size(), -1);
    body.skeleton.joints.resize(joint_nodes.array.size());
    for (size_t j = 0; j < joint_nodes.array.size(); ++j)
    {
        const int node = static_cast<int>(joint_nodes.array[j].number);
        if (node < 0 || static_cast<size_t>(node) >= nodes.array.size())
            throw std::invalid_argument("GLB joint node out of range");
        if (node_to_joint[static_cast<size_t>(node)] >= 0)
            throw std::invalid_argument("GLB joint node is repeated");
        node_to_joint[static_cast<size_t>(node)] = static_cast<int>(j);
    }
    for (size_t j = 0; j < joint_nodes.array.size(); ++j)
    {
        const int node = static_cast<int>(joint_nodes.array[j].number);
        auto &joint = body.skeleton.joints[j];
        const auto &item = nodes.array[static_cast<size_t>(node)];
        joint.name = item.find("name") && item.find("name")->kind == Json::Kind::string ? item.find("name")->string
                                                                                       : ("joint" + std::to_string(j));
        joint.world_mm = {world[static_cast<size_t>(node)].m[12] * 1000, world[static_cast<size_t>(node)].m[13] * 1000,
                          world[static_cast<size_t>(node)].m[14] * 1000};
        int parent_node = node_parent[static_cast<size_t>(node)];
        joint.parent = -1;
        while (parent_node >= 0)
        {
            if (node_to_joint[static_cast<size_t>(parent_node)] >= 0)
            {
                joint.parent = node_to_joint[static_cast<size_t>(parent_node)];
                break;
            }
            parent_node = node_parent[static_cast<size_t>(parent_node)];
        }
        joint.local_mm = joint.world_mm;
        if (joint.parent >= 0)
        {
            const int parent_node_id = static_cast<int>(joint_nodes.array[static_cast<size_t>(joint.parent)].number);
            const auto &parent_world = world[static_cast<size_t>(parent_node_id)];
            joint.local_mm.x -= parent_world.m[12] * 1000;
            joint.local_mm.y -= parent_world.m[13] * 1000;
            joint.local_mm.z -= parent_world.m[14] * 1000;
        }
    }
    if (body.normals.size() != body.positions.size())
    {
        body.normals.assign(body.positions.size(), {});
        for (auto tri : body.triangles)
        {
            const auto &a = body.positions.at(tri[0]);
            const auto &b = body.positions.at(tri[1]);
            const auto &c = body.positions.at(tri[2]);
            const Vec3 u{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
            const Vec3 v{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
            const Vec3 n{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
            for (auto id : tri)
                for (int k = 0; k < 3; ++k)
                    body.normals[id][k] += n[k];
        }
        for (auto &n : body.normals)
        {
            const float length = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            if (length > 0)
                for (float &c : n)
                    c /= length;
        }
    }
    return body;
}

double mesh_height_mm(const Character &body)
{
    float lo = body.positions.front()[1], hi = lo;
    for (const auto &p : body.positions)
    {
        lo = std::min(lo, p[1]);
        hi = std::max(hi, p[1]);
    }
    return (hi - lo) * 1000.;
}

double ring_mm(const Character &body, const std::vector<std::uint32_t> &vertices)
{
    std::vector<float> xyz;
    xyz.reserve(body.positions.size() * 3);
    for (const auto &p : body.positions)
        xyz.insert(xyz.end(), p.begin(), p.end());
    return circumference_mm(xyz, vertices);
}

double slice_mm(const Character &body, double height_mm, PointMm joint)
{
    struct Segment
    {
        double ax, az, bx, bz;
    };
    std::vector<Segment> segments;
    for (const auto &face : body.triangles)
    {
        std::array<std::array<double, 2>, 2> hit{};
        int count = 0;
        for (int k = 0; k < 3; ++k)
        {
            const auto &a = body.positions.at(face[k]);
            const auto &b = body.positions.at(face[(k + 1) % 3]);
            const double y0 = a[1] * 1000., y1 = b[1] * 1000.;
            if ((y0 < height_mm) == (y1 < height_mm))
                continue;
            const double t = (height_mm - y0) / (y1 - y0);
            if (count < 2)
                hit[count] = {a[0] + t * (b[0] - a[0]), a[2] + t * (b[2] - a[2])};
            ++count;
        }
        if (count >= 2)
            segments.push_back({hit[0][0], hit[0][1], hit[1][0], hit[1][1]});
    }
    if (segments.empty())
        throw std::invalid_argument("slice tape missed the surface");
    const double jx = joint.x / 1000., jz = joint.z / 1000.;
    std::vector<char> used(segments.size(), 0);
    double best = 0, best_distance = 1e9;
    for (size_t seed = 0; seed < segments.size(); ++seed)
    {
        if (used[seed])
            continue;
        std::vector<size_t> stack{seed};
        used[seed] = 1;
        double length = 0, nearest = 1e9;
        while (!stack.empty())
        {
            const auto current = segments[stack.back()];
            stack.pop_back();
            length += std::hypot(current.ax - current.bx, current.az - current.bz);
            const double mx = 0.5 * (current.ax + current.bx), mz = 0.5 * (current.az + current.bz);
            nearest = std::min(nearest, std::hypot(mx - jx, mz - jz));
            for (size_t other = 0; other < segments.size(); ++other)
            {
                if (used[other])
                    continue;
                const auto &candidate = segments[other];
                const double gap = std::min({std::hypot(current.ax - candidate.ax, current.az - candidate.az),
                                             std::hypot(current.ax - candidate.bx, current.az - candidate.bz),
                                             std::hypot(current.bx - candidate.ax, current.bz - candidate.az),
                                             std::hypot(current.bx - candidate.bx, current.bz - candidate.bz)});
                if (gap < 1e-4)
                {
                    used[other] = 1;
                    stack.push_back(other);
                }
            }
        }
        if (nearest < best_distance)
        {
            best_distance = nearest;
            best = length;
        }
    }
    return best * 1000.;
}

std::string json_escape(std::string_view text)
{
    std::string out = "\"";
    for (unsigned char ch : text)
    {
        if (ch == '"' || ch == '\\')
        {
            out.push_back('\\');
            out.push_back(static_cast<char>(ch));
        }
        else if (ch == '\n')
            out += "\\n";
        else if (ch == '\r')
            out += "\\r";
        else if (ch == '\t')
            out += "\\t";
        else if (ch < 0x20)
            continue;
        else
            out.push_back(static_cast<char>(ch));
    }
    out.push_back('"');
    return out;
}

} // namespace

BodyEngineId parse_engine(std::string_view name)
{
    if (name == "avatelier")
        return BodyEngineId::avatelier;
    if (name == "momentum")
        return BodyEngineId::momentum;
    if (name == "metahuman")
        return BodyEngineId::metahuman;
    throw std::invalid_argument("unknown body engine");
}

std::string_view engine_name(BodyEngineId id)
{
    switch (id)
    {
    case BodyEngineId::momentum:
        return "momentum";
    case BodyEngineId::metahuman:
        return "metahuman";
    case BodyEngineId::avatelier:
        return "avatelier";
    }
    throw std::invalid_argument("unknown body engine");
}

std::vector<EngineInfo> list_engines()
{
    auto ops = [](bool packaged) {
        const auto support = packaged ? EngineSupport::requires_package : EngineSupport::available;
        const std::string reason = packaged ? "local package required" : "";
        return std::vector<EngineOperation>{{"inspect", support, reason},
                                            {"measure", support, reason},
                                            {"export", support, reason},
                                            {"fit", EngineSupport::incompatible, "fitting is not in this revision"}};
    };
    return {{BodyEngineId::avatelier, "avatelier", false, "Avatelier original geometry", ops(false)},
            {BodyEngineId::momentum, "momentum", true, "Apache-2.0 Momentum Human Rig, user-supplied", ops(true)},
            {BodyEngineId::metahuman, "metahuman", true, "Publisher terms, user-supplied MetaHuman package", ops(true)}};
}

std::string file_sha256(std::string_view path)
{
    return sha256_hex(read_file(path));
}

EnginePackage read_engine_package(std::string_view directory)
{
    const auto root = parse_json(read_file(join_path(directory, "manifest.json")));
    if (root.kind != Json::Kind::object)
        throw std::invalid_argument("manifest must be an object");
    EnginePackage package;
    package.schema = static_cast<int>(require_number(root, "schema"));
    if (package.schema != 1)
        throw std::invalid_argument("unsupported package schema");
    package.engine = parse_engine(require_string(root, "engine"));
    if (package.engine == BodyEngineId::avatelier)
        throw std::invalid_argument("avatelier engine does not use a package");
    if (const auto *profile = root.find("profile"); profile && profile->kind == Json::Kind::string)
        package.profile = profile->string;
    if (package.profile != "bind" && package.profile != "native")
        throw std::invalid_argument("profile must be bind or native");
    package.revision = require_string(root, "revision");
    package.mesh = require_string(root, "mesh");
    package.sha256 = require_string(root, "sha256");
    if (package.sha256.size() != 64)
        throw std::invalid_argument("sha256 must be 64 hex characters");
    package.sha256 = lowercase_hex(package.sha256);
    if (!plain_file_name(package.mesh))
        throw std::invalid_argument("package mesh must be a file name in the package directory");
    if (const auto *units = root.find("units"); units && units->kind == Json::Kind::string)
        package.units = units->string;
    if (const auto *up = root.find("up"); up && up->kind == Json::Kind::string)
        package.up = up->string;
    if (const auto *forward = root.find("forward"); forward && forward->kind == Json::Kind::string)
        package.forward = forward->string;
    if (package.units != "m" || package.up != "Y" || package.forward != "+Z")
        throw std::invalid_argument("package must use metres, Y up, +Z forward");
    package.vertex_count = static_cast<std::uint32_t>(require_number(root, "vertex_count"));
    package.joint_count = static_cast<std::uint32_t>(require_number(root, "joint_count"));
    if (const auto *tapes = root.find("tapes"); tapes && tapes->kind == Json::Kind::object)
        for (const auto &[id, tape] : tapes->object)
        {
            if (!tape)
                throw std::invalid_argument("tape must be an object");
            EngineTape item;
            item.id = id;
            item.kind = require_string(*tape, "kind");
            if (item.kind == "slice")
                item.joint = require_string(*tape, "joint");
            else if (item.kind == "ring")
            {
                const auto *vertices = tape->find("vertices");
                if (!vertices || vertices->kind != Json::Kind::array || vertices->array.size() < 3)
                    throw std::invalid_argument("ring tape needs at least three vertices");
                for (const auto &vertex : vertices->array)
                    item.vertices.push_back(static_cast<std::uint32_t>(vertex.number));
            }
            else
                throw std::invalid_argument("tape kind must be ring or slice");
            package.tapes.push_back(std::move(item));
        }
    return package;
}

EngineSurface load_engine_surface(BodyEngineId id, std::string_view package_directory)
{
    EngineSurface surface;
    surface.engine = id;
    if (id == BodyEngineId::avatelier)
    {
        if (!package_directory.empty())
            throw std::invalid_argument("avatelier engine does not use a package");
        surface.revision = "procedural-v1";
        surface.body = build_character(BodyRecipe{});
        surface.digest = "procedural";
        return surface;
    }
    if (package_directory.empty())
        throw std::invalid_argument("local package required");
    const auto package = read_engine_package(package_directory);
    if (package.engine != id)
        throw std::invalid_argument("package engine mismatch");
    const auto mesh_path = join_path(package_directory, package.mesh);
    const auto digest = file_sha256(mesh_path);
    if (digest != package.sha256)
        throw std::invalid_argument("package digest mismatch");
    surface.body = read_bind_glb(read_file(mesh_path));
    if (surface.body.positions.size() != package.vertex_count || surface.body.skeleton.joints.size() != package.joint_count)
        throw std::invalid_argument("package topology mismatch");
    check_native_topology(package, package.vertex_count, package.joint_count);
    surface.revision = package.revision;
    surface.digest = digest;
    return surface;
}

std::vector<EngineMeasure> measure_engine_surface(const EngineSurface &surface, const EnginePackage &package)
{
    if (surface.body.positions.empty())
        throw std::invalid_argument("empty engine surface");
    std::vector<EngineMeasure> rows;
    rows.push_back({"height", "mm", "Floor to crown of the bind surface.", mesh_height_mm(surface.body)});
    if (surface.engine == BodyEngineId::avatelier)
    {
        const auto girths = measure_girths(surface.body);
        rows.push_back({"chest", "mm", "Horizontal chest slice on the bind surface.", girths[0]});
        rows.push_back({"waist", "mm", "Horizontal waist slice on the bind surface.", girths[1]});
        rows.push_back({"hip", "mm", "Horizontal hip slice on the bind surface.", girths[2]});
        return rows;
    }
    if (package.tapes.empty())
        throw std::invalid_argument("imported package must declare measurement tapes");
    for (const auto &tape : package.tapes)
    {
        EngineMeasure row;
        row.id = tape.id;
        if (tape.kind == "ring")
        {
            row.definition = "Closed authored ring on this package revision.";
            row.value = ring_mm(surface.body, tape.vertices);
        }
        else
        {
            row.definition = "Horizontal slice 0.01 mm above the named joint.";
            const auto &joint = surface.body.skeleton.at(tape.joint);
            row.value = slice_mm(surface.body, joint.world_mm.y + 0.01, joint.world_mm);
        }
        rows.push_back(std::move(row));
    }
    return rows;
}

std::string inspect_engine_json(const EngineSurface &surface, const std::vector<EngineMeasure> &measures)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(10);
    out << "{\"ok\":true,\"engine\":" << json_escape(engine_name(surface.engine)) << ",\"revision\":"
        << json_escape(surface.revision) << ",\"sha256\":" << json_escape(surface.digest)
        << ",\"vertex_count\":" << surface.body.positions.size() << ",\"joint_count\":" << surface.body.skeleton.joints.size()
        << ",\"unit\":\"mm\",\"measurements\":[";
    for (size_t i = 0; i < measures.size(); ++i)
    {
        if (i)
            out << ',';
        out << "{\"id\":" << json_escape(measures[i].id) << ",\"unit\":" << json_escape(measures[i].unit)
            << ",\"definition\":" << json_escape(measures[i].definition) << ",\"value\":" << measures[i].value << '}';
    }
    out << "]}";
    return out.str();
}

void write_engine_glb(const EngineSurface &surface, std::ostream &output)
{
    write_glb(surface.body, output);
}
} // namespace avatelier
