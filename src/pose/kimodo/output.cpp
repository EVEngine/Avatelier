#include "native.hpp"
#include <Poco/Checksum.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numbers>
namespace km
{
namespace
{
using V = std::array<double, 3>;
V delta(const float *a, const float *b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
V relative(const float *m, V a)
{
    V r{};
    for (int j = 0; j < 3; ++j)
        for (int i = 0; i < 3; ++i)
            r[j] += m[3 * i + j] * a[i];
    return r;
}
double dot(V x, V y)
{
    return x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
}
constexpr double deg = 180 / std::numbers::pi;
double angle(double y, double x)
{
    return std::atan2(y, x) * deg;
}
double bend(V x, V y)
{
    double d = dot(x, y);
    return angle(std::sqrt(std::max(0., dot(x, x) * dot(y, y) - d * d)), d);
}
void channels(std::ostream &csv, const Joint *p, const Joint &start)
{
    auto add = [&](double v) { csv << ',' << v; };
    for (double d : delta(p[0].p, start.p))
        add(1000 * d);
    for (auto [child, parent] : {std::pair{0, -1}, {3, 0}, {6, 3}})
    {
        auto col = [&](int k) {
            auto r = p[child].rot;
            V a{r[k], r[k + 3], r[k + 6]};
            return parent < 0 ? a : relative(p[parent].rot, a);
        };
        auto z = col(2);
        add(angle(z[0], z[2]));
        add(deg * std::asin(std::clamp(-z[1], -1., 1.)));
        if (child != 6)
            add(angle(col(0)[1], col(1)[1]));
    }
    for (int side = 0; side < 2; side++)
    {
        int s = 11 + 6 * side, h = 22 + 4 * side, sign = 1 - 2 * side;
        auto bone = [&](int i) { return delta(p[i + 1].p, p[i].p); };
        auto a = relative(p[3].rot, bone(s)), b = relative(p[0].rot, bone(h));
        add(std::max(0., angle(sign * a[0], -a[1])));
        add(angle(a[2], std::hypot(a[0], a[1])));
        add(bend(bone(s), bone(s + 1)));
        add(angle(sign * b[0], -b[1]));
        add(angle(b[2], std::hypot(b[0], b[1])));
        add(bend(bone(h), bone(h + 1)));
        auto r = p[h + 2].rot;
        auto foot = relative(p[h + 1].rot, {r[2], r[5], r[8]});
        add(angle(foot[1], foot[2]));
    }
}
// NPZ consists of two uncompressed ZIP entries with little-endian NPY arrays.
void archive(std::ostream &out, const std::vector<Joint> &joints)
{
    std::string directory;
    auto u16 = [](unsigned n) { return std::string{char(n), char(n >> 8)}; };
    auto u32 = [&](unsigned n) { return u16(n) + u16(n >> 16); };
    for (bool rot : {false, true})
    {
        std::string name = rot ? "global_rot_mats.npy" : "posed_joints.npy";
        std::string header = "{'descr': '<f4', 'fortran_order': False, 'shape': (" +
                             std::to_string(joints.size() / 30) + (rot ? ", 30, 3, 3), }" : ", 30, 3), }");
        header.append((64 - (11 + header.size()) % 64) % 64, ' ');
        header += '\n';
        std::string data = "\x93NUMPY" + u16(1) + u16(unsigned(header.size())) + header;
        for (auto &j : joints)
            data.append(reinterpret_cast<const char *>(rot ? j.rot : j.p), rot ? 36 : 12);
        Poco::Checksum sum(Poco::Checksum::TYPE_CRC32);
        sum.update(data);
        auto size = u32(unsigned(data.size()));
        auto info = u16(20) + u16(0) + u16(0) + u16(0) + u16(33) + u32(sum.checksum()) + size + size +
                    u16(unsigned(name.size())) + u16(0);
        directory += u32(0x02014b50) + u16(20) + info + std::string(10, 0) + u32(unsigned(out.tellp())) + name;
        out << u32(0x04034b50) << info << name << data;
    }
    auto offset = u32(unsigned(out.tellp()));
    out << directory << u32(0x06054b50) << u32(0) << u16(2) << u16(2) << u32(unsigned(directory.size())) << offset
        << u16(0);
}
} // namespace
void Motion::save(const std::filesystem::path &stem) const
{
    if (joints.empty() || joints.size() % 30)
        throw std::runtime_error("Invalid SOMA clip");
    auto file = stem;
    std::ofstream csv(file.concat(".csv"));
    csv.exceptions(std::ios::failbit | std::ios::badbit);
    csv << "frame,root.x,root.y,root.z,pelvis.yaw,pelvis.pitch,pelvis.roll,spine.yaw,spine.pitch,spine.roll,neck.yaw,"
           "neck.pitch";
    for (auto side : {".L", ".R"})
        for (auto key : {"lift", "reach", "elbow", "abduct", "hip", "knee", "ankle"})
            csv << ',' << key << side;
    csv << '\n' << std::setprecision(10);
    for (size_t i = 0; i < joints.size(); i += 30)
    {
        csv << i / 30;
        channels(csv, joints.data() + i, joints.front());
        csv << '\n';
    }
    csv.close();
    file = stem;
    std::ofstream npz(file.concat(".npz"), std::ios::binary);
    npz.exceptions(std::ios::failbit | std::ios::badbit);
    archive(npz, joints);
    npz.close();
}
} // namespace km
