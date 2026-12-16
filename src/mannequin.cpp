#include "avatelier/mannequin.hpp"
#include "avatelier/body.hpp"
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace avatelier
{
Mannequin mannequin(Dimensions d, LegControls legs)
{
    auto range = [](double x, double low, double high) {
        if (!(x >= low && x <= high))
            throw std::invalid_argument("dimension outside mannequin v1 range");
    };
    range(d.height_mm, 1400, 2100);
    range(d.shoulder_mm, 320, 540);
    range(d.chest_mm, 700, 1300);
    range(d.waist_mm, 550, 1250);
    range(d.hip_mm, 750, 1350);
    range(legs.thigh_scale, .85, 1.15);
    range(legs.shin_scale, .85, 1.15);
    // Piecewise linear bind-space warp. Keep soles and shoulder girdle fixed.
    const double ankle = .075, knee = .267, hip = .505, shoulder = .792;
    const double newKnee = ankle + (knee - ankle) * legs.shin_scale;
    const double newHip = newKnee + (hip - knee) * legs.thigh_scale;
    bool armSection = false;
    auto height = [&](double y) {
        if (armSection || (legs.thigh_scale == 1 && legs.shin_scale == 1) || y <= ankle || y >= shoulder)
            return y;
        if (y <= knee)
            return ankle + (y - ankle) * legs.shin_scale;
        if (y <= hip)
            return newKnee + (y - knee) * legs.thigh_scale;
        return newHip + (y - hip) * (shoulder - newHip) / (shoulder - hip);
    };
    Mannequin m;
    using Loop = Mannequin::Loop;
    constexpr unsigned n = Mannequin::sides;
    const double h = d.height_mm, s = d.shoulder_mm / 2;
    auto point = [&](double x, double y, double z) {
        auto id = static_cast<std::uint32_t>(m.xyz.size() / 3);
        for (double v : {x, y, z})
            m.xyz.push_back(static_cast<float>(v / 1000));
        return id;
    };
    Loop prev{};
    bool start = true;
    auto cap = [&](double x, double y, double z, bool top) {
        auto c = point(x, h * height(y), z);
        for (unsigned i = 0; i < n; i++)
        {
            auto a = prev[i], b = prev[(i + 1) % n];
            if (top)
                m.triangles.push_back({c, b, a});
            else
                m.triangles.push_back({c, a, b});
        }
        start = top;
    };
    // Loft sections from soles to crown. Normalize the polygon perimeter,
    // not the analytic ellipse, to match the measurement API.
    auto section = [&](double y, double rx, double rz, double x = 0, double z = 0, double target = 0) {
        Loop row{};
        for (unsigned i = 0; i < n; i++)
        {
            double angle = 2 * std::numbers::pi * i / n;
            row[i] = point(x + rx * std::cos(angle), h * height(y), z + rz * std::sin(angle));
        }
        if (target > 0)
        {
            double k = target / circumference_mm(m.xyz, row);
            for (auto id : row)
            {
                m.xyz[3 * id] = float(x / 1000 + (m.xyz[3 * id] - x / 1000) * k);
                m.xyz[3 * id + 2] = float(z / 1000 + (m.xyz[3 * id + 2] - z / 1000) * k);
            }
        }
        if (start)
        {
            prev = row;
            cap(x, y, z, false);
        }
        else
            for (unsigned i = 0; i < n; i++)
            {
                unsigned j = (i + 1) % n;
                m.triangles.push_back({prev[i], row[i], prev[j]});
                m.triangles.push_back({prev[j], row[i], row[j]});
            }
        prev = row;
        return row;
    };
    const double p = d.hip_mm / 980, scale = h / 1750;
    section(.456, 75 * p, 65 * p);
    section(.485, 148 * p, 100 * p, 0, -8);
    m.hip = section(.53, 175, 130, 0, -10, d.hip_mm);
    section(.565, 160, 117, 0, -5, (d.hip_mm + d.waist_mm) / 2);
    m.waist = section(.603, 145, 110, 0, 0, d.waist_mm);
    section(.65, 155, 115, 0, 2, (d.waist_mm + d.chest_mm) / 2);
    m.chest = section(.705, 172, 130, 0, 5, d.chest_mm);
    section(.75, .88 * s, 105 * scale);
    m.shoulders = section(.792, s, 92 * scale);
    section(.81, .86 * s, 77 * scale);
    section(.831, 70 * scale, 67 * scale);
    section(.86, 55 * scale, 58 * scale);
    section(.882, 60 * scale, 60 * scale);
    cap(0, .882, 0, true);
    section(.862, 36 * scale, 45 * scale, 0, 38 * scale);
    section(.884, 67 * scale, 80 * scale, 0, 19 * scale);
    section(.925, 82 * scale, 102 * scale, 0, 8 * scale);
    section(.963, 78 * scale, 96 * scale);
    section(.985, 58 * scale, 73 * scale);
    section(.998, 23 * scale, 29 * scale);
    cap(0, 1, 0, true);
    for (double side : {-1., 1.})
    {
        armSection = false;
        auto &limb = side > 0 ? m.left_leg : m.right_leg;
        double leg = side * 90 * p;
        auto lower = [&](double y, double r, double depth, double z = 0) {
            return section(y, r * p, depth * p, leg, z * scale);
        };
        lower(0, 47, 121, 60);
        limb.foot = lower(.026, 51, 130, 60);
        lower(.05, 36, 65, 12);
        limb.ankle = lower(.075, 32, 40);
        lower(.16, 54, 63, -10);
        lower(.215, 60, 65, -8);
        limb.knee = lower(.267, 52, 57, 6);
        lower(.295, 59, 63, 6);
        lower(.39, 79, 88);
        lower(.465, 86, 98);
        limb.hip = lower(.505, 73, 77);
        cap(leg, .505, 0, true);
        armSection = true;
        auto &region = side > 0 ? m.left_arm : m.right_arm;
        unsigned row = 0;
        auto arm = [&](double y, double offset, double r, double depth) {
            region.rows.at(row) = section(y, r * scale, depth * scale, side * (s + offset * scale));
            if (row == 0)
                region.hand_cap = static_cast<std::uint32_t>(m.xyz.size() / 3 - 1);
            ++row;
        };
        arm(.389, 204, 14, 19);
        arm(.41, 194, 24, 39);
        arm(.45, 174, 29, 44);
        arm(.478, 160, 27, 30);
        arm(.56, 119, 45, 48);
        arm(.614, 92, 40, 43);
        arm(.69, 53, 52, 57);
        arm(.758, 15, 58, 65);
        arm(.789, -3, 51, 54);
        arm(.81, -10, 27, 29);
        cap(side * (s - 10 * scale), .81, 0, true);
    }
    return m;
}
} // namespace avatelier
