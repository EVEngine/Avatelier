#include "avatelier/pose/autopose.hpp"
#include "reference_tables.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <span>
#include <stdexcept>
#include <vector>

namespace avatelier
{
using S = std::string;
AutoPose::AutoPose(const BodyRecipe &recipe) : rig(recipe)
{
    MotionRequest r;
    r.automatic = AutoContact::off;
    auto neutral = rig.solve(r);
    for (S name : {"pelvis", "chest", "head"})
        bind[name] = neutral.skeleton.at(name).world_mm;
    for (S side : {".L", ".R"})
        for (S name : {"shoulder", "elbow", "wrist", "hip", "knee", "ankle"})
            bind[name + side] = neutral.skeleton.at(name + side).world_mm;
}


namespace
{
constexpr const char *channels[] = {
    "root.y","spine.pitch","spine.roll","spine.yaw","lift.L","reach.L","twist.L","elbow.L",
    "hip.L","knee.L","ankle.L","lift.R","reach.R","twist.R","elbow.R","hip.R","knee.R","ankle.R"
};
struct Net
{
    std::vector<float> w0, w1, w2, w3, w4, w5;
};
std::vector<float> read_floats(std::ifstream &in, std::uint32_t count, const std::string &path)
{
    if (count > 1u << 20)
        throw std::runtime_error(path + ": autopose weights are too large");
    std::vector<float> values(count);
    in.read(reinterpret_cast<char *>(values.data()), count * sizeof(float));
    if (!in)
        throw std::runtime_error(path + ": truncated autopose weights");
    return values;
}
const Net &weights()
{
    static const Net net = [] {
        auto path = detail::data_file("pose/autopose.bin");
        std::ifstream in(path, std::ios::binary);
        if (!in)
            throw std::runtime_error("cannot open " + path.string());
        char magic[8]{};
        in.read(magic, 8);
        if (!in || std::memcmp(magic, "AVAPO01", 8) != 0)
            throw std::runtime_error(path.string() + ": unexpected autopose weight type");
        std::uint32_t shape[4]{};
        in.read(reinterpret_cast<char *>(shape), sizeof(shape));
        if (!in)
            throw std::runtime_error(path.string() + ": truncated autopose weights");
        auto name = path.string();
        auto product = [&](std::uint32_t a, std::uint32_t b) {
            if (a == 0 || b > (1u << 20) / a)
                throw std::runtime_error(name + ": autopose weights are too large");
            return a * b;
        };
        Net loaded{
            read_floats(in, product(shape[0], shape[1]), name),
            read_floats(in, shape[1], name),
            read_floats(in, product(shape[1], shape[2]), name),
            read_floats(in, shape[2], name),
            read_floats(in, product(shape[2], shape[3]), name),
            read_floats(in, shape[3], name),
        };
        if (in.get() != EOF)
            throw std::runtime_error(name + ": trailing bytes in autopose weights");
        if (shape[0] != 60 || shape[3] != std::size(channels) || loaded.w1.size() != 64 || loaded.w3.size() != 64)
            throw std::runtime_error(name + ": unexpected autopose weight shape");
        return loaded;
    }();
    return net;
}
std::vector<double> dense(std::span<const double> x, std::span<const float> weights,
                          std::span<const float> bias, bool relu)
{
    if (bias.empty() || weights.size() != x.size() * bias.size())
        throw std::runtime_error("autopose weight shape");
    std::vector<double> result(bias.size());
    for (size_t j = 0; j < bias.size(); ++j)
    {
        double y = bias[j];
        for (size_t i = 0; i < x.size(); ++i)
            y += x[i] * weights[i * bias.size() + j];
        result[j] = relu ? std::max(y, 0.) : y;
    }
    return result;
}
}

Channels AutoPose::predict(const PosePins &pins) const
{
    std::array<double,60> x{};
    double h = bind.at("pelvis").y;
    double amplitude = 0;
    for (auto &[k,p] : pins)
    {
        auto b = bind.at(k);
        auto i = 4 * std::distance(bind.begin(), bind.find(k));
        for (double d : {p.x-b.x,p.y-b.y,p.z-b.z})
        {
            if (!std::isfinite(d))
                throw std::invalid_argument("invalid pin");
            amplitude = std::max(amplitude, std::abs(d)/h);
            x[i++] = std::clamp(3*d/h,-4.,4.);
        }
        x[i] = 1;
    }
    std::array<double,18> output{};
    if (predictor && amplitude > 0)
        output = predictor(x);
    else
    {
        const auto &net = weights();
        auto a = dense(x, net.w0, net.w1, true);
        auto b = dense(a, net.w2, net.w3, true);
        auto y = dense(b, net.w4, net.w5, false);
        if (y.size() != output.size())
            throw std::runtime_error("autopose output width");
        std::copy(y.begin(), y.end(), output.begin());
    }
    Channels pose;
    for (size_t j=0; j<output.size(); ++j)
    {
        S k = channels[j];
        auto axis = rig.axes().at(k);
        double value = output[j] * (k == "root.y" ? h/927.5 : 1.);
        pose[k] = std::clamp(value * std::min(1.,amplitude*14), axis.min, axis.max);
    }
    return pose;
}

MotionResult AutoPose::solve(const PosePins &pins, unsigned iterations, bool neural, bool interactive) const
{
    return solveLocked(pins, {}, iterations, neural, interactive);
}

MotionResult AutoPose::solveLocked(const PosePins &pins, const Channels &locked, unsigned iterations,
                                   bool neural, bool interactive) const
{
    MotionRequest r;
    r.automatic = AutoContact::off;
    r.iterations = iterations;
    r.previewShoulders = interactive;
    for (auto &[k, goal] : pins)
    {
        if (!bind.contains(k))
            throw std::invalid_argument("unknown control " + k);
        S frame = k.starts_with("elbow.") ? "shoulder" + k.substr(5) : k;
        r.targets.push_back({frame, bind.at(k), goal, k == "pelvis" ? 1.25 : 2.0});
    }
    auto allow = [&](S k, double weight, double seed = 0) {
        r.free_axes.push_back(k);
        r.stiffness[k] = weight;
        r.pose[k] = seed;
    };
    for (S a : {"x", "y", "z"})
        allow("root." + a, .135);
    for (S a : {"pitch", "roll", "yaw"})
    {
        allow("spine." + a, 1.25);
        allow("pelvis." + a, 2.4);
    }
    if (pins.contains("head"))
        allow("neck.pitch", .8);

    // Break the straight-leg singularity with a symmetric squat prior.
    double h = bind.at("pelvis").y;
    double drop = pins.contains("pelvis") ? h - pins.at("pelvis").y : 0;
    double bend = 57.29578 * std::acos(std::clamp(1 - drop / h, .5, 1.));
    for (S t : {".L", ".R"})
    {
        bool support = !pins.contains("ankle" + t);
        if (support)
            r.planted.push_back(t == ".L" ? Side::left : Side::right);
        double flex = bend;
        if (!support)
            flex = std::max(flex, 57.29578 * std::acos(std::clamp(
                1 - (pins.at("ankle" + t).y - bind.at("ankle" + t).y) / h, .5, 1.)));
        allow("hip" + t, .55, flex);
        allow("knee" + t, .45, 2 * flex);
        allow("abduct" + t, .75);
        allow("turn" + t, .95);
        allow("ankle" + t, .55, flex);
        allow("invert" + t, .7);
        if (pins.contains("wrist" + t) || pins.contains("elbow" + t))
        {
            allow("lift" + t, .32);
            allow("reach" + t, .36);
            allow("twist" + t, .54);
            allow("elbow" + t, .28);
        }
    }
    if (neural && !pins.empty())
    {
        auto prior = predict(pins);
        for (auto &[k, seed] : r.pose)
        {
            if (!prior.contains(k))
                continue;
            bool arm = k.starts_with("lift") || k.starts_with("elbow") ||
                       k.starts_with("reach") || k.starts_with("twist");
            bool leg = k.starts_with("hip") || k.starts_with("knee") || k.starts_with("ankle");
            if (leg && !pins.contains("ankle" + k.substr(k.size()-2)))
                continue;
            double mix = arm ? .9 : leg ? .75 : k == "root.y" ? .1 : .65;
            seed = std::lerp(seed, prior.at(k), mix);
        }
    }
    // Explicit rotations are hard constraints. Unlock support on a leg
    // rotated by hand, otherwise the IK solver would counteract the edit.
    for (const auto &[key, angle] : locked)
    {
        r.pose[key] = angle;
        std::erase(r.free_axes, key);
        r.stiffness.erase(key);
        auto axis = key.substr(0, key.find('.'));
        if (axis == "hip" || axis == "knee" || axis == "ankle" || axis == "abduct" ||
            axis == "turn" || axis == "invert")
            std::erase(r.planted, key.ends_with(".L") ? Side::left : Side::right);
    }
    if (!locked.empty() && pins.empty())
    {
        r.planted.clear();
        r.free_axes.clear();
        r.previewShoulders = interactive && iterations <= 8;
    }
    r.balance = !r.planted.empty();
    if (interactive && r.planted.size() == 1 && (pins.contains("ankle.L") || pins.contains("ankle.R")))
    {
        S key = pins.contains("ankle.L") ? "ankle.L" : "ankle.R";
        auto a = bind.at(key), b = pins.at(key);
        double travel = std::hypot(a.x-b.x,a.y-b.y,a.z-b.z);
        r.supportMarginMm = std::max(0.,.075*h-travel);
    }
    if (interactive && iterations > 8 && iterations <= 200 && !pins.empty())
    {
        // Reproduce the last preview deterministically, including on JSON reload.
        r.iterations = 6;
        r.pose = rig.solve(r).pose;
        r.previewShoulders = false;
        r.iterations = std::min(3u,iterations-6);
    }
    return rig.solve(r);
}
}
