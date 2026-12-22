#include "avatelier/pose/smpl_vulkan.hpp"
#include "tensor/OnnxCompute.h"
#include "tensor/OnnxModel.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <numbers>
#include <stdexcept>

std::unique_ptr<eve::tensor::OnnxCompute> makeCompute();

namespace avatelier
{
namespace
{
using namespace eve::tensor;
using V = std::array<double, 3>;
using M = std::array<V, 3>;
constexpr double degrees = 180 / std::numbers::pi;

double dot(V a, V b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
V unit(V a)
{
    double n = std::sqrt(dot(a, a));
    if (!(n > 1e-8) || !std::isfinite(n))
        throw std::runtime_error("Degenerate SMPL rotation");
    for (auto &v : a)
        v /= n;
    return a;
}
V rotate(const M &m, V v)
{
    return {dot(m[0], v), dot(m[1], v), dot(m[2], v)};
}
M compose(const M &a, const M &b)
{
    M r{};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                r[i][j] += a[i][k] * b[k][j];
    return r;
}
M rotation(const float *x)
{
    // PyTorch3D stores the first two rows, not columns.
    V a = unit({x[0], x[1], x[2]}), b{x[3], x[4], x[5]};
    double d = dot(a, b);
    for (int i = 0; i < 3; i++)
        b[i] -= a[i] * d;
    b = unit(b);
    return {a, b, V{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}};
}
double angle(V a, V b)
{
    return degrees * std::acos(std::clamp(dot(a, b), -1., 1.));
}

struct Inference
{
    std::unique_ptr<OnnxModel> graph;
    std::unique_ptr<OnnxCompute> device;
    std::array<float, 144> run(const std::array<float, 18> &pins)
    {
        OnnxNamedTensor input{"pins", {OnnxElement::Float32, {6, 3}, std::vector<uint8_t>(sizeof(pins))}};
        std::memcpy(input.tensor.bytes.data(), pins.data(), sizeof(pins));
        auto output = graph->runGpu({&input, 1}, *device);
        if (!output.ok())
            throw std::runtime_error(output.status().describe());
        const auto &values = output.value().outputs;
        if (values.size() != 1 || values.front().tensor.shape != std::vector<int64_t>{1, 144} ||
            values.front().tensor.element != OnnxElement::Float32 || values.front().tensor.bytes.size() != 576)
            throw std::runtime_error("Expected SMPL local rotations [1,144]");
        std::array<float, 144> result;
        std::memcpy(result.data(), values.front().tensor.bytes.data(), sizeof(result));
        return result;
    }
};
} // namespace

PosePredictor loadSmplVulkan(const std::filesystem::path &path, const PosePins &bind)
{
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    auto size = file.tellg();
    if (size <= 0 || size > 256 * 1024 * 1024)
        throw std::runtime_error("Missing or invalid SMPL-IK graph");
    std::vector<uint8_t> bytes(static_cast<size_t>(size));
    if (!file.seekg(0).read(reinterpret_cast<char *>(bytes.data()), size))
        throw std::runtime_error("Incomplete SMPL-IK graph");
    auto graph = OnnxModel::load(bytes);
    if (!graph.ok())
        throw std::runtime_error(graph.status().describe());
    auto net = std::make_shared<Inference>();
    net->graph = std::move(graph.value());
    net->device = makeCompute();
    if (bind.size() != 15)
        throw std::invalid_argument("Expected 15 AutoPose controls");
    const double height = bind.at("pelvis").y;
    std::array<size_t, 6> index{};
    std::array<float, 18> neutral{};
    size_t n = 0;
    for (auto name : {"pelvis", "head", "ankle.L", "ankle.R", "wrist.L", "wrist.R"})
    {
        const auto &p = bind.at(name);
        index[n] = 4 * std::distance(bind.begin(), bind.find(name));
        // Normalize body size, then convert Y-up millimetres to Z-up metres.
        // The graph uses foot joints 10/11. Approximate them from the ankle.
        bool foot = n == 2 || n == 3;
        neutral[n * 3] = float(.9275 * p.x / height);
        neutral[n * 3 + 1] = float(-.9275 * p.z / height - (foot ? .12 : 0));
        neutral[n * 3 + 2] = float(.9275 * p.y / height - (foot ? .071 : 0));
        ++n;
    }
    net->run(neutral); // Compile pipelines and upload weights before dragging.
    return [net, index, neutral, bind](const std::array<double, 60> &x) {
        auto pins = neutral;
        for (size_t i = 0; i < 6; i++)
        {
            size_t k = index[i];
            if (!x[k + 3])
                continue;
            pins[i * 3] += float(x[k] * .9275 / 3);
            pins[i * 3 + 1] -= float(x[k + 2] * .9275 / 3);
            pins[i * 3 + 2] += float(x[k + 1] * .9275 / 3);
        }
        auto raw = net->run(pins);
        auto local = [&](int i) { return rotation(raw.data() + 6 * i); };
        // SMPL local axes are Y-up in the rest pose. Remove global root
        // orientation and let the native support constraints place the pelvis.
        auto spine = compose(compose(local(3), local(6)), local(9));
        std::array<double, 18> q{};
        q[0] = 1000 * (pins[2] - neutral[2]);
        q[1] = degrees * std::asin(std::clamp(-spine[1][2], -1., 1.));
        q[2] = degrees * std::atan2(spine[1][0], spine[1][1]);
        q[3] = degrees * std::atan2(spine[0][2], spine[2][2]);
        for (int i = 0; i < 2; i++)
        {
            int k = 4 + 7 * i;
            double sign = i ? -1. : 1.;
            std::string side = i ? ".R" : ".L";
            auto s = bind.at("shoulder" + side), e = bind.at("elbow" + side);
            double rest = std::atan2(sign * (e.x - s.x), s.y - e.y);
            M upper = compose(local(13 + i), local(16 + i));
            V arm = rotate(upper, {sign, 0, 0});
            V fore = rotate(compose(upper, local(18 + i)), {sign, 0, 0});
            double az = std::atan2(sign * arm[0], -arm[1]);
            q[k] = degrees * (az - rest);
            q[k + 1] = degrees * std::asin(std::clamp(arm[2], -1., 1.));
            // Signed bend plane about the humerus relative to forward.
            V tangent{sign * std::cos(az), std::sin(az), 0};
            V forward = unit({-arm[2] * sign * std::sin(az), arm[2] * std::cos(az), std::hypot(arm[0], arm[1])});
            q[k + 3] = angle(arm, fore);
            q[k + 2] = -degrees * std::atan2(dot(fore, tangent), dot(fore, forward)) * std::min(1., q[k + 3] / 25);
            auto thigh = local(1 + i);
            auto shin = compose(thigh, local(4 + i));
            V leg = rotate(thigh, {0, -1, 0});
            q[k + 4] = degrees * std::atan2(leg[2], -leg[1]);
            q[k + 5] = angle(leg, rotate(shin, {0, -1, 0}));
            auto foot = rotate(local(7 + i), {0, 0, 1});
            q[k + 6] = degrees * std::atan2(foot[1], foot[2]);
        }
        return q;
    };
}
} // namespace avatelier
