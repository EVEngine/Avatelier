#pragma once
#include "nedo_vulkan.hpp"
#include <chrono>
#include <cstdlib>
#include <iomanip>
namespace
{
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point t)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
int benchmark(const Network &net, const Mesh &initial, const GraphEdges &edges, int frames, const char *path,
              const std::string &action, bool compare)
{
    using namespace avatelier;
    if (frames < 1 || frames > 240)
        throw std::invalid_argument("benchmark frames: 1..240");
    auto start = Clock::now();
    const char *device = std::getenv("AVATELIER_VK_DEVICE");
    VulkanNet gpu(net, edges, device && *device ? device : "R9700");
    Vec features(edges.size() * 9), logs(3, std::log(1e-4f)), refLogs = logs;
    for (size_t i = 0; i < features.size(); i++)
        features[i] = float(std::sin(.31 * i));
    auto result = gpu.predict(features, logs);
    std::cout << "setup_ms " << elapsed(start) << " vertices " << edges.size() << std::endl;
    if (compare)
    {
        start = Clock::now();
        Vec ref;
        for (int i = 0; i < 5; i++)
        {
            refLogs.assign(3, std::log(1e-4f));
            ref = net.predict(features, edges, refLogs);
        }
        auto cpuMs = elapsed(start) / 5;
        double err = 0;
        for (size_t i = 0; i < ref.size(); i++)
        {
            double delta = std::abs(result[i] - ref[i]);
            if (!(delta < 1.e-8))
                throw std::runtime_error("Vulkan output mismatch");
            err = std::max(err, delta);
        }
        start = Clock::now();
        for (int i = 0; i < 30; i++)
        {
            logs.assign(3, std::log(1e-4f));
            gpu.predict(features, logs);
        }
        std::cout << "cpu_ms " << cpuMs << " gpu_ms " << elapsed(start) / 30 << " max_error_m " << err << std::endl;
    }
    std::vector<std::vector<Mesh::Point>> reference;
    for (int iterations : {18, 9})
        for (bool neural : {false, true})
        {
            if (!compare && (!neural || iterations != 18))
                continue;
            Mesh g = initial;
            std::vector<std::vector<Mesh::Point>> trajectory;
            trajectory.reserve(frames);
            SimulationOptions opt;
            if (action == "walk")
                opt.action = Action::Walk;
            else if (action == "squat")
                opt.action = Action::Squat;
            else if (action == "spin")
                opt.action = Action::Spin;
            else if (action == "fast-spin")
                opt.action = Action::FastSpin;
            else if (action == "layers")
                opt.action = Action::Still;
            else
                throw std::invalid_argument("choose walk, squat, spin, fast-spin or layers");
            opt.iterations = iterations;
            opt.measure_contacts = true;
            double gpuMs = 0, peak = 0, minGap = 1e9, sq = 0, maxDiff = 0;
            size_t calls = 0, inside = 0;
            if (neural)
                opt.neural_step = [&](Vec &f) {
                    auto t = Clock::now();
                    Vec scales(3, std::log(1e-4f));
                    Vec d = gpu.predict(f, scales);
                    gpuMs += elapsed(t);
                    calls++;
                    return d;
                };
            auto sink = [&](const Motion &m, const Mesh &mesh) {
                if (!m.frame)
                    return;
                trajectory.push_back(mesh.positions_mm);
                if (iterations == 18 && !neural)
                    reference.push_back(mesh.positions_mm);
                peak = std::max(peak, m.peak_strain);
                minGap = std::min(minGap, m.min_body_distance_mm);
                inside += m.inside_vertices;
                if (!compare)
                    return;
                auto &base = reference.at(m.frame - 1);
                for (size_t i = 0; i < base.size(); i++)
                {
                    double r = 0;
                    for (int k = 0; k < 3; k++)
                    {
                        double d = base[i][k] - mesh.positions_mm[i][k];
                        r += d * d;
                    }
                    sq += r;
                    maxDiff = std::max(maxDiff, std::sqrt(r));
                }
            };
            start = Clock::now();
            auto m = simulate(g, {}, frames, 0, sink, opt);
            double ms = elapsed(start);
            std::cout << "action " << action << " frames " << frames << " iterations " << iterations << " neural "
                      << neural << " ms_frame " << ms / frames << " fps " << frames * 1000 / ms << " gpu_ms_frame "
                      << gpuMs / frames << " calls " << calls << " accepted " << m.neural_accepted
                      << " contact_projections " << m.contact_projections << " peak_strain " << peak;
            if (g.clearance_mm >= 0)
                std::cout << " inside " << inside << " min_gap_mm " << minGap;
            if (compare)
                std::cout << " rms_mm " << std::sqrt(sq / (frames * edges.size())) << " max_mm " << maxDiff;
            std::cout << std::endl;
            if (neural && !m.neural_accepted)
                throw std::runtime_error("no neural step accepted");
            if (action == "layers")
            {
                if (g.positions_mm.size() != 50 || !m.contact_projections)
                    throw std::runtime_error("expected the two-panel contact fixture");
                double gap = g.positions_mm[37][2] - g.positions_mm[12][2];
                std::cout << "layer_center_gap_mm " << gap << std::endl;
                if (!(gap > 3))
                    throw std::runtime_error("layer separation failed");
            }
            auto stem = std::string(path) + (neural ? "-nedo" : "-xpbd") + std::to_string(iterations);
            std::ofstream binary(stem + ".f32", std::ios::binary);
            for (auto &frame : trajectory)
                for (auto &p : frame)
                {
                    float xyz[3] = {float(p[0]), float(p[1]), float(p[2])};
                    binary.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
                }
            binary.close();
            if (!binary)
                throw std::runtime_error("trajectory write failed");
            std::ofstream out(stem + ".obj");
            g.obj(out);
            out.close();
            if (!out)
                throw std::runtime_error("OBJ write failed");
        }
    return 0;
}
} // namespace
