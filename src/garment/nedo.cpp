#include "nedo_network.hpp"
namespace {
// Reduced static spring objective, positions in mm. No gravity or collision terms.
double energy(const Mesh &g, Vec &grad)
{
    grad.assign(g.positions_mm.size() * 3, 0);
    double e = 0;
    for (auto &s : g.springs)
    {
        if (s.kind != Mesh::Kind::Stretch)
            continue;
        auto delta = g.positions_mm[s.a];
        double l = 0;
        for (int c = 0; c < 3; c++)
        {
            delta[c] -= g.positions_mm[s.b][c];
            l += delta[c] * delta[c];
        }
        l = std::sqrt(l);
        if (l < 1e-10)
            throw std::runtime_error("collapsed spring");
        e += .5 * (l - s.length) * (l - s.length);
        for (int c = 0; c < 3; c++)
        {
            float v = float(delta[c] * (l - s.length) / l);
            if (!g.pinned[s.a])
                grad[3 * s.a + c] += v;
            if (!g.pinned[s.b])
                grad[3 * s.b + c] -= v;
        }
    }
    return e;
}
} // namespace
#ifdef AVATELIER_NEDO_VULKAN
#include "nedo_resident.hpp"
#include "nedo_vulkan.hpp"
#endif
int main(int argc, char **argv)
try
{
    if (argc == 3 && std::string_view(argv[2]) == "--check")
    {
        // PyTorch FP32 reference for two triangles sharing edge 1-2.
        Vec features(36), logs(3, std::log(1e-4f));
        for (int i = 0; i < 36; ++i)
            features[i] = i / 17.f - 1;
        auto d = Network(argv[1]).predict(features, {{1, 2}, {0, 2, 3}, {0, 1, 3}, {1, 2}}, logs);
        const float expected[] = {1.476752e-5f,  1.511095e-5f,  2.740975e-5f,  4.180380e-6f,
                                  3.933510e-6f,  1.312214e-5f,  -5.007384e-6f, -3.020956e-6f,
                                  -8.273248e-6f, -4.666148e-6f, 1.547524e-6f,  -9.582042e-6f};
        const float scales[] = {-10.127154f, -10.567043f, -10.075624f};
        float error = 0;
        for (int i = 0; i < 12; i++)
        {
            if (!(std::abs(d[i] - expected[i]) < 1e-9f && std::abs(logs[i % 3] - scales[i % 3]) < 1e-5f))
                throw std::runtime_error("PyTorch reference mismatch");
            error = std::max(error, std::abs(d[i] - expected[i]));
        }
        std::cout << "max absolute update error (m): " << error << '\n';
        return 0;
    }
    if (argc != 4
#ifdef AVATELIER_NEDO_VULKAN
        && !(argc == 10 && std::string_view(argv[4]) == "--resident") &&
        !(argc == 7 && (std::string_view(argv[4]) == "--benchmark" || std::string_view(argv[4]) == "--simulate"))
#endif
    )
        throw std::runtime_error("usage: avatelier_nedo weights.bin pattern.ava output [--benchmark|--simulate frames "
                                 "action] or --resident frames action steps iterations neural_stride");
    Network net(argv[1]);
    std::ifstream file(argv[2]);
    if (!file)
        throw std::runtime_error("cannot open pattern");
    std::ostringstream src;
    src << file.rdbuf();
    auto g = avatelier::compile_pattern(src.str());
    auto &x = g.positions_mm;
    GraphEdges edges(x.size());
    for (auto &f : g.faces)
        for (int a : f.vertices)
            for (int b : f.vertices)
                if (a != b)
                    edges[a].insert(b);
#ifdef AVATELIER_NEDO_VULKAN
    if (argc == 10)
        return runResident(net, g, edges, std::stoi(argv[5]), argv[3], argv[6], std::stoi(argv[7]), std::stoi(argv[8]),
                           std::stoi(argv[9]));
    if (argc == 7)
        return benchmark(net, g, edges, std::stoi(argv[5]), argv[3], argv[6],
                         std::string_view(argv[4]) == "--benchmark");
#endif
    Vec grad, prev(3 * x.size()), update(prev.size()), logs(3, std::log(1e-4f));
    double start = energy(g, grad), e = start;
    auto count = std::count(g.pinned.begin(), g.pinned.end(), false);
    if (!count)
        throw std::runtime_error("all pinned");
    int accepted = 0;
    for (int it = 0; it < 5; it++)
    {
        double sum = 0;
        for (double v : grad)
            sum += v * v;
        if (sum == 0)
            break;
        float rms = float(std::sqrt(sum / (3 * count)));
        Vec features(9 * x.size());
        auto clip = [](float v) { return 10 * std::tanh(v / 10); };
        for (size_t i = 0; i < grad.size(); i++)
        {
            size_t j = i / 3 * 9 + i % 3;
            features[j] = clip(grad[i] / rms);
            features[j + 3] = clip(prev[i] / rms);
            features[j + 6] = clip(update[i] / std::exp(logs[i % 3]));
        }
        Vec d = net.predict(features, edges, logs);
        auto old = x;
        prev = grad;
        bool improved = false;
        for (float factor = 1; factor >= 1.f / 128; factor *= .5f)
        {
            for (size_t i = 0; i < d.size(); i++)
            {
                if (!std::isfinite(d[i]))
                    throw std::runtime_error("nonfinite update");
                update[i] = g.pinned[i / 3] ? 0 : factor * d[i];
                x[i / 3][i % 3] = old[i / 3][i % 3] + 1000. * update[i];
            }
            double trial = energy(g, grad);
            if (trial < e)
            {
                e = trial;
                improved = true;
                accepted++;
                break;
            }
        }
        if (!improved)
        {
            x = old;
            break;
        }
    }
    std::cout << "vertices " << x.size() << " accepted " << accepted << " stretch_energy_mm2 " << start << " -> " << e
              << '\n';
    std::ofstream out(argv[3]);
    g.obj(out);
    out.close();
    if (!out)
        throw std::runtime_error("OBJ write failed");
    return 0;
}
catch (const std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}
