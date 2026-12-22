#pragma once
#include "avatelier/garment/garment.hpp"
#include "tensor/CpuKernels.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>

namespace
{
using namespace eve::tensor;
using Vec = std::vector<float>;
using Mesh = avatelier::Garment;
using GraphEdges = std::vector<std::set<int>>;
constexpr int width = 96;

struct Network
{
    Vec params[24];
    explicit Network(const char *path)
    {
        std::ifstream in(path, std::ios::binary);
        char tag[8];
        if (!in.read(tag, 8) || std::string_view(tag, 8) != "NEDO1205")
            throw std::runtime_error("bad weight header");
        int dims[] = {9, 96, 1, 96, 1, 96, 384, 1, 96, 96, 96, 96};
        int outs[] = {96, 96, 96, 96, 96, 384, 96, 96, 96, 3, 96, 3};
        for (int i = 0; i < 24; i++)
        {
            auto &p = params[i];
            p.resize(outs[i / 2] * (i % 2 ? 1 : dims[i / 2]));
            if (!in.read(reinterpret_cast<char *>(p.data()), p.size() * sizeof(float)) ||
                !std::all_of(p.begin(), p.end(), [](float x) { return std::isfinite(x); }))
                throw std::runtime_error("invalid weights");
        }
        if (in.peek() != EOF)
            throw std::runtime_error("unexpected weights");
    }
    Vec linear(int layer, const Vec &x) const
    {
        auto &w = params[2 * layer], &b = params[2 * layer + 1];
        int n = int(b.size()), k = int(w.size() / n), m = int(x.size() / k);
        Tensor a(m, k), t(k, n);
        std::copy(x.begin(), x.end(), a.data());
        for (int i = 0; i < k; i++)
            for (int j = 0; j < n; j++)
                t.data()[i * n + j] = w[j * k + i];
        std::unique_ptr<Tensor> out(a.matmul(&t));
        Vec y(m * n);
        for (int i = 0; i < m * n; i++)
            y[i] = out->data()[i] + b[i % n];
        return y;
    }
    Vec norm(int layer, const Vec &x) const
    {
        Vec y(x.size());
        kernels::layernorm(x.data(), int(x.size() / width), width, params[layer * 2].data(),
                           params[layer * 2 + 1].data(), 1e-5f, y.data());
        return y;
    }
    static Vec silu(Vec x)
    {
        kernels::unaryOp(OpType::Silu, x.data(), int(x.size()), x.data(), 0, 0);
        return x;
    }
    Vec predict(const Vec &features, const GraphEdges &edges, Vec &logScale) const
    {
        Vec x = linear(1, silu(linear(0, features)));
        Vec h = norm(2, x), mean(h.size());
        for (size_t i = 0; i < edges.size(); i++)
            for (int j : edges[i])
                for (int c = 0; c < width; c++)
                    mean[i * width + c] += h[j * width + c] / float(edges[i].size());
        Vec proj = linear(3, mean);
        for (size_t i = 0; i < x.size(); i++)
            x[i] += proj[i];
        Vec z = linear(5, norm(4, x));
        // The checkpoint uses exact GELU, whereas the engine defaults to tanh GELU.
        for (float &v : z)
            v *= .5f * (1 + std::erf(v / std::sqrt(2.f)));
        Vec residual = linear(6, z);
        for (size_t i = 0; i < x.size(); i++)
            x[i] += residual[i];
        h = norm(7, x);
        Vec pooled(width);
        for (size_t i = 0; i < h.size(); i++)
            pooled[i % width] += h[i] / float(edges.size());
        Vec d = linear(9, silu(linear(8, h))), scale = linear(11, silu(linear(10, pooled)));
        for (int i = 0; i < 3; i++)
            logScale[i] = std::max(-20.f, logScale[i] + 2 * std::tanh(scale[i] / 2) - 1);
        for (size_t i = 0; i < d.size(); i++)
            d[i] = std::tanh(d[i]) * std::exp(logScale[i % 3]);
        return d;
    }
};

} // namespace
