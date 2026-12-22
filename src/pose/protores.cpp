#include "avatelier/pose/protores.hpp"
#include "tensor/OnnxModel.h"
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace avatelier
{
namespace
{
using namespace eve::tensor;
template<class T> T checked(eve::Result<T> result)
{
    if (!result.ok())
        throw std::runtime_error(result.status().describe());
    return std::move(result.value());
}

template<size_t N>
OnnxNamedTensor feed(const char *name, int rows, const std::array<float,N> &values)
{
    OnnxTensor t;
    t.shape = {rows, static_cast<int64_t>(N/rows)};
    t.bytes.resize(N*sizeof(float));
    std::memcpy(t.bytes.data(), values.data(), t.bytes.size());
    return {name, std::move(t)};
}
}

PosePredictor loadProtoRes(const std::filesystem::path &file)
{
    std::ifstream input(file, std::ios::binary | std::ios::ate);
    auto length = input.tellg();
    if (length <= 0 || length > 64*1024*1024)
        throw std::runtime_error("Missing or invalid ProtoRes model: " + file.string());
    std::vector<uint8_t> bytes(static_cast<size_t>(length));
    if (!input.seekg(0).read(reinterpret_cast<char *>(bytes.data()), bytes.size()))
        throw std::runtime_error("Incomplete ProtoRes model");
    std::shared_ptr<OnnxModel> model = checked(OnnxModel::load(bytes));
    return [model](const std::array<double,60> &x) {
        std::array<double,18> result{};
        std::array<float,270> pins{};
        std::array<float,15> weights{};
        int count = 0;
        for (int i=0; i<15; ++i)
        {
            if (!x[i*4+3])
                continue;
            for (int j=0; j<3; ++j)
                pins[18*i+j] = static_cast<float>(x[4*i+j]);
            pins[18*i+3+i] = 1;
            weights[i] = 1;
            ++count;
        }
        if (!count)
            return result;
        for (auto &w : weights)
            w /= count;
        std::array feeds{feed("pins",15,pins),feed("weights",1,weights)};
        auto outputs = checked(model->run(feeds, {}, {.requireFinite=true}));
        if (outputs.size()!=1 || outputs[0].name!="pose")
            throw std::runtime_error("Expected one ProtoRes pose output");
        const auto &t = outputs[0].tensor;
        if (t.element!=OnnxElement::Float32 || t.shape!=std::vector<int64_t>{1,18} ||
            t.bytes.size()!=18*sizeof(float))
            throw std::runtime_error("Expected FP32 pose[1,18]");
        std::array<float,18> raw;
        std::memcpy(raw.data(),t.bytes.data(),t.bytes.size());
        std::copy(raw.begin(),raw.end(),result.begin());
        return result;
    };
}
}
