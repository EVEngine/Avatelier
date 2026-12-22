#pragma once
#include "tensor/KernelGen.h"
#include <cstring>
#include <deque>
#include <shaderc/shaderc.hpp>
#include <vulkan/vulkan.hpp>

#include <iostream>
#include <map>
using namespace eve::tensor;
namespace km
{
struct Compute
{
    using Stage = vk::ShaderStageFlagBits;
    using DT = vk::DescriptorType;
    struct Buffer
    {
        vk::UniqueDeviceMemory memory;
        vk::UniqueBuffer handle;
        vk::DeviceSize bytes;
    };

    vk::PhysicalDevice gpu;

    vk::Device handle;
    vk::Device *device = &handle;
    vk::Queue queue;
    vk::UniqueDescriptorSetLayout layout;
    vk::UniquePipelineLayout pl;
    vk::UniqueDescriptorPool pool;
    vk::UniqueCommandPool commands;
    vk::CommandBuffer cmd;
    bool recorded = false;
    std::deque<Buffer> buffers;

    shaderc::Compiler compiler;
    std::map<std::string, vk::UniquePipeline> cache;
    Compute() = default;
    Compute(vk::PhysicalDevice physical, vk::Device logical, vk::Queue compute, unsigned family)
        : gpu(physical), handle(logical), queue(compute)
    {
        auto families = gpu.getQueueFamilyProperties();
        if (!queue || family >= families.size() || !(families[family].queueFlags & vk::QueueFlagBits::eCompute))
            throw std::runtime_error("EVEngine queue lacks Vulkan compute support");
        initialize(family);
    }
    void initialize(unsigned family)
    {
        commands = device->createCommandPoolUnique({{}, family});
        cmd = device->allocateCommandBuffers({*commands, vk::CommandBufferLevel::ePrimary, 1})[0];
        std::vector<vk::DescriptorSetLayoutBinding> bindings;
        for (uint32_t i = 0; i < 8; i++)
            bindings.emplace_back(i, DT::eStorageBuffer, 1, Stage::eCompute);
        layout = device->createDescriptorSetLayoutUnique({{}, bindings});
        vk::PushConstantRange range(Stage::eCompute, 0, 128);
        pl = device->createPipelineLayoutUnique({{}, 1, &*layout, 1, &range});
        vk::DescriptorPoolSize ps(DT::eStorageBuffer, 16384);
        pool = device->createDescriptorPoolUnique({{}, 2048, 1, &ps});
        cmd.begin(vk::CommandBufferBeginInfo{});
    }
    void transfer(Buffer *b, float *data, bool upload)
    {
        void *p = device->mapMemory(*b->memory, 0, b->bytes);
        if (upload)
            std::memcpy(p, data, b->bytes);
        else
            std::memcpy(data, p, b->bytes);
        device->unmapMemory(*b->memory);
    }
    Buffer *alloc(size_t n, bool readback)
    {
        if (!n || n > gpu.getProperties().limits.maxStorageBufferRange / sizeof(float))
            throw std::runtime_error("Kimodo buffer exceeds Vulkan storage limits");
        auto &b = buffers.emplace_back();
        b.bytes = n * sizeof(float);
        auto usage = vk::BufferUsageFlags(vk::BufferUsageFlagBits::eStorageBuffer);
        b.handle = device->createBufferUnique({{}, b.bytes, usage});
        auto req = device->getBufferMemoryRequirements(*b.handle);
        auto props = gpu.getMemoryProperties();
        using F = vk::MemoryPropertyFlagBits;
        auto flags = F::eHostVisible | F::eHostCoherent | (readback ? F::eHostCached : F::eDeviceLocal);
        uint32_t i = 0;
        for (; i < props.memoryTypeCount; i++)
            if ((req.memoryTypeBits & (1u << i)) && (props.memoryTypes[i].propertyFlags & flags) == flags)
                break;
        if (i == props.memoryTypeCount)
            throw std::runtime_error(readback ? "requires cached coherent readback memory"
                                              : "requires host-visible coherent VRAM");
        b.memory = device->allocateMemoryUnique({req.size, i});
        device->bindBufferMemory(*b.handle, *b.memory, 0);

        return &b;
    }
    void dispatch(const std::string &source, int *ids, int count, int x, int y)
    {
        auto &pipeline = cache[source];
        if (!pipeline)
        {
            shaderc::CompileOptions options;
            if (source.find("GL_EXT_shader_16bit_storage") != std::string::npos)
                options.SetTargetEnvironment(shaderc_target_env_vulkan,shaderc_env_version_vulkan_1_2);
            options.SetOptimizationLevel(shaderc_optimization_level_performance);
            auto code = compiler.CompileGlslToSpv(source, shaderc_compute_shader, "kimodo.comp", options);
            if (code.GetCompilationStatus() != shaderc_compilation_status_success)
                throw std::runtime_error(code.GetErrorMessage());
            auto module =
                device->createShaderModuleUnique({{}, size_t(code.cend() - code.cbegin()) * 4, code.cbegin()});
            vk::PipelineShaderStageCreateInfo stage({}, Stage::eCompute, *module, "main");
            pipeline = device->createComputePipelineUnique({}, {{}, stage, *pl}).value;
        }
        auto set = device->allocateDescriptorSets({*pool, 1, &*layout})[0];
        for (int i = 0; i < count; ++i)
        {
            auto &b = buffers.at(ids[i]);
            vk::DescriptorBufferInfo info(*b.handle, 0, b.bytes);
            vk::WriteDescriptorSet write(set, i, 0, 1, DT::eStorageBuffer, nullptr, &info);
            device->updateDescriptorSets(write, {});
        }
        cmd.bindPipeline(vk::PipelineBindPoint::eCompute, *pipeline);
        cmd.bindDescriptorSets(vk::PipelineBindPoint::eCompute, *pl, 0, set, {});
        cmd.dispatch(x, y, 1);
        vk::MemoryBarrier barrier(vk::AccessFlagBits::eShaderWrite,
                                  vk::AccessFlagBits::eShaderRead | vk::AccessFlagBits::eShaderWrite);
        cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader, vk::PipelineStageFlagBits::eComputeShader, {},
                            barrier, {}, {});
    }

    void matmul(int *ids, int rows, int k, int n)
    {
        Graph g;
        g.nodes().resize(3);
        auto shape = [&](int id, int r, int c) {
            auto &v = g.node(id);
            v.rank = 2;
            v.dims[0] = r;
            v.dims[1] = c;
            v.size = r * c;
        };
        shape(0, rows, k);
        shape(1, k, n);
        shape(2, rows, n);
        auto &mm = g.node(2);
        mm.type = OpType::MatMul;
        mm.in0 = 0;
        mm.in1 = 1;
        FusedGroup group;
        group.kind = GroupKind::MatMul;
        group.inputs = {0, 1};
        group.nodes = {2};
        group.outputNode = 2;
        KernelSpec spec;
        if (!generateMatMulVariant(g, group, true, spec))
            throw std::runtime_error("EVEngine matmul unsupported");

        dispatch(spec.pass2, ids, 3, spec.groupsX2, spec.groupsY2);
    }
};
} // namespace km
