#pragma once
#include "tensor/KernelGen.h"
#include <cstring>
#include <deque>
#include <shaderc/shaderc.hpp>
#include <vulkan/vulkan.hpp>

namespace
{
struct VulkanNet
{
    static constexpr unsigned maxPasses = 96;
    using Stage = vk::ShaderStageFlagBits;
    using DT = vk::DescriptorType;
    struct Buffer
    {
        vk::UniqueDeviceMemory memory;
        vk::UniqueBuffer handle;
        vk::DeviceSize bytes;
    };
    vk::UniqueInstance instance;
    vk::PhysicalDevice gpu;
    vk::UniqueDevice ownedDevice;
    vk::Device handle;
    vk::Device *device = &handle;
    bool shared = false;
    vk::Queue queue;
    vk::UniqueDescriptorSetLayout layout;
    vk::UniquePipelineLayout pl;
    vk::UniqueDescriptorPool pool;
    vk::UniqueCommandPool commands;
    vk::CommandBuffer cmd;
    std::deque<Buffer> buffers;
    std::vector<vk::UniquePipeline> pipelines;
    struct Job
    {
        vk::Pipeline pipeline;
        vk::DescriptorSet set;
        int x, y;
    };
    std::vector<Job> jobs;
    void record(size_t id, int x = 0)
    {
        auto &j = jobs.at(id);
        cmd.bindPipeline(vk::PipelineBindPoint::eCompute, j.pipeline);
        cmd.bindDescriptorSets(vk::PipelineBindPoint::eCompute, *pl, 0, j.set, {});
        cmd.dispatch(x ? x : j.x, j.y, 1);
        vk::MemoryBarrier barrier(vk::AccessFlagBits::eShaderWrite,
                                  vk::AccessFlagBits::eShaderRead | vk::AccessFlagBits::eShaderWrite);
        cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader, vk::PipelineStageFlagBits::eComputeShader, {},
                            barrier, {}, {});
    }
    shaderc::Compiler compiler;
    const Network &net;
    Buffer *input, *directions, *pooled;
    int rows;

    void transfer(Buffer *b, float *data, bool upload)
    {
        void *p = device->mapMemory(*b->memory, 0, b->bytes);
        if (upload)
            std::memcpy(p, data, b->bytes);
        else
            std::memcpy(data, p, b->bytes);
        device->unmapMemory(*b->memory);
    }
    Buffer *alloc(size_t n, Vec values = {}, bool readback = false, bool vertex = false)
    {
        auto &b = buffers.emplace_back();
        b.bytes = n * sizeof(float);
        auto usage = vk::BufferUsageFlags(vk::BufferUsageFlagBits::eStorageBuffer);
        if (vertex)
            usage |= vk::BufferUsageFlagBits::eVertexBuffer;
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
        if (!values.empty())
        {
            if (values.size() != n)
                throw std::runtime_error("bad parameter size");
            transfer(&b, values.data(), true);
        }
        return &b;
    }
    void dispatch(std::string source, std::initializer_list<Buffer *> args, int x, int y = 1)
    {
        shaderc::CompileOptions options;
        options.SetOptimizationLevel(shaderc_optimization_level_performance);
        auto code = compiler.CompileGlslToSpv(source, shaderc_compute_shader, "nedo.comp", options);
        if (code.GetCompilationStatus() != shaderc_compilation_status_success)
            throw std::runtime_error(code.GetErrorMessage());
        auto module = device->createShaderModuleUnique({{}, size_t(code.cend() - code.cbegin()) * 4, code.cbegin()});
        vk::PipelineShaderStageCreateInfo stage({}, Stage::eCompute, *module, "main");
        pipelines.push_back(device->createComputePipelineUnique({}, {{}, stage, *pl}).value);
        if (jobs.size() >= maxPasses) throw std::runtime_error("NeDO descriptor pool exhausted");
        auto set = device->allocateDescriptorSets({*pool, 1, &*layout})[0];
        uint32_t binding = 0;
        for (auto b : args)
        {
            vk::DescriptorBufferInfo info(*b->handle, 0, b->bytes);
            vk::WriteDescriptorSet write(set, binding++, 0, 1, DT::eStorageBuffer, nullptr, &info);
            device->updateDescriptorSets(write, {});
        }
        jobs.push_back({*pipelines.back(), set, x, y});
        record(jobs.size() - 1);
    }
    void point(int n, std::initializer_list<Buffer *> args, std::string body)
    {
        std::string s = "#version 450\nlayout(local_size_x=128) in;\n";
        for (size_t i = 0; i < args.size(); i++)
            s += "layout(binding=" + std::to_string(i) + ") buffer B" + std::to_string(i) + "{float " + char('a' + i) +
                 "[];};\n";
        dispatch(s + "const uint N=" + std::to_string(rows) + "u; void main(){uint i=gl_GlobalInvocationID.x;if(i>=" +
                     std::to_string(n) + "u)return;" + body + "}",
                 args, (n + 127) / 128);
    }
    Buffer *dense(int layer, Buffer *in, std::string act = "", Buffer *residual = nullptr)
    {
        auto &w = net.params[layer * 2];
        auto &b = net.params[layer * 2 + 1];
        int n = int(b.size()), k = int(w.size()) / n;
        Vec t(w.size());
        for (int i = 0; i < k; i++)
            for (int j = 0; j < n; j++)
                t[i * n + j] = w[j * k + i];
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
        auto out = alloc(rows * n);
        dispatch(spec.pass2, {in, alloc(w.size(), std::move(t)), out}, spec.groupsX2, spec.groupsY2);
        auto bias = alloc(n, b);
        if (residual)
            point(rows * n, {out, bias, residual}, "a[i]+=b[i%96]+c[i];");
        else
            point(rows * n, {out, bias}, "float v=a[i]+b[i%" + std::to_string(n) + "u];" + act + "a[i]=v;");
        return out;
    }
    Buffer *norm(int layer, Buffer *x)
    {
        auto out = alloc(rows * 96);
        dispatch(R"(#version 450
            layout(local_size_x=32) in;
            layout(binding=0) readonly buffer X {float x[];};
            layout(binding=1) readonly buffer W {float w[];};
            layout(binding=2) readonly buffer B {float b[];};
            layout(binding=3) writeonly buffer Y {float y[];};
            shared float tmp[32];
            float mean96(vec3 v,uint lane){
                tmp[lane]=v.x+v.y+v.z;
                barrier();
                for(uint step=16;step>0;step>>=1){
                    if(lane<step)tmp[lane]+=tmp[lane+step];
                    barrier();
                }
                float r=tmp[0]/96.;
                barrier();
                return r;
            }
            void main(){
                uint i=gl_LocalInvocationID.x,j=gl_WorkGroupID.x*96+i;
                vec3 v=vec3(x[j],x[j+32],x[j+64]);
                v-=mean96(v,i);
                v*=inversesqrt(mean96(v*v,i)+1e-5);
                for(uint k=0;k<3;k++)y[j+32*k]=v[k]*w[i+32*k]+b[i+32*k];
            })",
                 {x, alloc(96, net.params[2 * layer]), alloc(96, net.params[2 * layer + 1]), out}, rows);
        return out;
    }
    VulkanNet(const Network &model, const GraphEdges &edges, const std::string &name, VkPhysicalDevice physical = {},
              VkDevice logical = {}, VkQueue graphics = {}, uint32_t family = 0)
        : net(model), rows(int(edges.size()))
    {
        if (rows <= 0 || rows > 65535)
            throw std::runtime_error("unsupported vertex count");
        shared = logical != VK_NULL_HANDLE;
        if (shared)
        {
            gpu = physical;
            handle = logical;
            queue = graphics;
            auto families = gpu.getQueueFamilyProperties();
            if (!queue || family >= families.size() || !(families[family].queueFlags & vk::QueueFlagBits::eCompute) ||
                std::string(gpu.getProperties().deviceName.data()).find(name) == std::string::npos)
                throw std::runtime_error("expected a compute-capable R9700 graphics queue");
            std::cout << "shared Vulkan queue " << family << " device " << gpu.getProperties().deviceName.data()
                      << std::endl;
        }
        else
        {
            instance = vk::createInstanceUnique(vk::InstanceCreateInfo{});
            for (auto p : instance->enumeratePhysicalDevices())
            {
                auto prop = p.getProperties();
                if (std::string(prop.deviceName.data()).find(name) != std::string::npos)
                {
                    gpu = p;
                    break;
                }
            }
            if (!gpu)
                throw std::runtime_error("requested Vulkan device unavailable");
            std::cout << "device " << gpu.getProperties().deviceName.data() << '\n';
            auto q = gpu.getQueueFamilyProperties();
            family = 0;
            while (family < q.size() && !(q[family].queueFlags & vk::QueueFlagBits::eCompute))
                family++;
            if (family == q.size())
                throw std::runtime_error("no compute queue");
            float priority = 1;
            vk::DeviceQueueCreateInfo qi({}, family, 1, &priority);
            ownedDevice = gpu.createDeviceUnique({{}, 1, &qi});
            handle = *ownedDevice;
            queue = device->getQueue(family, 0);
        }
        commands = device->createCommandPoolUnique({{}, family});
        cmd = device->allocateCommandBuffers({*commands, vk::CommandBufferLevel::ePrimary, 1})[0];
        std::vector<vk::DescriptorSetLayoutBinding> bindings;
        for (uint32_t i = 0; i < 8; i++)
            bindings.emplace_back(i, DT::eStorageBuffer, 1, Stage::eCompute);
        layout = device->createDescriptorSetLayoutUnique({{}, bindings});
        vk::PushConstantRange range(Stage::eCompute, 0, 128);
        pl = device->createPipelineLayoutUnique({{}, 1, &*layout, 1, &range});
        vk::DescriptorPoolSize ps(DT::eStorageBuffer, maxPasses * bindings.size());
        pool = device->createDescriptorPoolUnique({{}, maxPasses, 1, &ps});
        cmd.begin(vk::CommandBufferBeginInfo{});
        input = alloc(rows * 9);
        std::string silu = "v/=1.+exp(-v);";
        auto x = dense(1, dense(0, input, silu));
        auto h = norm(2, x);
        Vec idx, offset{0};
        for (auto &e : edges)
        {
            for (int j : e)
                idx.push_back(float(j));
            offset.push_back(float(idx.size()));
        }
        if (idx.empty() || idx.size() > 16777216)
            throw std::runtime_error("bad mesh graph");
        auto mean = alloc(rows * 96);
        point(rows * 96, {h, alloc(idx.size(), idx), alloc(offset.size(), offset), mean}, R"(
            uint j=i/96,lo=uint(c[j]),hi=uint(c[j+1]);float s=0;
            for(uint k=lo;k<hi;k++)s+=a[uint(b[k])*96+i%96];d[i]=s/max(1.,float(hi-lo));
        )");
        x = dense(3, mean, "", x);
        auto z = dense(5, norm(4, x), R"(
            float r=abs(v)*0.70710678118,t=1./(1.+0.3275911*r);
            float p=(((((1.061405429*t-1.453152027)*t)+1.421413741)*t-0.284496736)*t+0.254829592)*t;
            v*=0.5*(1.+sign(v)*(1.-p*exp(-r*r)));
        )");
        h = norm(7, dense(6, z, "", x));
        directions = dense(9, dense(8, h, silu));
        pooled = alloc(96);
        point(96, {h, pooled}, "float s=0;for(uint k=0;k<N;k++)s+=a[k*96+i];b[i]=s/float(N);");
        cmd.end();
    }
    Vec predict(Vec &features, Vec &logs)
    {
        if (features.size() != size_t(rows) * 9)
            throw std::runtime_error("bad input shape");
        transfer(input, features.data(), true);
        vk::SubmitInfo submit;
        submit.setCommandBuffers(cmd);
        queue.submit(submit);
        queue.waitIdle();
        Vec d(rows * 3), p(96);
        transfer(directions, d.data(), false);
        transfer(pooled, p.data(), false);
        auto scale = net.linear(11, Network::silu(net.linear(10, p)));
        for (int i = 0; i < 3; i++)
            logs[i] = std::max(-20.f, logs[i] + 2 * std::tanh(scale[i] / 2) - 1);
        for (size_t i = 0; i < d.size(); i++)
            d[i] = std::tanh(d[i]) * std::exp(logs[i % 3]);
        return d;
    }
};
} // namespace
