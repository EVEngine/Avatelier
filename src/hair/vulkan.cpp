#include "weight_index.hpp"
#include "tensor/OnnxCompute.h"
#include "tile.hpp"
#include "pipeline_store.hpp"
#include <shaderc/shaderc.hpp>
#include <vulkan/vulkan.hpp>
#include <array>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <stdexcept>

using namespace eve::tensor;
namespace
{
// Batched adapter for the EVEngine-generated GLSL kernels, without a game window.
class Headless final : public OnnxCompute
{
    using Bytes = std::vector<uint8_t>;
    using Storage = vk::DescriptorType;
    static constexpr uint32_t slots = 8;
    struct Buffer
    {
        vk::UniqueDeviceMemory memory;
        vk::UniqueBuffer buffer;
        size_t capacity = 0;
        size_t used = 0;
        uint8_t *mapped = nullptr;
        uint64_t lastUse = 0;
    };
    vk::UniqueInstance instance;
    vk::PhysicalDevice gpu;
    vk::UniqueDevice device;
    vk::Queue queue;
    vk::UniqueDescriptorSetLayout layout;
    vk::UniquePipelineLayout pipelineLayout;
    vk::UniqueDescriptorPool pool;
    vk::PhysicalDeviceLimits limits;
    vk::UniqueCommandPool commands;
    vk::PhysicalDeviceMemoryProperties props;
    hairdeck::PipelineStore store;
    std::unique_ptr<shaderc::Compiler> compiler;
    using Clock = std::chrono::steady_clock;
    std::chrono::duration<double, std::milli> allocationTime{}, copyTime{};
    size_t weightBytes = 0;
    std::chrono::duration<double, std::milli> compileTime{}, pipelineTime{};
    std::map<std::string, vk::UniquePipeline> pipelines;

    void reserve(Buffer &b, size_t bytes, bool readback = false, bool local = false)
    {
        if (!bytes || bytes > limits.maxStorageBufferRange)
            throw std::runtime_error("Invalid storage buffer size");
        if (b.capacity >= bytes)
            return;
        auto buffer = device->createBufferUnique({{},
                                                  bytes,
                                                  vk::BufferUsageFlagBits::eStorageBuffer |
                                                      vk::BufferUsageFlagBits::eTransferSrc |
                                                      vk::BufferUsageFlagBits::eTransferDst});
        auto req = device->getBufferMemoryRequirements(*buffer);

        using F = vk::MemoryPropertyFlagBits;
        auto flags = local ? vk::MemoryPropertyFlags{} : F::eHostVisible | F::eHostCoherent;
        for (auto preferred : {readback ? F::eHostCached : F::eDeviceLocal, F::eHostVisible})
            for (uint32_t i = 0; i < props.memoryTypeCount; ++i)
            {
                if (!(req.memoryTypeBits & (1u << i)) ||
                    (props.memoryTypes[i].propertyFlags & (flags | preferred)) != (flags | preferred))
                    continue;
                auto mem = device->allocateMemoryUnique({req.size, i});
                device->bindBufferMemory(*buffer, *mem, 0);
                b.buffer = std::move(buffer);
                b.memory = std::move(mem);
                b.capacity = bytes;
                return;
            }
        throw std::runtime_error("Missing coherent Vulkan memory");
    }

    const bool tilesEnabled = !std::getenv("AVATELIER_HAIRDECK_NO_TILES");
    unsigned tiled = 0;
    vk::Pipeline pipeline(const std::string &source, const hairdeck::Tile *tile)
    {
        auto it = pipelines.find(source);
        if (it != pipelines.end())
        {
            ++stats.shaderCacheHits;
            return *it->second;
        }
        const auto &glsl = tile ? tile->shader() : source;
        std::vector<uint32_t> compiled;
        auto words = store.find(glsl);
        const bool miss = !words;
        auto start = Clock::now();
        if (miss)
        {
            ++stats.shaderCompilations;
            if (!compiler)
                compiler = std::make_unique<shaderc::Compiler>();
            auto code = compiler->CompileGlslToSpv(glsl, shaderc_compute_shader, "hairdeck.comp");
            if (code.GetCompilationStatus() != shaderc_compilation_status_success)
                throw std::runtime_error(code.GetErrorMessage());
            compiled.assign(code.cbegin(), code.cend());
            words = &compiled;
            compileTime += Clock::now() - start;
        }
        start = Clock::now();
        auto shader = device->createShaderModuleUnique({{}, words->size() * 4, words->data()});
        vk::PipelineShaderStageCreateInfo stage({}, vk::ShaderStageFlagBits::eCompute, *shader, "main");
        auto p = device->createComputePipelineUnique(store.handle(), {{}, stage, *pipelineLayout}).value;
        pipelineTime += Clock::now() - start;
        if (miss)
            store.remember(glsl, std::move(compiled));
        return *pipelines.emplace(source, std::move(p)).first->second;
    }

  public:
    ~Headless() override
    {
        store.finish(*device);
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
            std::cerr << "shader_ms=" << compileTime.count() << " pipeline_ms=" << pipelineTime.count()
                      << " pipelines=" << pipelines.size() << '\n';
    }
    explicit Headless(bool fastStart)
    {
        const auto start = Clock::now();
        vk::ApplicationInfo app("HairDeck", 1, "EVEngine", 1, VK_API_VERSION_1_1);
        instance = vk::createInstanceUnique({{}, &app});
        const auto instanceReady = Clock::now();
        uint32_t family = 0;
        for (auto d : instance->enumeratePhysicalDevices())
        {
            auto props = d.getQueueFamilyProperties();
            for (uint32_t i = 0; i < props.size(); ++i)
            {
                if (!(props[i].queueFlags & vk::QueueFlagBits::eCompute))
                    continue;
                if (!gpu || d.getProperties().deviceType == vk::PhysicalDeviceType::eDiscreteGpu)
                {
                    gpu = d;
                    family = i;
                }
                break;
            }
        }
        if (!gpu)
            throw std::runtime_error("No Vulkan compute queue");
        std::cerr << gpu.getProperties().deviceName.data() << std::endl;
        limits = gpu.getProperties().limits;
        if (fastStart && gpu.getProperties().vendorID == 0x1002)
            pageSize = 64u << 20;
        props = gpu.getMemoryProperties();
        float priority = 1;
        vk::DeviceQueueCreateInfo q({}, family, 1, &priority);
        const auto selected = Clock::now();
        device = gpu.createDeviceUnique({{}, 1, &q});
        const auto deviceReady = Clock::now();
        store.open(*device, gpu.getProperties());
        queue = device->getQueue(family, 0);
        std::array<vk::DescriptorSetLayoutBinding, slots> bindings;
        for (uint32_t i = 0; i < slots; ++i)
            bindings[i] = vk::DescriptorSetLayoutBinding(i, Storage::eStorageBuffer, 1,
                                                         vk::ShaderStageFlagBits::eCompute);
        layout = device->createDescriptorSetLayoutUnique({{}, bindings});
        pipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*layout});
        vk::DescriptorPoolSize size(Storage::eStorageBuffer, slots * cacheSize);
        pool = device->createDescriptorPoolUnique({{}, cacheSize, 1, &size});

        commands =
            device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer, family});
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
        {
            using Ms = std::chrono::duration<double, std::milli>;
            std::cerr << "instance_ms=" << Ms(instanceReady - start).count()
                      << " select_ms=" << Ms(selected - instanceReady).count()
                      << " device_ms=" << Ms(deviceReady - selected).count()
                      << " init_ms=" << Ms(Clock::now() - start).count() << '\n';
        }
    }

  private:
    using Ptr = std::shared_ptr<Buffer>;
    struct Activation final : OnnxDeviceStorage
    {
        Headless *owner;
        uint64_t generation;
        Ptr storage;
        size_t bytes;
        eve::Result<Bytes> readback() const override
        {
            if (!owner->running || generation != owner->generation)
                return eve::Result<Bytes>::failure(eve::Diagnostic::error(
                    eve::DiagnosticCode::InvalidArgument, "Expired HairDeck activation"));
            return eve::Result<Bytes>::success(owner->download(*storage, bytes));
        }
    };
    struct Weight
    {
        std::weak_ptr<const void> source;
        Ptr storage;
        size_t offset;
    };
    std::map<const void *, Weight> weights;
    std::vector<Ptr> pages, stagingPages;
    size_t pageSize = 16u << 20;
    struct Copy
    {
        vk::Buffer from, to;
        vk::BufferCopy region;
    };
    std::vector<Copy> transfers;

    // Weight slices are immutable for the lifetime of the ONNX initializer.
    // Host staging space can be recycled as soon as the current submission completes.
    Ptr slice(std::vector<Ptr> &arena, size_t bytes, size_t &offset, bool host)
    {
        size_t alignment = host ? 4 : std::max<size_t>(4, limits.minStorageBufferOffsetAlignment);
        for (auto &p : arena)
        {
            offset = (p->used + alignment - 1) & ~(alignment - 1);
            if (offset + bytes <= p->capacity)
            {
                p->used = offset + bytes;
                return p;
            }
        }
        auto p = std::make_shared<Buffer>();
        reserve(*p, std::max(bytes, pageSize), host, !host);
        if (host)
            p->mapped = static_cast<uint8_t *>(device->mapMemory(*p->memory, 0, p->capacity));
        p->used = bytes;
        offset = 0;
        ++stats.bufferAllocations;
        arena.push_back(p);
        return p;
    }
    std::multimap<size_t, Ptr> buffers;
    // A fixed graph usually binds the same buffers at each dispatch ordinal.
    // Validate the complete binding list even on a cache hit candidate.
    struct Binding
    {
        vk::DescriptorSet set;
        uint64_t version = 0;
        std::array<vk::DescriptorBufferInfo, slots> infos{};
    };
    static constexpr uint32_t cacheSize = 1536;
    std::vector<Binding> bindings;
    uint32_t ordinal = 0, bindingHits = 0;
    uint64_t serial = 1;
    Buffer staging;
    static constexpr uint32_t batch = 128;

    uint64_t generation = 0;
    bool running = false;
    OnnxTransferStats stats;

    // A GPU write can reuse a dead graph value within the batch after the
    // compute barrier. Host writes must wait for the entire submission.
    Ptr acquire(size_t size, bool hostWrite = false)
    {
        for (auto it = buffers.lower_bound(size); it != buffers.end() && it->first <= size * 2; ++it)
        {
            if (it->second.use_count() == 1 && (!hostWrite || it->second->lastUse != serial))
            {
                ++stats.bufferReuses;
                return it->second;
            }
        }
        auto b = std::make_shared<Buffer>();
        reserve(*b, size);
        ++stats.bufferAllocations;
        buffers.emplace(size, b);
        return b;
    }

    Ptr upload(const OnnxBuffer &input, size_t &offset)
    {
        auto mapped = input.persistent && input.device
                          ? dynamic_cast<const hairdeck::MappedWeight *>(input.device.get())
                          : nullptr;
        if (input.device && !mapped)
        {
            auto *a = dynamic_cast<const Activation *>(input.device.get());
            if (!a || a->owner != this || a->generation != generation || a->bytes != input.size)
                throw std::runtime_error("Invalid HairDeck device input");
            return a->storage;
        }
        if (mapped ? (!input.persistent || mapped->bytes.size() != input.size)
                   : (!input.host || input.host->size() != input.size))
            throw std::runtime_error("Invalid HairDeck host input");
        if (input.persistent)
        {
            std::shared_ptr<const void> identity = input.host;
            if (mapped)
                identity = input.device;
            auto it = weights.find(identity.get());
            if (it != weights.end() && it->second.source.lock() == identity)
            {
                offset = it->second.offset;
                return it->second.storage;
            }
            auto start = Clock::now();
            auto b = slice(pages, input.size, offset, false);
            size_t from = offset;
            auto src = slice(stagingPages, input.size, from, true);
            auto allocated = Clock::now();
            std::memcpy(src->mapped + from, mapped ? mapped->bytes.data() : input.host->data(), input.size);
            transfers.push_back({*src->buffer, *b->buffer, vk::BufferCopy(from, offset, input.size)});
            allocationTime += allocated - start;
            copyTime += Clock::now() - allocated;
            weightBytes += input.size;
            ++stats.uploads;
            stats.uploadedBytes += input.size;
            weights[identity.get()] = {identity, b, offset};
            return b;
        }
        auto b = acquire(input.size, true);
        std::memcpy(device->mapMemory(*b->memory, 0, input.size), input.host->data(), input.size);
        device->unmapMemory(*b->memory);
        ++stats.uploads;
        stats.uploadedBytes += input.size;
        return b;
    }

    struct Dispatch
    {
        vk::Pipeline pipeline;
        vk::DescriptorSet set;
        uint64_t revision;
        uint32_t x, y, z;
        bool operator==(const Dispatch &) const = default;
    };
    struct Recording
    {
        vk::CommandBuffer cmd;
        std::vector<Dispatch> jobs;
        vk::Buffer readback;
        size_t bytes = 0;
    };
    // One bounded recording per graph segment. Contents of mapped buffers can
    // change between runs, but descriptor changes invalidate recorded commands.
    std::vector<Dispatch> jobs;
    std::array<Recording, 32> recordings{};
    size_t replays = 0;
    uint64_t revision = 0;
    bool allowReplay = !std::getenv("AVATELIER_HAIRDECK_NO_REPLAY");
    void submit(vk::Buffer src = {}, size_t bytes = 0)
    {
        auto &rec = recordings[stats.submissions % recordings.size()];
        if (!rec.cmd)
            rec.cmd = device->allocateCommandBuffers({*commands, vk::CommandBufferLevel::ePrimary, 1})[0];
        auto cmd = rec.cmd;
        if (allowReplay && transfers.empty() && rec.jobs == jobs && rec.readback == src && rec.bytes == bytes)
            ++replays;
        else
        {
            rec.jobs.clear();
            rec.readback = nullptr;
            cmd.reset();
            cmd.begin(vk::CommandBufferBeginInfo{});
            if (!transfers.empty())
            {
                for (auto &copy : transfers)
                    cmd.copyBuffer(copy.from, copy.to, copy.region);
                vk::MemoryBarrier ready(vk::AccessFlagBits::eTransferWrite, vk::AccessFlagBits::eShaderRead);
                cmd.pipelineBarrier(vk::PipelineStageFlagBits::eTransfer,
                                    vk::PipelineStageFlagBits::eComputeShader, {}, ready, {}, {});
            }
            for (const auto &job : jobs)
            {
                cmd.bindPipeline(vk::PipelineBindPoint::eCompute, job.pipeline);
                cmd.bindDescriptorSets(vk::PipelineBindPoint::eCompute, *pipelineLayout, 0, job.set, {});
                cmd.dispatch(job.x, job.y, job.z);
                vk::MemoryBarrier barrier(vk::AccessFlagBits::eShaderWrite,
                                          vk::AccessFlagBits::eShaderRead | vk::AccessFlagBits::eShaderWrite);
                cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader,
                                    vk::PipelineStageFlagBits::eComputeShader, {}, barrier, {}, {});
            }
            if (src)
            {
                vk::MemoryBarrier barrier(vk::AccessFlagBits::eShaderWrite,
                                          vk::AccessFlagBits::eTransferRead);
                cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader,
                                    vk::PipelineStageFlagBits::eTransfer, {}, barrier, {}, {});
                cmd.copyBuffer(src, *staging.buffer, vk::BufferCopy(0, 0, bytes));
                vk::MemoryBarrier host(vk::AccessFlagBits::eTransferWrite, vk::AccessFlagBits::eHostRead);
                cmd.pipelineBarrier(vk::PipelineStageFlagBits::eTransfer, vk::PipelineStageFlagBits::eHost,
                                    {}, host, {}, {});
            }
            cmd.end();
            // Never replay an upload after its staging bytes have been recycled.
            if (transfers.empty())
            {
                rec.jobs = jobs;
                rec.readback = src;
                rec.bytes = bytes;
            }
        }
        vk::SubmitInfo submit;
        submit.setCommandBuffers(cmd);
        queue.submit(submit);
        queue.waitIdle();
        for (auto &p : stagingPages)
            p->used = 0;
        transfers.clear();
        ++stats.submissions;
        ++serial;
        jobs.clear();
    }

    Bytes download(const Buffer &src, size_t bytes)
    {
        if (bytes > staging.capacity)
        {
            for (auto &r : recordings)
                r.readback = nullptr;
            reserve(staging, bytes, true);
        }
        submit(*src.buffer, bytes);
        Bytes out(bytes);
        std::memcpy(out.data(), device->mapMemory(*staging.memory, 0, bytes), bytes);
        device->unmapMemory(*staging.memory);
        ++stats.downloads;
        stats.downloadedBytes += bytes;
        return out;
    }
    void beginRun() noexcept override
    {
        ++generation;
        running = true;
        stats = {};
        allocationTime = copyTime = {};
        weightBytes = 0;
        replays = 0;
        ordinal = bindingHits = tiled = 0;
        // Drop the sampler cache before allocating for the card decoder.
        if (std::erase_if(weights, [](const auto &item) { return item.second.source.expired(); }))
        {
            pageSize = 16u << 20;
            invalidateBindings();
        }
    }
    void invalidateBindings() noexcept
    {
        for (auto &r : recordings)
        {
            r.jobs.clear();
            r.readback = nullptr;
        }
        for (auto &entry : bindings)
            entry.infos = {};
        std::erase_if(pages, [](const Ptr &p) { return p.use_count() == 1; });
        std::erase_if(buffers, [](const auto &item) { return item.second.use_count() == 1; });
    }
    void endRun() noexcept override
    {
        running = false;
        ++serial;
        if (std::getenv("AVATELIER_HAIRDECK_PROFILE"))
        {
            size_t bytes = 0;
            for (auto &p : pages)
                bytes += p->capacity;
            std::cerr << "weight_pages=" << pages.size() << " staging_pages=" << stagingPages.size() << '\n';
            if (weightBytes)
                std::cerr << "weight_bytes=" << weightBytes << " alloc_ms=" << allocationTime.count()
                          << " copy_ms=" << copyTime.count() << '\n';
            for (auto &entry : buffers)
                bytes += entry.first;
            std::cerr << "pool bytes " << bytes << ", weights " << weights.size() << ", descriptor hits "
                      << bindingHits << ", pipeline hits " << stats.shaderCacheHits << ", replays " << replays
                      << ", tiled " << tiled << ", compiled " << stats.shaderCompilations << '\n';
        }
        if (!transfers.empty())
        {
            weights.clear();
            invalidateBindings();
        }
        transfers.clear();
        stagingPages.clear();
        jobs.clear();
    }
    OnnxTransferStats transferStats() const override
    {
        return stats;
    }

    eve::Result<OnnxBuffer> enqueue(const std::string &source, std::span<const OnnxBuffer> inputs,
                                    size_t bytes, uint32_t work) override
    {
        const auto groups = (work + 63ull) / 64;
        if (inputs.size() >= slots || groups > limits.maxComputeWorkGroupCount[0])
            throw std::runtime_error("Kernel exceeds device limits");
        const auto *tile = tilesEnabled && limits.maxComputeWorkGroupInvocations >= 256
                               ? hairdeck::lookupTile(source)
                               : nullptr;
        auto p = pipeline(source, tile);

        if (ordinal == bindings.size())
            bindings.push_back({device->allocateDescriptorSets({*pool, 1, &*layout})[0]});
        auto &entry = bindings[ordinal++];
        auto set = entry.set;
        auto output = acquire(bytes);
        std::array<vk::DescriptorBufferInfo, slots> infos{};
        std::array<vk::WriteDescriptorSet, slots> writes;
        for (uint32_t i = 0; i <= inputs.size(); ++i)
        {
            bool last = i == inputs.size();
            size_t offset = 0;
            auto b = last ? output : upload(inputs[i], offset);
            b->lastUse = serial;
            infos[i] = vk::DescriptorBufferInfo(*b->buffer, offset, last ? bytes : inputs[i].size);
            writes[i] = vk::WriteDescriptorSet(set, i, 0, 1, Storage::eStorageBuffer, nullptr, &infos[i]);
        }
        if (entry.infos == infos)
            ++bindingHits;
        else
        {
            device->updateDescriptorSets({uint32_t(inputs.size() + 1), writes.data()}, {});
            entry.infos = infos;
            entry.version = ++revision;
        }
        if (tile)
        {
            jobs.push_back({p, set, entry.version, tile->n / 64, tile->m / 64, tile->batches});
            ++tiled;
        }
        else
            jobs.push_back({p, set, entry.version, uint32_t(groups), 1, 1});
        if (jobs.size() == batch || ordinal == cacheSize)
            submit();
        if (ordinal == cacheSize)
            ordinal = 0;
        auto a = std::make_shared<Activation>();
        a->owner = this;
        a->storage = std::move(output);
        a->bytes = bytes;
        a->generation = generation;
        return eve::Result<OnnxBuffer>::success({{}, a, bytes});
    }

    eve::Result<Bytes> dispatch(const OnnxKernel &k) override
    {
        std::vector<OnnxBuffer> inputs;
        for (auto s : k.inputs)
            inputs.push_back({std::make_shared<Bytes>(s.begin(), s.end()), {}, s.size()});
        auto result = enqueue(k.source, inputs, k.outputBytes, k.workItems);
        if (!result.ok())
            return eve::Result<Bytes>::failure(result.status());
        return result.value().device->readback();
    }
};
} // namespace
std::unique_ptr<OnnxCompute> makeCompute(bool fastStart)
{
    return std::make_unique<Headless>(fastStart);
}

// Studio's SMPL solver shares this backend without HairDeck-specific tuning.
std::unique_ptr<OnnxCompute> makeCompute()
{
    return makeCompute(false);
}
