#include "native.hpp"
#include "compute.hpp"
#include "model.hpp"
#include "shaders.hpp"
#include "matrix.hpp"
#include "tensor/Quant.h"
#include <list>
#include <numbers>
#include <random>
#include <set>
#include <span>

namespace km
{
using std::string;
using std::to_string;
using Ids = std::initializer_list<int>;
static string subst(string src, string key, string val)
{
    src.replace(src.find(key), key.size(), val);
    return src;
}
struct Session::Impl : Compute
{
    struct Param
    {
        int rows, cols, id;
    };
    std::map<string, Param> params;
    std::vector<int> pages;
    std::unique_ptr<Tokenizer> tokenize;
    int global, local, body, blank, keep;
    size_t total = 0;
    std::list<std::pair<string, int>> cache;
    int projections = -1;
    vk::UniqueCommandPool textCommands;
    vk::UniqueDescriptorPool textPool;
    vk::CommandBuffer textCmd;
    int textCapacity = 0, textIds = -1, textInfo = -1;
    size_t motionEnd = 0;
    std::vector<int> pageIds;
    int frames = 0, steps = 0, token = -1, noise = -1, counter = -1, out = -1;
    bool ready = false;
    unsigned subgroup;
    vk::UniqueQueryPool timestamps;
    std::vector<string> labels, textLabels;
    uint64_t timestampMask = 0;
    void textMark(const char *name)
    {
        if (!timestamps) return;
        cmd.writeTimestamp(vk::PipelineStageFlagBits::eBottomOfPipe,*timestamps,512+uint32_t(textLabels.size()));
        textLabels.emplace_back(name);
    }
    void mark(string name)
    {
        if(!timestamps)return;
        cmd.writeTimestamp(vk::PipelineStageFlagBits::eBottomOfPipe,*timestamps,uint32_t(labels.size()));
        labels.push_back(std::move(name));
    }
    int packedInput = -1;
    int paddedAttention=0;
    int alloc(int size, bool read = false)
    {
        Compute::alloc(size, read);
        return int(buffers.size() - 1);
    }
    void upload(int id, const Vec &v)
    {
        auto &b = buffers.at(id);
        check(v.size() * 4 == b.bytes, "Upload size mismatch");
        transfer(&b, const_cast<float *>(v.data()), true);
    }
    int put(const Vec &v)
    {
        int id = alloc(int(v.size()));
        upload(id, v);
        return id;
    }
    int param(const string &key, int r, int c = 1)
    {
        auto &p = params.at(key);
        check(p.rows == r && p.cols == c, "Mismatched parameter " + key);
        return p.id;
    }
    void load(const Path &path, bool half)
    {
        tensors(path / "model.safetensors", half, [&](const string &key, int r, int c, std::ifstream &in) {
            auto packed = [&](int n) {
                check(n % 2 == 0, "Expected pairs of f16");
                int id = alloc(n / 2);
                auto &b = buffers[id];
                auto dst = device->mapMemory(*b.memory, 0, b.bytes);
                try
                {
                    in.read(static_cast<char *>(dst), b.bytes);
                }
                catch (...)
                {
                    device->unmapMemory(*b.memory);
                    throw;
                }
                device->unmapMemory(*b.memory);
                total += b.bytes;
                return id;
            };
            if (half && key == "embed_tokens.weight")
            {
                check(r == 128256 && c == 4096, "Wrong vocabulary");
                for (int i = 0; i < r; i += 4096)
                    pages.push_back(packed(std::min(r - i, 4096) * c));
                return;
            }
            int id;
            const bool tiled=!half && subgroup && c>1 && key.find(".seqTransEncoder.")!=string::npos;
            if (half && c>1 && subgroup) {
                // Read one 32-channel stripe at a time. Each 16x16 B tile is
                // contiguous, so adjacent lanes read adjacent half-words.
                check(r%32==0 && c%16==0,"Unaligned text matrix");
                id=alloc(r*c/2);
                auto &b=buffers[id];
                std::vector<uint16_t> stripe(32*c);
                auto dst=static_cast<uint16_t*>(device->mapMemory(*b.memory,0,b.bytes));
                try {
                    for(int row=0;row<r;row+=32){
                        in.read(reinterpret_cast<char*>(stripe.data()),stripe.size()*2);
                        for(int k=0;k<c;k+=16)
                            for(int j=0;j<32;j++,dst+=16)
                                std::memcpy(dst,stripe.data()+j*c+k,32);
                    }
                } catch (...) {device->unmapMemory(*b.memory);throw;}
                device->unmapMemory(*b.memory);
                total+=b.bytes;
            }
            else if (half && c > 1)
                id = packed(r * c);
            else
            {
                Vec v(size_t(r) * c);
                if (half)
                {
                    std::vector<uint16_t> h(r);
                    in.read(reinterpret_cast<char *>(h.data()), r * 2);
                    for (int i = 0; i < r; i++)
                    {
                        int e = (h[i] >> 10) & 31;
                        check(e != 31, "Nonfinite scale");
                        v[i] = std::ldexp(float((h[i] & 1023) + (e ? 1024 : 0)), e ? e - 25 : -24) *
                               (h[i] & 32768 ? -1.f : 1.f);
                    }
                }
                else
                {
                    in.read(reinterpret_cast<char *>(v.data()), v.size() * 4);
                    if (c > 1 && !tiled)
                    {
                        Vec t(v.size());
                        for (int a = 0; a < r; a += 32)
                            for (int j = 0; j < c; j++)
                                for (int i = a; i < std::min(a + 32, r); i++)
                                    t[j * r + i] = v[i * c + j];
                        v.swap(t);
                    }
                }
                if (tiled)
                {
                    check(r%64==0 && c%16==0,"Unaligned transformer matrix");
                    std::vector<uint16_t> packedWeights(v.size());
                    // Each workgroup streams one contiguous stripe of 32 channels.
                    for(int col=0;col<r;col+=32)
                        for(int k=0;k<c;k+=16)
                            for(int lane=0;lane<32;lane++)
                                std::transform(v.data()+(col+lane)*c+k,v.data()+(col+lane)*c+k+16,
                                    packedWeights.data()+col*c+k*32+lane*16,eve::tensor::q::f32ToF16);
                    id=alloc(int(v.size()/2));
                    auto &b=buffers[id];
                    auto ptr=device->mapMemory(*b.memory,0,b.bytes);
                    std::memcpy(ptr,packedWeights.data(),b.bytes);
                    device->unmapMemory(*b.memory);
                }
                else id = put(v);
                total += buffers[id].bytes;
            }
            check(params.emplace(key, Param{r, c, id}).second, "Duplicate tensor");
        });
    }
    Impl(Device d, const Path &folder, const Path &text) : Compute(d.physical, d.logical, d.queue, d.family),subgroup(d.matrixSubgroup)
    {
        auto base = folder / "stats" / "motion";
        global = put(stats(base / "global_root", 5));
        local = put(stats(base / "local_root", 4));
        body = put(stats(base / "body", 364));
        blank = put(Vec(1024));
        load(folder, false);
        if (!text.empty())
        {
            tokenize = std::make_unique<Tokenizer>(text / "tokenizer.json");
            load(text, true);
            check(pages.size() == 32, "Missing vocabulary");
            textCommands = device->createCommandPoolUnique({{}, d.family});
            textCmd = device->allocateCommandBuffers({*textCommands, vk::CommandBufferLevel::ePrimary, 1})[0];
            vk::DescriptorPoolSize storage(vk::DescriptorType::eStorageBuffer, 8192);
            textPool = device->createDescriptorPoolUnique({{}, 1024, 1, &storage});
            for (int i = 0; i < 32; ++i)
                pageIds.push_back(put({float(i)}));
            projections = alloc(16 * 2048);
            for (int i = 0; i < 16; i++)
                cache.emplace_back("", i);
        }
        keep = int(buffers.size());
        if (std::getenv("AVATELIER_KIMODO_PROFILE") && gpu.getQueueFamilyProperties().at(d.family).timestampValidBits)
        {
            timestampMask = UINT64_MAX >> (64 - gpu.getQueueFamilyProperties().at(d.family).timestampValidBits);
            timestamps = device->createQueryPoolUnique({{},vk::QueryType::eTimestamp,1024});
        }
    }
    void reset()
    {
        device->resetCommandPool(*commands);
        device->resetDescriptorPool(*pool);
        textCapacity = 0;
        buffers.resize(keep);
        cmd.begin(vk::CommandBufferBeginInfo{vk::CommandBufferUsageFlagBits::eSimultaneousUse});
        labels.clear();
        if(timestamps)cmd.resetQueryPool(*timestamps,0,512);
        ready = false;
    }
    void submit(int count, bool withText)
    {
        if (!ready)
        {
            cmd.end();
            ready = true;
        }
        // Each replay ends with a compute barrier covering the following step.
        // Bound the batch so long sequences don't monopolize the graphics queue.
        const int batch=timestamps?1:std::min(count,std::max(1,std::min(20,2048/std::max(1,frames))));
        std::vector<vk::CommandBuffer> commandsToRun(batch,cmd);
        if (withText) commandsToRun.insert(commandsToRun.begin(), textCmd);
        auto fence = device->createFenceUnique({});
        for (int i = 0; i < count; i+=batch)
        {
            vk::SubmitInfo submit;
            submit.commandBufferCount = std::min(batch, count-i) + (withText && i==0);
            submit.pCommandBuffers = commandsToRun.data() + (withText && i!=0);
            queue.submit(submit, *fence);
            check(device->waitForFences(*fence, true, UINT64_MAX) == vk::Result::eSuccess, "Vulkan wait failed");
            device->resetFences(*fence);
        }
        if (timestamps) {
            if (withText) reportTimes("text",512,textLabels);
            reportTimes("last_step",0,labels);
        }
    }
    void reportTimes(const char *pass, uint32_t first, const std::vector<string> &names)
    {
        if(!names.empty()){
            std::vector<uint64_t> data(names.size());
            check(device->getQueryPoolResults(*timestamps,first,uint32_t(data.size()),data.size()*8,data.data(),8,
                vk::QueryResultFlagBits::e64|vk::QueryResultFlagBits::eWait)==vk::Result::eSuccess,"Timestamp read failed");
            std::map<string,double> us;
            for(size_t i=1;i<data.size();i++)us[names[i]]+=double((data[i]-data[i-1]) & timestampMask)*gpu.getProperties().limits.timestampPeriod/1000.;
            std::cout << pass << " us total=" << double((data.back()-data.front()) & timestampMask)*gpu.getProperties().limits.timestampPeriod/1000.;
            for(auto &[name,duration]:us) std::cout << " " << name << "=" << duration;
            std::cout << "\n";
        }
    }
    void op(Ids ids, int x, int y, const string &code)
    {
        std::vector<int> v(ids);
        dispatch(code, v.data(), int(v.size()), x, y);
    }
    void shader(Ids ids, int count, const string &code, bool pack=false)
    {
        std::vector<int> args(ids);
        string src = "#version 450\n";
        if (pack && subgroup) {
            src += "#extension GL_EXT_shader_16bit_storage : require\n#define PACK\nlayout(binding="+
                   to_string(ids.size())+") writeonly buffer Packed {float16_t packedOut[];};\n";
            args.push_back(packedInput);
        }
        src+="layout(local_size_x=128) in;\n";
        for (int i = 0; i < int(ids.size()); i++)
            src += "layout(binding=" + to_string(i) + ") buffer B" + to_string(i) + " { float " + char('a' + i) +
                   "[]; };\n";
        dispatch(src+code,args.data(),int(args.size()), std::min(count,65535),(count+65534)/65535);
    }
    void point(Ids ids, int n, const string &code)
    {
        shader(ids, (n + 127) / 128,
               "void main(){int i=int(gl_GlobalInvocationID.x+gl_WorkGroupID.y*65535u*128u);if(i>=" + to_string(n) +
                   ") return;\n" + code + "}");
    }
    void recordText(const string &prompt)
    {
        Vec ids = (*tokenize)(prompt);
        int length = int(ids.size());
        int capacity = (length + 15) / 16 * 16;
        ids.resize(capacity, 0.f);
        if (capacity != textCapacity)
            rebuildText(capacity);
        upload(textIds, ids);
        upload(textInfo, {float(cache.back().second), float(length), 1.f / float(length - 5)});
    }
    void rebuildText(int capacity)
    {
        textCapacity = 0;
        device->resetCommandPool(*textCommands);
        buffers.resize(motionEnd);
        device->resetDescriptorPool(*textPool);
        // Reuse the shader recorder without invalidating motion descriptors.
        auto swapRecorder = [&] {
            std::swap(cmd, textCmd);
            std::swap(pool, textPool);
        };
        swapRecorder();
        try {
            cmd.begin(vk::CommandBufferBeginInfo{});
            textLabels.clear();
            if (timestamps) cmd.resetQueryPool(*timestamps,512,512);
            textMark("begin");
            encode(capacity);
            textMark("pool");
            cmd.end();
        } catch (...) {
            swapRecorder();
            throw;
        }
        swapRecorder();
        textCapacity = capacity;
    }
    void encode(int t)
    {
        int output = alloc(4096);
        int padded = t;
        // Two adjacent token tiles can share the same 32-channel weight stripe.
        const int rowTiles = padded % 32 == 0 ? 2 : 1;
        const auto gateShader = subst(subst(glsl::gatedProjection, "SUBGROUP", to_string(subgroup)),
                                      "ROW_TILES", to_string(rowTiles));
        int state = alloc(t * 4096), norm = alloc(t * 4096), q = alloc(padded * 4096), context = alloc(t * 4096);
        int k = alloc(padded * 1024), v = alloc(padded * 1024);
        int gate = alloc(padded * 14336 / (subgroup ? 2 : 1));
        int up = subgroup ? -1 : alloc(padded * 14336);
        if(subgroup)packedInput=alloc(padded*4096/2);
        auto linear = [&](int src, int dst, string key, int width, int dim) {
            if(subgroup){
                auto code = subst(glsl::textProjection, "SUBGROUP", to_string(subgroup));
                op({width == 14336 ? src : packedInput,param(key+".weight",dim,width),dst},dim/32,padded/16,
                   subst(code,"DIMS","const int K="+to_string(width)+",D="+to_string(dim)+";"));
                return;
            }
            string spec =
                "const int K=" + to_string(width) + ",D=" + to_string(dim) + ",T=" + to_string(t) + ";\nvoid main()";
            op({src, param(key + ".weight", dim, width), dst}, dim, (t + 7) / 8,
               subst(glsl::linear, "void main()", spec));
        };
        auto rms = [&](string key) {
            shader({state, param(key + ".weight", 4096), norm}, t, string(glsl::reduce) + glsl::rms,key!="norm");
        };
        auto rope = [&](int buf, int width) {
            point({buf}, t * width / 2, "const int W=" + to_string(width) + ";" + glsl::rope);
        };
        // Keep the vocabulary bindings stable across prompts. Only the page
        // owning a token writes its embedding, including for padding token 0.
        textIds = alloc(t);
        textInfo = alloc(3);
        for (size_t page = 0; page < pages.size(); ++page)
            point({textIds, pages[page], state, pageIds[page]}, t * 2048, glsl::gather);
        for (int i = 0; i < 32; i++)
        {
            textMark(i ? "residual" : "gather");
            string base = "layers." + to_string(i) + ".", att = base + "self_attn.", mlp = base + "mlp.";
            rms(base + "input_layernorm");
            textMark("norm");
            linear(norm, q, att + "q_proj", 4096, 4096);
            linear(norm, k, att + "k_proj", 4096, 1024);
            linear(norm, v, att + "v_proj", 4096, 1024);
            textMark("qkv");
            rope(q, 4096);
            rope(k, 1024);
            shader({q, k, v, context, textInfo}, t * 32, glsl::bidirectional,true);
            textMark("attention");
            linear(context, q, att + "o_proj", 4096, 4096);
            textMark("output");
            point({state, q}, t * 4096, "a[i]+=b[i];");
            rms(base + "post_attention_layernorm");
            textMark("norm");
            if (subgroup) {
                op({packedInput, param(mlp+"gate_proj.weight",14336,4096),
                    param(mlp+"up_proj.weight",14336,4096), gate}, 14336/32, padded/(16*rowTiles),
                   gateShader);
                textMark("gate_up_silu");
            } else {
                linear(norm, gate, mlp + "gate_proj", 4096, 14336);
                linear(norm, up, mlp + "up_proj", 4096, 14336);
                textMark("gate_up");
                point({gate, up}, t * 14336, "a[i]=a[i]*b[i]/(1.+exp(-a[i]));");
                textMark("silu");
            }
            linear(gate, q, mlp + "down_proj", 14336, 4096);
            textMark("down");
            point({state, q}, t * 4096, "a[i]+=b[i];");
        }
        rms("norm");
        point({norm, output, textInfo}, 4096, glsl::pool);
        // Both projections are constant for the lifetime of the cache entry.
        int rootPrefix = alloc(1024), bodyPrefix = alloc(1024);
        this->linear(output, rootPrefix, 1, 4096, 1024, "root_model.embed_text.");
        this->linear(output, bodyPrefix, 1, 4096, 1024, "body_model.embed_text.");
        point({rootPrefix, bodyPrefix, projections, textInfo}, 1024,
              "int j=int(d[0])*2048+i;c[j]=a[i];c[j+1024]=b[i];");
    }
    void linear(int src, int dst, int rows, int k, int width, const string &key, string act = {})
    {
        int w = param(key + "weight", width, k), bias = param(key + "bias", width);
        if (subgroup && key.find(".seqTransEncoder.")!=string::npos)
        {
            int padded=(rows+31)/32*32;
            auto dims="#define D_WIDTH "+to_string(width)+"\nconst int M="+to_string(rows)+",K="+to_string(k)+",D="+to_string(width)+";";
            if(paddedAttention && width==3072)
                dims+="\n#define TILED_ATTN\nconst int P="+to_string(paddedAttention)+",N="+to_string(frames+52)+";";
            auto code=subst(subst(glsl::cooperative,"SUBGROUP",to_string(subgroup)),"DIMS",dims);
            op({src,w,bias,dst},padded/32,width/32,subst(code,"ACTIVATE",act));
            return;
        }
        if(rows==1 && width==1024){
            shader({src,w,bias,dst},64,"const int K="+to_string(k)+";"+subst(R"(
                shared float partial[128];
                void main(){
                    int l=int(gl_LocalInvocationID.x);
                    int i=int(gl_WorkGroupID.x)*16+l%16;
                    float v=0.;
                    for(int j=l/16;j<K;j+=8)v+=a[j]*b[j*1024+i];
                    partial[l]=v;
                    barrier();
                    if(l>=16)return;
                    for(int j=1;j<8;j++)v+=partial[l+j*16];
                    v+=c[i]; ACTIVATE d[i]=v;
                })","ACTIVATE",act));
            return;
        }
        if (rows >= 32 && k % 16 == 0 && width % 64 == 0)
        {
            string dims = "const int M=" + to_string(rows) + ",K=" + to_string(k) + ",D=" + to_string(width) + ";";
            auto code = subst(glsl::projection, "void main()", dims + "void main()");
            op({src, w, bias, dst}, width / 64, (rows + 63) / 64, subst(code, "ACTIVATE", act));
        }
        else
        {
            int ids[] = {src, w, dst};
            matmul(ids, rows, k, width);
            point({dst, bias}, rows * width, "float v=a[i]+b[i%" + to_string(width) + "];" + act + "a[i]=v;");
        }
    }
    void record(int f, int count, int tokens)
    {
        frames = f;
        steps = count;
        token = tokens;
        const int batch = tokens==blank ? 1 : 2;
        const int n = (f + 52)*batch;
        const int rows = f*batch;
        const auto limits = "const int F="+to_string(f)+", N="+to_string(f+52)+", ROWS="+to_string(n)+";\n";
        if(subgroup)packedInput=put(Vec((n+63)/64*64*512));
        noise = alloc(f * 369);
        counter = alloc(2);
        Vec table;
        auto curve = [](int i) {
            double c = std::cos((i / 1000. + .008) / 1.008 * std::numbers::pi / 2);
            return c * c;
        };
        double alpha = 1, prev = 1;
        int index = 0;
        for (int i = 0; i < count; ++i)
        {
            int t = int(std::nearbyint(999. * i / (count - 1)));
            while (index <= t)
            {
                alpha *= std::max(.001, curve(index + 1) / curve(index));
                ++index;
            }
            table.insert(table.end(), {float(t), float(alpha), float(prev)});
            prev = alpha;
        }
        int schedule = put(table), pe = alloc(n * 1024), time = alloc(1024);
        mark("begin");
        point({pe, time, counter, schedule}, n * 1024, glsl::phase);
        int heading = put({1, 0}), inputs = alloc(rows * 738), root = alloc(rows * 5), pose = alloc(rows * 364);
        int seq = alloc(n * 1024), proj = alloc(n * 1024), work = alloc(n * 1024), wide = alloc(n * 3072);
        paddedAttention=subgroup && (subgroup==32||subgroup==64) && f+52<=256 &&
            gpu.getProperties().limits.maxComputeSharedMemorySize>=25600 ? (f+67)/16*16 : 0;
        const int qkv=paddedAttention?put(Vec(batch*paddedAttention*1536)):wide;
        const auto attentionCode=subst(subst(glsl::tiledAttention,"SUBGROUP",to_string(subgroup)),
                                       "DIMS",limits+"const int P="+to_string(paddedAttention)+";");
        int prefix = alloc(1024);
        int timeTokens[]={alloc(1024),alloc(1024)},headTokens[]={alloc(1024),alloc(1024)};
        auto stage = [&](string name, int text, int width, int output, int size) {
            auto base = name + "_model.";
            int timeToken=timeTokens[size!=5],headToken=headTokens[size!=5];
            int bias=param(base+"embed_text.bias",1024);
            if (text != blank)
                point({text, counter, prefix}, 1024, "c[i]=a[int(b[1])*2048+i+" + to_string(size==5?0:1024) + "];");
            {
                linear(time, work, 1, 1024, 1024, base + "embed_timestep.time_embed.0.", "v=v/(1.+exp(-v));");
                linear(work, timeToken, 1, 1024, 1024, base + "embed_timestep.time_embed.2.");
                linear(heading, headToken, 1, 2, 1024, base + "linear_first_heading_angle.");
            }
            linear(inputs, proj, rows, width, 1024, base + "input_linear.");
            // The encoder pools to one token. Padding and the unconditional branch
            // have zero input, so their projection is exactly the bias.
            shader({seq,text==blank?bias:prefix,timeToken,headToken,proj,pe,bias},n*8,
                   limits+"void main(){int i=int(gl_GlobalInvocationID.x+gl_WorkGroupID.y*65535u*128u);if(i>=ROWS*1024)return;\n"+glsl::join+"}",true);
            for (int layer = 0; layer < 16; layer++)
            {
                if(layer==0)mark("prefix");
                string key = base + "seqTransEncoder.layers." + to_string(layer) + ".", att = key + "self_attn.";
                auto normalize = [&](string part) {
                    shader({seq, proj, param(key + part + "weight", 1024), param(key + part + "bias", 1024)}, n,
                           glsl::norm,true);
                };
                linear(subgroup?packedInput:seq, qkv, n, 1024, 3072, att + "in_proj_");
                mark("qkv");
                if(paddedAttention)
                    op({qkv,packedInput},paddedAttention/16,batch*8,attentionCode);
                else
                    shader({wide, work}, n * 8, limits+glsl::attention,true);
                mark("attention");
                linear(subgroup?packedInput:work, proj, n, 1024, 1024, att + "out_proj.");
                mark("projection");
                normalize("norm1.");
                mark("norm");
                linear(subgroup?packedInput:seq, wide, n, 1024, 2048, key + "linear1.",
                       "v=0.5*v*(1.+tanh(0.7978845608*(v+0.044715*v*v*v)));");
                mark("ff1");
                linear(wide, proj, n, 2048, 1024, key + "linear2.");
                mark("ff2");
                normalize("norm2.");
                mark("norm");
            }
            point({seq, work}, rows * 1024, limits+"b[i]=a[i+(i/(F*1024)+1)*52*1024];");
            linear(work, output, rows, 1024, size, base + "output_linear.");
            mark("output");
        };
        // Combine both CFG branches in each projection. Attention and velocity
        // differences remain local to each sequence, including the last frame.
        point({noise,inputs},rows*738,limits+glsl::mask);
        stage("root",tokens,738,root,5);
        point({root,global,local,noise,inputs},rows*737,limits+glsl::local);
        stage("body",tokens,737,pose,364);
        int clean=alloc(f*369);
        point({noise,clean,counter,schedule,root,pose},f*369,
              limits+"const bool GUIDED="+(batch==2?"true;":"false;")+glsl::ddim);
        out = alloc(f * 360, true);
        point({clean, global, body, out, counter}, f * 30, glsl::decode);
        point({counter}, 1, "a[0]-=1.;");
        mark("decode");
    }
    Motion generate(const string &prompt, int f, int count, const Vec &initial)
    {
        check(prompt.empty() || bool(tokenize), "Text weights required");
        int source = prompt.empty() ? blank : projections;
        if (!ready || frames != f || steps != count || token != source)
        {
            reset();
            record(f, count, source);
            motionEnd = buffers.size();
        }
        auto hit = std::find_if(cache.begin(), cache.end(), [&](const auto &entry) {
            return entry.first == prompt;
        });
        bool miss = !prompt.empty() && hit == cache.end();

        try {
            if (miss) {
                hit = std::prev(cache.end());
                recordText(prompt);
            }
            upload(noise, initial);
            upload(counter, {float(count - 1), prompt.empty() ? 0.f : float(hit->second)});
            // The final compute barrier in the text pass covers the first
            // motion dispatch. Keep its temporary buffers until the fence.
            submit(count, miss);
        } catch (...) {
            ready = false;
            if (miss) hit->first.clear();
            throw;
        }

        if (miss) hit->first = prompt;
        if (!prompt.empty()) cache.splice(cache.begin(), cache, hit);
        Vec values(f * 360);
        transfer(&buffers.at(out), values.data(), false);
        check(std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); }),
              "Nonfinite GPU output");
        static_assert(sizeof(Joint) == 12 * sizeof(float));
        Motion result;
        result.joints.resize(f * 30);
        std::memcpy(result.joints.data(), values.data(), values.size() * sizeof(float));
        return result;
    }
};
Session::Session(Device d, const Path &folder, const Path &text) : impl(std::make_unique<Impl>(d, folder, text))
{
}
Session::~Session() = default;
size_t Session::residentBytes() const
{
    return impl->total;
}
Motion Session::sample(const string &prompt, int frames, int steps, unsigned seed)
{
    check(frames >= 2 && frames <= 4948 && steps >= 2 && steps <= 1000, "Invalid frame or step count");
    Vec initial(frames * 369);
    std::mt19937 rng(seed);
    std::normal_distribution<float> normal;
    for (float &v : initial)
        v = normal(rng);
    return impl->generate(prompt, frames, steps, initial);
}
Motion Session::sample(const string &prompt, int frames, int steps, const Vec &initial)
{
    check(frames >= 2 && frames <= 4948 && steps >= 2 && steps <= 1000 &&
          initial.size() == size_t(frames)*369, "Invalid noise or step count");
    return impl->generate(prompt, frames, steps, initial);
}
} // namespace km
