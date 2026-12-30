#include "graphics/Graphics.h"
#include "graphics/vulkan/Graphics.h"
#include "native.hpp"
#include "mcp.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <sstream>
#ifdef main
#undef main
#endif
using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;
double elapsed(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}
int main(int argc, char **argv)
try
{
    fs::path folder = "data/kimodo", text, out = "build/kimodo";
    int frames = 90, steps = 20;
    unsigned seed = 42;
    fs::path noiseFile;
    std::string device = "R9700", prompt;
    bool unconditional = false;
    bool fp32 = false, mcp = false;
    for (int i = 1; i < argc; i++)
    {
        std::string flag = argv[i];
        if (flag == "--mcp") {mcp=true;continue;}
        if (flag == "--fp32") {fp32=true;continue;}
        if (flag == "--unconditional")
        {
            unconditional = true;
            continue;
        }
        if (flag == "--help")
        {
            std::cout << "avatelier_kimodo [--eve folder] [--text-model folder] [--out folder] [--duration seconds] "
                         "[--steps n] [--seed n] [--noise file] [--fp32] [--device substring] [--prompt text | --unconditional | --mcp]\n";
            return 0;
        }
        if (++i >= argc)
            throw std::runtime_error("Missing value for " + flag);
        std::string val = argv[i];
        if (flag == "--eve")
            folder = val;
        else if (flag == "--text-model")
            text = val;
        else if (flag == "--out")
            out = val;
        else if (flag == "--device")
            device = val;
        else if (flag == "--duration")
            frames = int(std::lround(std::stod(val) * 30));
        else if (flag == "--steps")
            steps = std::stoi(val);
        else if (flag == "--seed")
            seed = std::stoul(val);
        else if (flag == "--noise")
            noiseFile = val;
        else if (flag == "--prompt")
            prompt = val;
        else
            throw std::runtime_error("Unrecognized option " + flag);
    }
    if ((unconditional && !prompt.empty()) || frames < 2 || frames > 4948 || steps < 2 || steps > 1000)
        throw std::runtime_error("Invalid generation settings");
    if (mcp && (unconditional || !prompt.empty() || !noiseFile.empty()))
        throw std::runtime_error("--mcp cannot be combined with --prompt, --unconditional or --noise");
    if (text.empty())
        text = folder / "text";
    if (unconditional)
        text.clear();
    if (!mcp) fs::create_directories(out);
    std::vector<float> noise;
    if (!noiseFile.empty()){
        noise.resize(frames*369);
        if(fs::file_size(noiseFile)!=noise.size()*4 ||
           !std::ifstream(noiseFile,std::ios::binary).read(reinterpret_cast<char*>(noise.data()),noise.size()*4))
            throw std::runtime_error("Expected frames x 369 float32 noise");
    }
    decltype(eve::graphics::Graphics::create()) gfx;
    std::unique_ptr<km::Session> session;
    std::string name;
    unsigned matrix = 0;
    auto load = [&]() -> km::Session & {
        if (session) return *session;
        auto start = Clock::now();
        gfx = eve::graphics::Graphics::create();
        gfx->initHeadless(64, 64);
        auto &backend = dynamic_cast<eve::graphics::vulkan::Graphics &>(*gfx);
        auto &d = backend.getDevice();
        km::Device shared{d.physical_device.instance, d.instance, d.getQueue(vkb::QueueType::graphics),
                          d.get_queue_index(vkb::QueueType::graphics),fp32?0u:backend.cooperativeMatrixSubgroupSize()};
        std::cout<<"Motion projection: "<<(shared.matrixSubgroup?"FP16 KHR cooperative":"FP32")
                 <<" subgroup="<<shared.matrixSubgroup<<std::endl;
        name = vk::PhysicalDevice(shared.physical).getProperties().deviceName.data();
        std::cout << "EVEngine Vulkan " << name << " family=" << shared.family << " queue=" << shared.queue << std::endl;
        if (device != "auto" && name.find(device) == std::string::npos)
            throw std::runtime_error("EVEngine GPU does not match --device");
        matrix = shared.matrixSubgroup;
        session = std::make_unique<km::Session>(shared, folder, text);
        std::cout << std::fixed << std::setprecision(4) << "resident GiB=" << session->residentBytes() / 1073741824.
                  << " startup=" << elapsed(start) << "s" << std::endl;
        return *session;
    };
    if (mcp)
        return km::serveMcp(load, name, matrix, out, frames, steps, seed);
    auto &model = load();
    unsigned index = 0;
    auto generate = [&](std::string line) {
        fs::path stem;
        do
        {
            std::ostringstream file;
            file << "motion-" << std::setfill('0') << std::setw(4) << index++;
            stem = out / file.str();
        } while (fs::exists(stem.string() + ".npz") || fs::exists(stem.string() + ".csv"));
        auto t = Clock::now();
        auto motion = noise.empty()?model.sample(line, frames, steps, seed):model.sample(line, frames, steps, noise);
        auto inference = elapsed(t);
        motion.save(stem);
        auto total = elapsed(t);
        std::cout << stem.string() << " seed=" << seed++ << " infer=" << inference << " total=" << total
                  << " speed=" << frames / (30. * total) << "x" << std::endl;
    };
    if (unconditional || !prompt.empty())
        generate(prompt);
    else
    {
        std::cout << "Enter prompts, one per line. /quit releases GPU resources." << std::endl;
        for (std::string line; std::getline(std::cin, line);)
        {
            if (line == "/quit")
                break;
            auto first = line.find_first_not_of(" \t\r");
            if (first != std::string::npos)
                generate(line.substr(first, line.find_last_not_of(" \t\r") - first + 1));
        }
    }
    return 0;
}
catch (const std::exception &e)
{
    std::cerr << "Kimodo: " << e.what() << std::endl;
    return 1;
}
