#pragma once
#include "native.hpp"
#include <json.hpp>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <limits>
#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

namespace km
{
namespace mcp
{
using Json = nlohmann::json;

// Reserve the original stdout for JSON-RPC before EVEngine initializes.
// Redirect both C and C++ diagnostics, including GPU profile output.
inline FILE *protocolStream()
{
    std::cout.flush();
    std::fflush(stdout);
#ifdef _WIN32
    int fd = _dup(_fileno(stdout));
    if (fd < 0 || _dup2(_fileno(stderr), _fileno(stdout)) < 0) return nullptr;
    return _fdopen(fd, "wb");
#else
    int fd = dup(STDOUT_FILENO);
    if (fd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return nullptr;
    return fdopen(fd, "w");
#endif
}

inline unsigned number(const Json &args, const char *key, unsigned fallback, unsigned low, unsigned high)
{
    if (!args.count(key)) return fallback;
    const auto &v = args.at(key);
    if (!v.is_number_integer() || v < low || v > high)
        throw std::invalid_argument(std::string("Invalid integer for ") + key);
    return v.get<unsigned>();
}

inline Json content(const Json &value, bool error = false)
{
    Json message = {{"type","text"}, {"text",error ? value.get<std::string>() : value.dump()}};
    Json result = {{"content",Json::array({message})}, {"isError",error}};
    if (!error) result["structuredContent"] = value;
    return result;
}

inline std::string pathString(const std::filesystem::path &path)
{
    auto utf8 = path.u8string();
    return std::string(utf8.begin(), utf8.end());
}
} // namespace mcp

template<class Load>
int serveMcp(Load load, const std::string &gpu, const unsigned &subgroup,
             const std::filesystem::path &out, int frames, int steps, unsigned seed)
{
    using mcp::Json;
    using Timer = std::chrono::steady_clock;
    namespace fs = std::filesystem;
    std::unique_ptr<FILE, decltype(&std::fclose)> wire(mcp::protocolStream(), &std::fclose);
    if (!wire) throw std::runtime_error("Cannot reserve MCP output");
    auto tool = Json::parse(R"json({
        "name":"avatelier_kimodo_generate",
        "description":"Generate a 30 fps SOMA motion clip from a text prompt using EVEngine Vulkan. Returns local NPZ and retargeted CSV paths. First call loads the model.",
        "inputSchema":{"type":"object","additionalProperties":false,"required":["prompt"],"properties":{
            "prompt":{"type":"string","minLength":1,"description":"Motion description, preferably in English"},
            "frames":{"type":"integer","minimum":2,"maximum":4948},
            "steps":{"type":"integer","minimum":2,"maximum":1000},
            "seed":{"type":"integer","minimum":0,"maximum":4294967295}
        }}
    })json");
    auto &properties = tool["inputSchema"]["properties"];
    properties["frames"]["default"] = frames;
    properties["steps"]["default"] = steps;
    properties["seed"]["default"] = seed;
    bool loaded = false, initialized = false;
    unsigned index = 0;
    auto generate = [&](const Json &args) -> Json {
        if (!args.is_object() || !args.count("prompt") || !args.at("prompt").is_string())
            throw std::invalid_argument("Expected a string prompt");
        for (auto it=args.begin(); it!=args.end(); ++it)
            if (!properties.count(it.key())) throw std::invalid_argument("Unknown argument " + it.key());
        auto prompt = args.at("prompt").get<std::string>();
        if (prompt.find_first_not_of(" \r\n\t") == std::string::npos || prompt.find('\0') != std::string::npos)
            throw std::invalid_argument("Provide a nonempty motion prompt");
        int f = mcp::number(args,"frames",frames,2,4948);
        int n = mcp::number(args,"steps",steps,2,1000);
        unsigned s = mcp::number(args,"seed",seed,0,UINT32_MAX);
        auto dir = fs::absolute(out);
        fs::create_directories(dir);
        const auto start = Timer::now();
        bool reused = loaded;
        auto &model = load();
        loaded = true;
        const auto ready = Timer::now();
        auto motion = model.sample(prompt,f,n,s);
        const auto sampled = Timer::now();
        // Reserve each output directory atomically, including across servers.
        fs::path clip;
        do {
            clip = dir / ("kimodo-" + std::to_string(index++));
        } while (!fs::create_directory(clip));
        motion.save(clip / "motion");
        auto ms = [](auto dt) { return std::chrono::duration<double,std::milli>(dt).count(); };
        return {{"npz",mcp::pathString(clip/"motion.npz")},{"csv",mcp::pathString(clip/"motion.csv")},
                {"frames",f},{"fps",30},{"steps",n},{"seed",s},{"gpu",gpu},{"backend","EVEngine Vulkan"},
                {"projection",subgroup ? "FP16" : "FP32"},{"residentBytes",model.residentBytes()},
                {"sessionReused",reused},{"inferenceMs",ms(sampled-ready)},{"totalMs",ms(Timer::now()-start)}};
    };
    std::string line;
    while (std::getline(std::cin,line)) {
        Json reply = {{"jsonrpc","2.0"},{"id",nullptr}};
        auto error = [&](int code, const std::string &message) {
            reply["error"] = {{"code",code},{"message",message}};
        };
        try {
            auto request = Json::parse(line);
            if (!request.is_object() || request.value("jsonrpc","")!="2.0" || !request.count("method")
                || !request.at("method").is_string()) {
                error(-32600,"Invalid request");
            } else {
                if (!request.count("id")) continue;
                reply["id"] = request.at("id");
                auto method = request.at("method").get<std::string>();
                auto params = request.value("params",Json::object());
                if (method=="initialize") {
                    auto version = params.value("protocolVersion","2025-06-18");
                    if (version!="2024-11-05" && version!="2025-03-26" && version!="2025-11-25")
                        version="2025-06-18";
                    reply["result"]={{"protocolVersion",version},{"capabilities",{{"tools",Json::object()}}},
                                     {"serverInfo",{{"name","avatelier-kimodo"},{"version","1.0.0"}}}};
                    initialized=true;
                } else if (method=="ping") reply["result"]=Json::object();
                else if (!initialized) error(-32002,"Initialize first");
                else if (method=="tools/list") reply["result"]={{"tools",Json::array({tool})}};
                else if (method=="tools/call") {
                    if (params.value("name","")!=tool.at("name")) error(-32602,"Unknown tool");
                    else {
                        try { reply["result"]=mcp::content(generate(params.value("arguments",Json::object()))); }
                        catch (const std::exception &e) { reply["result"]=mcp::content(std::string(e.what()),true); }
                    }
                } else error(-32601,"Method not found");
            }
        } catch (const Json::parse_error &) { error(-32700,"Parse error"); }
          catch (const Json::exception &) { error(-32602,"Invalid parameters"); }
        auto data = reply.dump(-1,' ',false,Json::error_handler_t::replace);
        if (std::fprintf(wire.get(),"%s\n",data.c_str()) < 0 || std::fflush(wire.get())) return 1;
    }
    return 0;
}
} // namespace km
