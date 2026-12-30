#include "commands.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "kimodo/tool_schema.hpp"
#include <Poco/PipeStream.h>
#include <Poco/Base64Encoder.h>
#include <atomic>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <map>
#include <set>
#include <mutex>
#include <Poco/Dynamic/Var.h>
#include <Poco/Exception.h>
#include <Poco/JSON/Array.h>
#include <Poco/JSON/Object.h>
#include <Poco/JSON/Parser.h>
#include <Poco/JSON/Stringifier.h>
#include <Poco/Pipe.h>
#include <Poco/Process.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>
#if defined(_WIN32)
#include <fcntl.h>
#include <io.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <mach-o/dyld.h>
#endif
#endif

namespace
{
using Var = Poco::Dynamic::Var;
using Object = Poco::JSON::Object::Ptr;
using Array = Poco::JSON::Array::Ptr;

Object as_object(const Var &value)
{
    if (value.isEmpty() || value.type() != typeid(Object))
        return {};
    return value.extract<Object>();
}
Array as_array(const Var &value)
{
    if (value.isEmpty() || value.type() != typeid(Array))
        return {};
    return value.extract<Array>();
}
Object object(std::initializer_list<std::pair<std::string, Var>> fields = {})
{
    Object result = new Poco::JSON::Object(Poco::JSON_PRESERVE_KEY_ORDER);
    for (const auto &field : fields)
        result->set(field.first, field.second);
    return result;
}
Array array(std::initializer_list<Var> values = {})
{
    Array result = new Poco::JSON::Array;
    for (const auto &value : values)
        result->add(value);
    return result;
}
std::string dump(const Var &json)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    Poco::JSON::Stringifier::condense(json, out);
    return out.str();
}
Var parse_json(const std::string &text)
{
    Poco::JSON::Parser parser(new Poco::JSON::ParseHandler(true));
    return parser.parse(text);
}
Var tool_result(Var value, bool error = false)
{
    auto content =
        object({{"type", std::string("text")}, {"text", error ? value.convert<std::string>() : dump(value)}});
    auto result = object({{"content", array({content})}, {"isError", error}});
    if (!error)
        result->set("structuredContent", value);
    else
    {
        auto message = value.convert<std::string>();
        bool timeout = message.find("timeout") != std::string::npos || message.starts_with("No Studio");
        bool retry = timeout || message.starts_with("Studio busy") || message.starts_with("Native Kimodo");
        result->set("_meta", object({{"code", std::string(timeout ? "TIMEOUT"
                                                          : retry ? "UNAVAILABLE"
                                                                  : "TOOL_ERROR")},
                                     {"retryable", retry},
                                     {"message", message}}));
    }
    return result;
}

std::optional<std::string> environment(const char *name)
{
    const char *value = std::getenv(name);
    if (!value || value[0] == '\0')
        return std::nullopt;
    return std::string(value);
}

std::filesystem::path find_repo(std::filesystem::path start)
{
    namespace fs = std::filesystem;
    std::error_code error;
    if (start.empty())
        return {};
    start = fs::absolute(start, error);
    if (error)
        return {};
    for (int depth = 0; depth < 8 && !start.empty(); ++depth)
    {
        if (fs::is_regular_file(start / "apps" / "avatelier" / "main.cpp"))
            return start;
        const fs::path parent = start.parent_path();
        if (parent == start)
            break;
        start = parent;
    }
    return {};
}

std::filesystem::path executable_directory()
{
#if defined(_WIN32)
    std::wstring buffer(32768, L'\0');
    const DWORD length = GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
    if (length == 0 || length >= buffer.size())
        return {};
    buffer.resize(length);
    return std::filesystem::path(buffer).parent_path();
#elif defined(__APPLE__)
    char buffer[4096];
    auto size = static_cast<uint32_t>(sizeof buffer);
    if (_NSGetExecutablePath(buffer, &size) != 0)
        return {};
    std::error_code error;
    const auto canonical = std::filesystem::weakly_canonical(buffer, error);
    return (error ? std::filesystem::path(buffer) : canonical).parent_path();
#else
    std::error_code error;
    const auto path = std::filesystem::read_symlink("/proc/self/exe", error);
    return error ? std::filesystem::path{} : path.parent_path();
#endif
}

std::filesystem::path repository()
{
    std::error_code error;
    auto found = find_repo(std::filesystem::current_path(error));
    if (found.empty())
        found = find_repo(executable_directory());
    return found;
}

std::string hex_key()
{
    std::random_device device;
    std::uniform_int_distribution<int> digit(0, 15);
    std::string key(32, '0');
    for (char &ch : key)
        ch = "0123456789abcdef"[digit(device)];
    return key;
}

bool finite_number(const Var &json)
{
    if (json.isEmpty() || json.isBoolean() || json.isString() || !json.isNumeric())
        return false;
    const double value = json.convert<double>();
    return std::isfinite(value);
}

using namespace std::chrono_literals;
struct Job
{
    Object request;
    std::string id;
    Var token;
    std::atomic_bool cancelled{false};
};
thread_local Job *current = nullptr;
std::mutex modelMutex;
bool resident = false;
std::string gpuName;
void record_model(const Var &data)
{
    const auto fields = as_object(data);
    std::lock_guard lock(modelMutex);
    resident = bool(fields);
    gpuName = fields ? fields->optValue<std::string>("gpu", "") : "";
}
std::atomic_int outstanding{0};
int seconds_setting(const char *name, int fallback)
{
    try
    {
        return std::clamp(std::stoi(environment(name).value_or("")), 1, 86400);
    }
    catch (const std::exception &)
    {
        return fallback;
    }
}
void emit(const std::string &line)
{
    static std::mutex wire;
    std::lock_guard lock(wire);
    std::puts(line.c_str());
    std::fflush(stdout);
}
void progress(int step, const std::string &message)
{
    if (current && !current->token.isEmpty() && !current->cancelled)
        emit(dump(object(
            {{"jsonrpc", std::string("2.0")},
             {"method", std::string("notifications/progress")},
             {"params",
              object({{"progressToken", current->token}, {"progress", step}, {"total", 3}, {"message", message}})}})));
}
class Kimodo
{
  public:
    Var warmup(const std::filesystem::path &root)
    {
        try
        {
            ensure(root);
            auto reply = as_object(rpc("avatelier/warmup", object(), true));
            record_model(reply->get("result"));
            return reply->get("result");
        }
        catch (...)
        {
            close();
            throw;
        }
    }
    void release()
    {
        close();
    }
    ~Kimodo()
    {
        close();
    }
    Var generate(const std::filesystem::path &root, const Var &arguments)
    {
        validate(arguments);
        Var reply;
        try
        {
            ensure(root);
            progress(2, "Generating motion");
            reply = rpc(
                "tools/call",
                object({{"name", std::string("avatelier_kimodo_generate")}, {"arguments", call_arguments(arguments)}}),
                true);
        }
        catch (...)
        {
            close();
            throw;
        }
        const auto message = as_object(reply);
        const auto result = message ? as_object(message->get("result")) : Object{};
        if (!result)
            throw std::runtime_error(protocol_error(reply));
        if (result->has("isError"))
        {
            const auto failed = result->get("isError");
            if (failed.isBoolean() && failed.convert<bool>())
            {
                if (const auto content = as_array(result->get("content")); content && !content->empty())
                    if (const auto entry = as_object(content->get(0));
                        entry && entry->has("text") && entry->get("text").isString())
                        throw std::runtime_error(entry->get("text").convert<std::string>());
                throw std::runtime_error("Kimodo returned an error");
            }
        }
        if (!result->has("structuredContent"))
            throw std::runtime_error("Kimodo returned no motion");
        record_model(result->get("structuredContent"));
        return result->get("structuredContent");
    }

  private:
    struct Child
    {
        Poco::Pipe in;
        Poco::Pipe out;
        Poco::ProcessHandle handle;
        Poco::PipeInputStream reader{out};
        Child(const std::string &exe, const Poco::Process::Args &args, const std::string &directory)
            : handle(Poco::Process::launch(exe, args, directory, &in, &out, nullptr))
        {
        }
    };
    std::unique_ptr<Child> child;
    int sequence = 0;

    static void validate(const Var &arguments)
    {
        const auto fields = as_object(arguments);
        if (!fields)
            throw std::runtime_error("Expected an object");
        for (const auto &field : *fields)
            if (field.first != "prompt" && field.first != "frames" && field.first != "steps" && field.first != "seed")
                throw std::runtime_error("Unknown argument " + field.first);
        if (!fields->has("prompt") || !fields->get("prompt").isString())
            throw std::runtime_error("Expected a string prompt");
        const auto prompt = fields->get("prompt").convert<std::string>();
        if (prompt.find_first_not_of(" \r\n\t") == std::string::npos || prompt.find('\0') != std::string::npos ||
            prompt.size() > 8192)
            throw std::runtime_error("Expected a motion prompt");
        integer(fields, "frames", 2, 4948);
        integer(fields, "steps", 2, 1000);
        integer(fields, "seed", 0, 4294967295LL);
    }
    static long long integer(const Object &arguments, const char *key, long long low, long long high)
    {
        if (!arguments->has(key))
            return key[0] == 'f' ? 90 : key[0] == 's' && key[1] == 't' ? 20 : 42;
        const auto value = arguments->get(key);
        long long number = 0;
        try
        {
            if (!value.isInteger())
                throw std::runtime_error("not an integer");
            number = value.convert<Poco::Int64>();
        }
        catch (const std::runtime_error &)
        {
            throw std::runtime_error(std::string("Invalid integer for ") + key);
        }
        catch (const Poco::Exception &)
        {
            throw std::runtime_error(std::string("Invalid integer for ") + key);
        }
        if (number < low || number > high)
            throw std::runtime_error(std::string("Invalid integer for ") + key);
        return number;
    }
    static Object call_arguments(const Var &arguments)
    {
        const auto fields = as_object(arguments);
        return object({{"prompt", fields->get("prompt")},
                       {"frames", Poco::Int64(integer(fields, "frames", 2, 4948))},
                       {"steps", Poco::Int64(integer(fields, "steps", 2, 1000))},
                       {"seed", Poco::Int64(integer(fields, "seed", 0, 4294967295LL))}});
    }
    void ensure(const std::filesystem::path &root)
    {
        if (child)
        {
            bool running = false;
            try
            {
                running = Poco::Process::isRunning(child->handle);
            }
            catch (const Poco::Exception &)
            {
                running = false;
            }
            if (running)
                return;
            close();
        }
        const auto exe_name = std::string("avatelier_kimodo")
#if defined(_WIN32)
                              + ".exe"
#endif
            ;
        std::filesystem::path exe = root / "build" / "km-engine" / "Release" / exe_name;
        std::filesystem::path model = root / "data" / "kimodo";
        if (const auto override_exe = environment("AVATELIER_KIMODO_EXE"))
            exe = *override_exe;
        if (const auto override_model = environment("AVATELIER_KIMODO_MODEL"))
            model = *override_model;
        std::filesystem::path out = root / "build" / "mcp-results";
        auto device = environment("AVATELIER_KIMODO_DEVICE").value_or("R9700");
        std::error_code error;
        if (!std::filesystem::is_regular_file(exe, error))
            throw std::runtime_error("Build avatelier_kimodo or set AVATELIER_KIMODO_EXE");
        Poco::Process::Args args{"--mcp", "--eve", model.string(), "--out", out.string(), "--device", device};
        try
        {
            child = std::make_unique<Child>(exe.string(), args, root.string());
        }
        catch (const Poco::Exception &)
        {
            throw std::runtime_error("Cannot start avatelier_kimodo");
        }
        rpc("initialize",
            object({{"protocolVersion", std::string("2025-06-18")},
                    {"capabilities", object({})},
                    {"clientInfo", object({{"name", std::string("Avatelier")}, {"version", std::string("1")}})}}),
            true);
        rpc("notifications/initialized", object({}), false);
    }
    Var rpc(const std::string &method, Var params, bool wait)
    {
        auto message = object({{"jsonrpc", std::string("2.0")}, {"method", method}, {"params", std::move(params)}});
        if (wait)
            message->set("id", Poco::Int64(++sequence));
        // Join before the child handle can be reset. Killing the worker unblocks both pipes.
        auto deadline =
            std::chrono::steady_clock::now() + std::chrono::seconds(seconds_setting("AVATELIER_KIMODO_TIMEOUT", 120));
        Job *job = current;
        std::atomic_bool expired{false};
        // Apple libc++ on macOS 15 lacks jthread and stop_token.
        struct Watchdog
        {
            std::mutex mutex;
            std::condition_variable signal;
            bool stopped = false;
            std::thread worker;

            ~Watchdog()
            {
                if (!worker.joinable())
                    return;
                {
                    std::lock_guard lock(mutex);
                    stopped = true;
                }
                signal.notify_one();
                worker.join();
            }
        } watchdog;
        watchdog.worker = std::thread([&] {
            std::unique_lock lock(watchdog.mutex);
            while (!watchdog.stopped)
            {
                if ((job && job->cancelled) || std::chrono::steady_clock::now() >= deadline)
                {
                    expired = true;
                    try
                    {
                        Poco::Process::kill(child->handle);
                    }
                    catch (const Poco::Exception &)
                    {
                    }
                    return;
                }
                watchdog.signal.wait_for(lock, 20ms, [&] { return watchdog.stopped; });
            }
        });
        try
        {
            write_line(dump(message));
            if (!wait)
                return Var();
            std::string line;
            if (!std::getline(child->reader, line))
                throw std::runtime_error("Native Kimodo exited. Check the model and Vulkan device.");
            Var reply = parse_json(line);
            const auto fields = as_object(reply);
            const auto id = fields && fields->has("id") ? fields->get("id") : Var();
            if (!fields || !id.isInteger() || id.convert<Poco::Int64>() != sequence || !fields->has("result"))
                throw std::runtime_error(protocol_error(reply));
            return reply;
        }
        catch (...)
        {
            if (expired)
                throw std::runtime_error("Kimodo timeout. Check Vulkan or increase AVATELIER_KIMODO_TIMEOUT.");
            throw;
        }
    }
    static std::string protocol_error(const Var &reply)
    {
        if (const auto fields = as_object(reply); fields && fields->has("error"))
            if (const auto error = as_object(fields->get("error"));
                error && error->has("message") && error->get("message").isString())
                return "Native Kimodo protocol error: " + error->get("message").convert<std::string>();
        return "Native Kimodo protocol error";
    }
    void write_line(const std::string &line)
    {
        const std::string data = line + "\n";
        int sent = 0;
        try
        {
            while (sent < static_cast<int>(data.size()))
            {
                const int wrote = child->in.writeBytes(data.data() + sent, static_cast<int>(data.size()) - sent);
                if (wrote <= 0)
                    break;
                sent += wrote;
            }
        }
        catch (const Poco::Exception &)
        {
            sent = -1;
        }
        if (sent != static_cast<int>(data.size()))
            throw std::runtime_error("Native Kimodo exited. Check the model and Vulkan device.");
    }
    void close()
    {
        if (!child)
            return;
        try
        {
            child->in.close(Poco::Pipe::CLOSE_WRITE);
        }
        catch (const Poco::Exception &)
        {
        }
        try
        {
            if (Poco::Process::isRunning(child->handle))
            {
                Poco::Process::kill(child->handle);
                Poco::Process::wait(child->handle);
            }
        }
        catch (const Poco::Exception &)
        {
        }
        record_model(Var());
        child.reset();
    }
};

Var parse_studio(const std::filesystem::path &reply);

// Serialize publishers through cleanup. Studio may consume the inbox between
// reading its owner and removing a cancelled request. OS locks survive neither
// process exit nor a crash and do not block Studio's own polling.
class StudioLease
{
#ifdef _WIN32
    HANDLE file;
#else
    int file;
#endif
  public:
    explicit StudioLease(const std::filesystem::path &path)
    {
#ifdef _WIN32
        file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (file == INVALID_HANDLE_VALUE)
        {
            if (GetLastError() == ERROR_SHARING_VIOLATION)
                throw std::runtime_error("Studio busy with another request");
            throw std::runtime_error("Cannot open Studio lock file");
        }
#else
        file = ::open(path.c_str(), O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
        if (file < 0)
            throw std::runtime_error("Cannot open Studio lock file");
        if (::flock(file, LOCK_EX | LOCK_NB) != 0)
        {
            ::close(file);
            throw std::runtime_error("Studio busy with another request");
        }
#endif
    }
    StudioLease(const StudioLease &) = delete;
    StudioLease &operator=(const StudioLease &) = delete;
    ~StudioLease()
    {
#ifdef _WIN32
        CloseHandle(file);
#else
        ::close(file);
#endif
    }
};
Var studio(const std::filesystem::path &, const std::string &, bool = false, std::array<double, 3> = {},
           int argument = 0, std::filesystem::path *capturePath = nullptr);
Var gravity(const std::filesystem::path &root, const Var &arguments)
{
    const auto fields = as_object(arguments);
    if (!fields)
        throw std::runtime_error("Expected an object");
    for (const auto &field : *fields)
        if (field.first != "action" && field.first != "gravity" && field.first != "select_female")
            throw std::runtime_error("Unknown argument " + field.first);
    std::string action = "status";
    if (fields->has("action"))
    {
        const auto value = fields->get("action");
        if (!value.isString())
            throw std::runtime_error("Invalid action");
        action = value.convert<std::string>();
    }
    if (action != "status" && action != "enable" && action != "disable" && action != "reset")
        throw std::runtime_error("Invalid action");
    const bool select_present = fields->has("select_female");
    if (select_present && !fields->get("select_female").isBoolean())
        throw std::runtime_error("select_female must be a boolean");
    const bool select = select_present && fields->get("select_female").convert<bool>();
    const bool gravity_present = fields->has("gravity");
    if (action != "enable" && (select || gravity_present))
        throw std::runtime_error("gravity and select_female require action=enable");
    std::array<double, 3> acceleration{0, -9810, 0};
    if (gravity_present)
    {
        const auto gravity_value = as_array(fields->get("gravity"));
        if (!gravity_value || gravity_value->size() != 3 || !finite_number(gravity_value->get(0)) ||
            !finite_number(gravity_value->get(1)) || !finite_number(gravity_value->get(2)))
            throw std::runtime_error("gravity must be three finite numbers");
        for (int n = 0; n < 3; ++n)
            acceleration[static_cast<std::size_t>(n)] = gravity_value->get(static_cast<unsigned>(n)).convert<double>();
    }
    if (std::hypot(acceleration[0], acceleration[1], acceleration[2]) > 30000)
        throw std::runtime_error("Maximum gravity magnitude is 30000 mm/s^2");
    return studio(root, action, select, acceleration);
}
Var studio(const std::filesystem::path &root, const std::string &action, bool select,
           std::array<double, 3> acceleration, int argument, std::filesystem::path *capturePath)
{
    namespace fs = std::filesystem;
    fs::path folder = root / "build" / "studio";
    if (const auto override_folder = environment("AVATELIER_STUDIO"))
        folder = *override_folder;
    std::error_code error;
    if (!fs::is_regular_file(folder / "studio.exe", error) && !fs::is_regular_file(folder / "eve.exe", error))
        throw std::runtime_error("Build and open Avatelier Studio first");
    StudioLease lease(folder / "mcp.lock");
    const std::string key = hex_key();
    if (capturePath)
        *capturePath = fs::absolute(folder / ("viewport-" + key + ".png")).lexically_normal();
    const auto request = folder / "gravity.request";
    const auto temporary = folder / ("gravity-" + key + ".in");
    const auto reply = folder / ("gravity-" + key + ".reply");
    struct Cleanup
    {
        fs::path temporary, reply, request;
        std::string key;
        ~Cleanup()
        {
            std::error_code ignore;
            fs::remove(temporary, ignore);
            fs::remove(reply, ignore);
            if (!fs::is_regular_file(request, ignore))
                return;
            std::ifstream existing(request);
            std::string owner;
            existing >> owner;
            existing.close();
            if (owner == key)
                fs::remove(request, ignore);
        }
    } cleanup{temporary, reply, request, key};
    const double expires =
        std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() + 10;
    {
        std::ofstream file(temporary, std::ios::binary);
        file.imbue(std::locale::classic());
        file << key << ' ' << std::fixed;
        file.precision(3);
        file << expires << ' ' << action << ' ' << (select ? 1 : 0) << ' ' << acceleration[0] << ' ' << acceleration[1]
             << ' ' << acceleration[2] << ' ' << argument;
        file.close();
        if (!file)
            throw std::runtime_error("Cannot write the Studio gravity request");
    }
    // Publish a complete file without replacing another client’s pending request.
    fs::create_hard_link(temporary, request, error);
    if (error == std::errc::file_exists)
        throw std::runtime_error("Studio busy with another request");
    if (error)
        throw std::runtime_error("Cannot publish Studio request: " + error.message());
    progress(2, "Waiting for Studio");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (current && current->cancelled)
            throw std::runtime_error("Cancelled");
        if (fs::is_regular_file(reply))
        {
            auto result = parse_studio(reply);
            auto fields = as_object(result);
            if (!fields || (fields->has("blocks") && action != "status" && action != "enable" && action != "disable" &&
                            action != "reset"))
                throw std::runtime_error("Rebuild Studio to support motion commands");
            return result;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    throw std::runtime_error(
        "No Studio viewport response. Open studio.exe, exit painting or hand mode, and check AVATELIER_STUDIO.");
}

Var parse_studio(const std::filesystem::path &reply)
{
    std::ifstream file(reply);
    std::string header;
    if (!std::getline(file, header))
        throw std::runtime_error("Empty Studio reply");
    if (header.starts_with("error "))
        throw std::runtime_error(header.substr(6));
    if (header.starts_with("{"))
        return parse_json(header);
    std::istringstream tokens(header);
    std::string female, enabled, active, frames, gx, gy, gz, peak, extra;
    if (!(tokens >> female >> enabled >> active >> frames >> gx >> gy >> gz >> peak) || tokens >> extra)
        throw std::runtime_error("Malformed Studio reply");
    auto flag = [](const std::string &token) {
        if (token == "1" || token == "true")
            return true;
        if (token == "0" || token == "false")
            return false;
        throw std::runtime_error("Malformed Studio reply");
    };
    Array blocks = array();
    std::string row;
    while (std::getline(file, row))
    {
        if (row.rfind("error ", 0) == 0)
            throw std::runtime_error(row.substr(6));
        if (row.empty())
            continue;
        std::istringstream cells(row);
        std::string name, nodes, tets, dx, dy, dz, volume;
        if (!(cells >> name >> nodes >> tets >> dx >> dy >> dz >> volume))
            throw std::runtime_error("Malformed Studio reply");
        blocks->add(object({{"name", name},
                            {"nodes", Poco::Int64(std::stoll(nodes))},
                            {"tets", Poco::Int64(std::stoll(tets))},
                            {"dx_mm", std::stod(dx)},
                            {"dy_mm", std::stod(dy)},
                            {"dz_mm", std::stod(dz)},
                            {"volume_error", std::stod(volume)}}));
    }
    return object({{"female", flag(female)},
                   {"enabled", flag(enabled)},
                   {"active", flag(active)},
                   {"mesh_peak_mm", std::stod(peak)},
                   {"frames", Poco::Int64(std::stoll(frames))},
                   {"gravity", array({std::stod(gx), std::stod(gy), std::stod(gz)})},
                   {"blocks", blocks}});
}

Array tools()
{
    auto kimodo = parse_json(km::toolSchema);
    auto gravity_tool = parse_json(R"json({
        "name":"avatelier_simulate_gravity",
        "description":"Control live Avatelier Studio chest and glute dynamics on the displayed character. enable accepts XYZ world acceleration in mm/s^2. Requires an open Studio body viewport.",
        "inputSchema":{"type":"object","additionalProperties":false,"properties":{
            "action":{"type":"string","enum":["status","enable","disable","reset"],"default":"status"},
            "gravity":{"type":"array","minItems":3,"maxItems":3,"items":{"type":"number"}},
            "select_female":{"type":"boolean","default":false}
        }}
    })json");
    using Shape = std::initializer_list<std::pair<std::string, std::string>>;
    auto output = [](Shape fields) {
        auto properties = object();
        auto required = array();
        for (auto &[key, type] : fields)
        {
            properties->set(key, object({{"type", type}}));
            required->add(key);
        }
        return object({{"type", std::string("object")}, {"properties", properties}, {"required", required}});
    };
    as_object(gravity_tool)
        ->set("outputSchema",
              output({{"enabled", "boolean"}, {"active", "boolean"}, {"gravity", "array"}, {"blocks", "array"}}));
    auto list = array({gravity_tool, kimodo});
    auto add = [&](std::string name, std::string description, bool readOnly, Shape result,
                   std::string schema = R"({"type":"object","additionalProperties":false})") {
        list->add(
            object({{"name", "avatelier_" + name},
                    {"description", description},
                    {"inputSchema", parse_json(schema)},
                    {"annotations", object({{"readOnlyHint", readOnly},
                                            {"destructiveHint", name == "archive_motion" || name == "load_motion"}})},
                    {"outputSchema", output(result)}}));
    };
    const std::string clip =
        R"({"type":"object","additionalProperties":false,"required":["id"],"properties":{"id":{"type":"integer","minimum":0,"maximum":2147483647}}})";
    const Shape state = {{"frame", "integer"}, {"frames", "integer"}, {"playing", "boolean"}, {"loop", "boolean"}};
    add("status",
        "Check this server's task count, model configuration and Studio installation without waiting for the GPU.",
        true,
        {{"outstanding", "integer"},
         {"modelLoaded", "boolean"},
         {"gpu", "string"},
         {"studioInstalled", "boolean"},
         {"modelDirectoryExists", "boolean"},
         {"deviceFilter", "string"}});
    add("kimodo_warmup", "Load the GPU model without generating a motion.", false,
        {{"gpu", "string"}, {"residentBytes", "integer"}});
    add("list_motions", "List completed Kimodo clips with numeric IDs, CSV and NPZ paths.", true,
        {{"motions", "array"}});
    add("get_character", "Read the current Studio character and skinning matrices.", true,
        {{"female", "boolean"}, {"heightCm", "integer"}, {"skinMatricesColumnMajor", "array"}});
    add("capture_viewport", "Save a local Studio PNG. Set inline_image to include an MCP image up to 4 MiB.", false,
        {{"png", "string"}, {"imageIncluded", "boolean"}},
        R"({"type":"object","additionalProperties":false,"properties":{"inline_image":{"type":"boolean","default":false}}})");
    add("export_motion", "Save the current Studio motion including edits to a new CSV.", false, {{"csv", "string"}});
    add("archive_motion", "Move a completed clip out of the active list into build/mcp-archive, preserving all files.",
        false, {{"archive", "string"}}, clip);
    add("load_motion", "Open a completed Kimodo clip by numeric ID in Studio. Refuses unsaved edits.", false, state,
        clip);
    add("control_playback", "Control the Studio motion tab. Seek uses a zero-based frame.", false, state,
        R"({"type":"object","additionalProperties":false,"required":["action"],"properties":{"action":{"type":"string","enum":["play","pause","seek","loop_on","loop_off"]},"frame":{"type":"integer","minimum":0,"maximum":4947}},"if":{"properties":{"action":{"const":"seek"}}},"then":{"required":["frame"]},"else":{"not":{"required":["frame"]}}})");
    return list;
}

std::string utf8_path(const std::filesystem::path &path)
{
    auto bytes = path.u8string();
    return std::string(bytes.begin(), bytes.end());
}

Var capture_viewport(const std::filesystem::path &root, const Var &args)
{
    namespace fs = std::filesystem;
    auto fields = as_object(args);
    if (!fields || (fields->size() && (fields->size() != 1 || !fields->get("inline_image").isBoolean())))
        throw std::runtime_error("Expected optional boolean inline_image");
    const bool requested = fields->optValue<bool>("inline_image", false);
    fs::path path;
    auto data = as_object(studio(root, "capture_viewport", false, {}, 0, &path));
    // Only open the file named by this request's random key, never a path supplied by the reply.
    const auto reported = data ? data->optValue<std::string>("png", "") : std::string{};
    if (fs::path(std::u8string(reported.begin(), reported.end())).lexically_normal() != path)
        throw std::runtime_error("Unexpected Studio screenshot path");
    data->set("imageIncluded", false);
    if (!requested)
        return tool_result(data);
    if (fs::is_symlink(path) || !fs::is_regular_file(path))
        throw std::runtime_error("Studio screenshot is unavailable");
    const auto size = fs::file_size(path);
    if (size > 4 * 1024 * 1024)
    {
        data->set("imageOmitted", std::string("PNG exceeds 4 MiB"));
        return tool_result(data);
    }
    std::string bytes(static_cast<size_t>(size), '\0');
    std::ifstream file(path, std::ios::binary);
    if (!file.read(bytes.data(), static_cast<std::streamsize>(size)) || !bytes.starts_with("\x89PNG\r\n\x1a\n"))
        throw std::runtime_error("Invalid Studio PNG");
    std::ostringstream encoded;
    Poco::Base64Encoder encoder(encoded);
    encoder.rdbuf()->setLineLength(0);
    encoder.write(bytes.data(), static_cast<std::streamsize>(size));
    if (encoder.close() != 0)
        throw std::runtime_error("Cannot encode Studio PNG");
    data->set("imageIncluded", true);
    auto result = as_object(tool_result(data));
    as_array(result->get("content"))->add(object({{"type", std::string("image")},
                                                 {"mimeType", std::string("image/png")}, {"data", encoded.str()}}));
    return result;
}

Var extra_tool(const std::string &name, const Var &args, const std::filesystem::path &root, Kimodo &kimodo)
{
    namespace fs = std::filesystem;
    auto fields = as_object(args);
    if (!fields)
        throw std::runtime_error("Expected an object");
    auto number = [&](const std::string &key, int max) {
        auto v = fields->get(key);
        if (!v.isInteger() || v.isBoolean() || v.convert<double>() < 0 || v.convert<double>() > max)
            throw std::runtime_error("Invalid " + key);
        return v.convert<int>();
    };
    if (name == "avatelier_archive_motion")
    {
        if (fields->size() != 1)
            throw std::runtime_error("Expected clip id");
        auto key = "kimodo-" + std::to_string(number("id", 2147483647));
        auto dir = root / "build" / "mcp-results";
        auto clip = dir / key;
        auto archive = root / "build" / "mcp-archive";
        if (fs::is_symlink(dir) || fs::is_symlink(clip) || fs::is_symlink(archive) ||
            !fs::is_regular_file(clip / "motion.csv") || !fs::is_regular_file(clip / "motion.npz"))
            throw std::runtime_error("Expected a completed local clip");
        fs::create_directories(archive);
        auto target = archive / (key + "-" + hex_key());
        fs::rename(clip, target);
        return object({{"archive", utf8_path(target)}});
    }
    if (name == "avatelier_load_motion")
    {
        if (fields->size() != 1)
            throw std::runtime_error("Expected clip id");
        return studio(root, "load", false, {}, number("id", 2147483647));
    }
    if (name == "avatelier_control_playback")
    {
        auto action = fields->get("action");
        if (!action.isString())
            throw std::runtime_error("Expected playback action");
        auto op = action.convert<std::string>();
        if (op != "play" && op != "pause" && op != "loop_on" && op != "loop_off" && op != "seek")
            throw std::runtime_error("Invalid playback action");
        if (fields->size() != (op == "seek" ? 2 : 1))
            throw std::runtime_error("Only seek requires frame");
        return studio(root, op, false, {}, op == "seek" ? number("frame", 4947) : 0);
    }
    if (fields->size())
        throw std::runtime_error("Expected no arguments");
    if (name == "avatelier_status")
    {
        fs::path folder = environment("AVATELIER_STUDIO").value_or((root / "build" / "studio").string());
        std::unique_lock lock(modelMutex);
        auto loaded = resident;
        auto device = gpuName;
        lock.unlock();
        return object(
            {{"outstanding", outstanding.load()},
             {"modelLoaded", loaded},
             {"gpu", device},
             {"deviceFilter", environment("AVATELIER_KIMODO_DEVICE").value_or("R9700")},
             {"modelDirectoryExists",
              fs::is_directory(environment("AVATELIER_KIMODO_MODEL").value_or((root / "data" / "kimodo").string()))},
             {"studioInstalled", fs::is_regular_file(folder / "eve.exe")}});
    }
    if (name == "avatelier_kimodo_warmup")
        return kimodo.warmup(root);
    if (name == "avatelier_list_motions")
    {
        auto clips = array();
        auto dir = root / "build" / "mcp-results";
        if (fs::is_directory(dir))
            for (auto &entry : fs::directory_iterator(dir))
            {
                auto path = entry.path();
                auto key = path.filename().string();
                if (!key.starts_with("kimodo-") || key.size() <= 7 || key.size() > 17 ||
                    key.find_first_not_of("0123456789", 7) != std::string::npos)
                    continue;
                auto id = std::stoll(key.substr(7));
                if (id > 2147483647 || std::to_string(id) != key.substr(7) || fs::is_symlink(path) ||
                    !fs::is_regular_file(path / "motion.csv") || !fs::is_regular_file(path / "motion.npz"))
                    continue;
                clips->add(object({{"id", int(id)},
                                   {"csv", utf8_path(path / "motion.csv")},
                                   {"npz", utf8_path(path / "motion.npz")}}));
            }
        return object({{"motions", clips}});
    }
    if (name == "avatelier_get_character" || name == "avatelier_export_motion")
        return studio(root, name.substr(10));
    return {};
}
std::optional<std::string> handle(const Object &request, bool &initialized, Kimodo &kimodo,
                                  const std::filesystem::path &root)
{
    auto reply = object({{"jsonrpc", std::string("2.0")}, {"id", Var()}});
    auto fail = [&](int code, const std::string &message) {
        reply->set("error", object({{"code", code}, {"message", message}}));
    };
    try
    {
        if (!request || !request->has("method") || !request->get("method").isString() || !request->has("jsonrpc") ||
            !request->get("jsonrpc").isString() || request->get("jsonrpc").convert<std::string>() != "2.0")
            fail(-32600, "Invalid request");
        else if (!request->has("id"))
            return std::nullopt;
        else
        {
            reply->set("id", request->get("id"));
            const std::string method = request->get("method").convert<std::string>();
            auto params = request->has("params") ? as_object(request->get("params")) : Object{};
            if (!params)
                params = object();
            if (method == "initialize")
            {
                std::string version = "2025-06-18";
                if (params->has("protocolVersion") && params->get("protocolVersion").isString())
                    version = params->get("protocolVersion").convert<std::string>();
                if (version != "2024-11-05" && version != "2025-03-26" && version != "2025-11-25")
                    version = "2025-06-18";
                reply->set("result", object({{"protocolVersion", version},
                                             {"capabilities", object({{"tools", object({})}})},
                                             {"serverInfo", object({{"name", std::string("Avatelier")},
                                                                    {"version", std::string(AVATELIER_VERSION)}})}}));
                initialized = true;
            }
            else if (method == "ping")
                reply->set("result", object());
            else if (!initialized)
                fail(-32002, "Initialize first");
            else if (method == "tools/list")
                reply->set("result", object({{"tools", tools()}}));
            else if (method == "tools/call")
            {
                const auto name = params->has("name") ? params->get("name") : Var();
                Var arguments = params->has("arguments") ? params->get("arguments") : Var(object());
                try
                {
                    if (!name.isString())
                        fail(-32602, "Unknown tool");
                    else if (name.convert<std::string>() == "avatelier_kimodo_generate")
                        reply->set("result", tool_result(kimodo.generate(root, arguments)));
                    else if (name.convert<std::string>() == "avatelier_simulate_gravity")
                        reply->set("result", tool_result(gravity(root, arguments)));
                    else if (name.convert<std::string>() == "avatelier_capture_viewport")
                        reply->set("result", capture_viewport(root, arguments));
                    else if (auto data = extra_tool(name.convert<std::string>(), arguments, root, kimodo);
                             !data.isEmpty())
                        reply->set("result", tool_result(data));
                    else
                        fail(-32602, "Unknown tool");
                }
                catch (const std::exception &error)
                {
                    reply->set("result", tool_result(std::string(error.what()), true));
                }
            }
            else
                fail(-32601, "Method not found");
        }
    }
    catch (const std::exception &)
    {
        fail(-32700, "Parse error");
    }
    return dump(reply);
}

class Lane
{
    const std::filesystem::path root;
    Kimodo kimodo;
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<std::shared_ptr<Job>> queue;
    std::map<std::string, std::shared_ptr<Job>> jobs;
    bool stopping = false;
    std::thread worker;
    void run()
    {
        bool initialized = true;
        std::unique_lock lock(mutex);
        while (true)
        {
            if (!ready.wait_for(lock, std::chrono::seconds(seconds_setting("AVATELIER_KIMODO_IDLE", 600)),
                                [&] { return stopping || !queue.empty(); }))
            {
                lock.unlock();
                kimodo.release();
                lock.lock();
                continue;
            }
            if (stopping)
                return;
            auto job = queue.front();
            queue.pop_front();
            lock.unlock();
            current = job.get();
            if (!job->cancelled)
            {
                progress(1, "Running");
                auto reply = handle(job->request, initialized, kimodo, root);
                lock.lock();
                if (!job->cancelled && reply)
                {
                    progress(3, "Finished");
                    emit(*reply);
                }
                lock.unlock();
            }
            current = nullptr;
            lock.lock();
            jobs.erase(job->id);
            --outstanding;
        }
    }

  public:
    explicit Lane(std::filesystem::path path) : root(std::move(path)), worker([this] { run(); })
    {
    }
    ~Lane()
    {
        {
            std::lock_guard lock(mutex);
            stopping = true;
            for (auto &[key, job] : jobs)
                job->cancelled = true;
        }
        ready.notify_one();
        worker.join();
    }
    void cancel(const std::string &id)
    {
        std::lock_guard lock(mutex);
        if (auto it = jobs.find(id); it != jobs.end())
            it->second->cancelled = true;
    }
    void submit(const Object &request, const Var &id, const Object &params)
    {
        auto job = std::make_shared<Job>();
        job->request = request;
        job->id = dump(id);
        if (auto meta = as_object(params->get("_meta")))
        {
            auto token = meta->get("progressToken");
            if (token.isString() || token.isInteger())
                job->token = token;
        }
        std::lock_guard lock(mutex);
        if (jobs.size() >= 32 || jobs.contains(job->id))
        {
            emit(dump(object({{"jsonrpc", std::string("2.0")},
                              {"id", id},
                              {"error", object({{"code", -32000},
                                                {"message", std::string("Queue full or duplicate request ID")}})}})));
            return;
        }
        ++outstanding;
        jobs.emplace(job->id, job);
        queue.push_back(job);
        ready.notify_one();
    }
};
}

int run_mcp()
{
#if defined(_WIN32)
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#else
    std::signal(SIGPIPE, SIG_IGN);
#endif
    const auto root = repository();
    Kimodo kimodo;
    Lane gpu(root), studioLane(root), files(root);
    // Reject unknown tools synchronously, even when the Studio queue is busy.
    std::set<std::string> registered;
    const auto catalog = tools();
    for (unsigned i = 0; i < catalog->size(); ++i)
        registered.insert(as_object(catalog->get(i))->getValue<std::string>("name"));
    bool initialized = false;
    std::string line;
    while (std::getline(std::cin, line))
    {
        if (line.empty())
            continue;
        Object req;
        try
        {
            req = as_object(parse_json(line));
        }
        catch (const std::exception &)
        {
            emit(R"({"jsonrpc":"2.0","id":null,"error":{"code":-32700,"message":"Parse error"}})");
            continue;
        }
        if (initialized && req && req->get("jsonrpc").isString() &&
            req->get("jsonrpc").convert<std::string>() == "2.0" && req->get("method").isString())
        {
            auto method = req->get("method").convert<std::string>();
            auto params = as_object(req->get("params"));
            if (params && method == "notifications/cancelled" && !req->has("id"))
            {
                auto key = dump(params->get("requestId"));
                gpu.cancel(key);
                studioLane.cancel(key);
                files.cancel(key);
                continue;
            }
            if (params && method == "tools/call" && req->has("id") && params->get("name").isString())
            {
                auto name = params->get("name").convert<std::string>();
                if (name != "avatelier_status" && registered.contains(name))
                {
                    auto &lane = name.starts_with("avatelier_kimodo_") ? gpu
                                 : (name == "avatelier_list_motions" || name == "avatelier_archive_motion")
                                     ? files
                                     : studioLane;
                    lane.submit(req, req->get("id"), params);
                    continue;
                }
            }
        }
        if (auto reply = handle(req, initialized, kimodo, root))
            emit(*reply);
    }
    return 0;
}
