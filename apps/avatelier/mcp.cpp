#include "commands.hpp"
#include "avatelier/body/recipe.hpp"
#include "avatelier/garment/inspect.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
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
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#endif

namespace {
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
    auto content = object({{"type", std::string("text")},
                            {"text", error ? value.convert<std::string>() : dump(value)}});
    auto result = object({{"content", array({content})}, {"isError", error}});
    if (!error)
        result->set("structuredContent", value);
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

class Kimodo
{
public:
    ~Kimodo() { close(); }
    Var generate(const std::filesystem::path &root, const Var &arguments)
    {
        validate(arguments);
        Var reply;
        try
        {
            ensure(root);
            reply = rpc("tools/call",
                        object({{"name", std::string("avatelier_kimodo_generate")}, {"arguments", call_arguments(arguments)}}),
                        true);
        }
        catch (const std::runtime_error &)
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
        return result->get("structuredContent");
    }

private:
    struct Child
    {
        Poco::Pipe in;
        Poco::Pipe out;
        Poco::ProcessHandle handle;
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
        const std::string device = environment("AVATELIER_KIMODO_DEVICE").value_or("R9700");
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
        write_line(dump(message));
        if (!wait)
            return Var();
        const auto line = read_line();
        if (!line)
            throw std::runtime_error("Native Kimodo exited. Check the model and Vulkan device.");
        Var reply = parse_json(*line);
        const auto fields = as_object(reply);
        const auto id = fields && fields->has("id") ? fields->get("id") : Var();
        if (!fields || !id.isInteger() || id.convert<Poco::Int64>() != sequence || !fields->has("result"))
            throw std::runtime_error(protocol_error(reply));
        return reply;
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
    std::optional<std::string> read_line()
    {
        std::string line;
        char ch = 0;
        while (true)
        {
            int got = 0;
            try
            {
                got = child->out.readBytes(&ch, 1);
            }
            catch (const Poco::Exception &)
            {
                got = 0;
            }
            if (got <= 0)
                return line.empty() ? std::optional<std::string>{} : std::optional<std::string>{line};
            if (ch == '\n')
                return line;
            if (ch != '\r')
                line.push_back(ch);
        }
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
        child.reset();
    }
};

Var parse_studio(const std::filesystem::path &reply);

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
    namespace fs = std::filesystem;
    fs::path folder = root / "build" / "studio";
    if (const auto override_folder = environment("AVATELIER_STUDIO"))
        folder = *override_folder;
    std::error_code error;
    if (!fs::is_regular_file(folder / "studio.exe", error) && !fs::is_regular_file(folder / "eve.exe", error))
        throw std::runtime_error("Build and open Avatelier Studio first");
    const std::string key = hex_key();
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
            std::ifstream existing(request);
            std::string owner;
            existing >> owner;
            if (owner == key)
                fs::remove(request, ignore);
        }
    } cleanup{temporary, reply, request, key};
    const double expires = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() + 10;
    {
        std::ofstream file(temporary, std::ios::binary);
        file.imbue(std::locale::classic());
        file << key << ' ' << std::fixed;
        file.precision(3);
        file << expires << ' ' << action << ' ' << (select ? 1 : 0) << ' ' << acceleration[0] << ' ' << acceleration[1] << ' '
             << acceleration[2];
        if (!file)
            throw std::runtime_error("Cannot write the Studio gravity request");
    }
    fs::rename(temporary, request, error);
    if (error)
        throw std::runtime_error("Studio busy with another gravity request");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (fs::is_regular_file(reply))
            return parse_studio(reply);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    throw std::runtime_error("No Studio viewport response. Open studio.exe, exit painting or hand mode, and check AVATELIER_STUDIO.");
}

Var parse_studio(const std::filesystem::path &reply)
{
    std::ifstream file(reply);
    std::string header;
    if (!std::getline(file, header))
        throw std::runtime_error("Empty Studio reply");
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

std::string read_text_file(const std::filesystem::path &path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
        throw std::runtime_error("cannot open file");
    std::ostringstream text;
    text << input.rdbuf();
    if (text.str().size() > 262144)
        throw std::runtime_error("file exceeds 256 KiB");
    return text.str();
}

avatelier::AuthorRecipe recipe_from_args(const Var &arguments, bool require_pattern)
{
    const auto fields = as_object(arguments);
    if (!fields)
        throw std::runtime_error("Expected an object");
    for (const auto &field : *fields)
        if (field.first != "preset" && field.first != "height" && field.first != "shoulder" && field.first != "chest" &&
            field.first != "waist" && field.first != "hip" && field.first != "pattern" && field.first != "revision")
            throw std::runtime_error("Unknown argument " + field.first);
    avatelier::AuthorRecipe recipe;
    if (fields->has("preset"))
    {
        if (!fields->get("preset").isString())
            throw std::runtime_error("Expected a preset string");
        recipe.preset = fields->get("preset").convert<std::string>();
        if (recipe.preset == "male")
            recipe.body = avatelier::male_recipe();
        else if (recipe.preset == "female")
            recipe.body = avatelier::female_recipe();
        else if (recipe.preset != "neutral")
            throw std::runtime_error("Unknown preset");
    }
    auto apply = [&](const char *key, double &slot) {
        if (!fields->has(key))
            return;
        if (!finite_number(fields->get(key)))
            throw std::runtime_error(std::string("Invalid number for ") + key);
        slot = fields->get(key).convert<double>();
    };
    apply("height", recipe.body.dimensions.height_mm);
    apply("shoulder", recipe.body.dimensions.shoulder_mm);
    apply("chest", recipe.body.dimensions.chest_mm);
    apply("waist", recipe.body.dimensions.waist_mm);
    apply("hip", recipe.body.dimensions.hip_mm);
    if (fields->has("revision"))
    {
        if (!fields->get("revision").isInteger())
            throw std::runtime_error("Invalid integer for revision");
        const auto revision = fields->get("revision").convert<Poco::Int64>();
        if (revision < 1)
            throw std::runtime_error("Invalid integer for revision");
        recipe.revision = static_cast<std::uint64_t>(revision);
    }
    if (fields->has("pattern"))
    {
        if (!fields->get("pattern").isString())
            throw std::runtime_error("Expected a pattern path");
        recipe.pattern = fields->get("pattern").convert<std::string>();
    }
    if (require_pattern && recipe.pattern.empty())
        throw std::runtime_error("Expected a pattern path");
    return recipe;
}

Var inspect_payload(const Var &arguments, bool measurements_only, bool garment_only)
{
    const auto recipe = recipe_from_args(arguments, garment_only);
    if (garment_only)
        return parse_json(avatelier::outfit_json(avatelier::inspect_outfit(read_text_file(recipe.pattern), recipe, recipe.revision)));
    auto payload = parse_json(avatelier::inspect_json(recipe));
    if (measurements_only)
    {
        const auto object_value = as_object(payload);
        return object({{"ok", true},
                       {"revision", Poco::UInt64(recipe.revision)},
                       {"unit", std::string("mm")},
                       {"measurements", object_value->get("measurements")}});
    }
    if (!recipe.pattern.empty())
    {
        auto object_value = as_object(payload);
        object_value->set("outfit", parse_json(avatelier::outfit_json(
                                         avatelier::inspect_outfit(read_text_file(recipe.pattern), recipe, recipe.revision))));
        return object_value;
    }
    return payload;
}

Array tools()
{
    auto kimodo = parse_json(R"json({
        "name":"avatelier_kimodo_generate",
        "description":"Generate 30 fps SOMA motion from text using native EVEngine Vulkan. Returns local NPZ and retargeted CSV paths. The first request loads GPU weights.",
        "inputSchema":{"type":"object","additionalProperties":false,"required":["prompt"],"properties":{
            "prompt":{"type":"string","minLength":1,"maxLength":8192,"description":"Motion description, preferably in English"},
            "frames":{"type":"integer","minimum":2,"maximum":4948,"default":90},
            "steps":{"type":"integer","minimum":2,"maximum":1000,"default":20},
            "seed":{"type":"integer","minimum":0,"maximum":4294967295,"default":42}
        }}
    })json");
    auto gravity_tool = parse_json(R"json({
        "name":"avatelier_simulate_gravity",
        "description":"Control live Avatelier Studio chest and glute dynamics on the displayed character. enable accepts XYZ world acceleration in mm/s^2. Requires an open Studio body viewport.",
        "inputSchema":{"type":"object","additionalProperties":false,"properties":{
            "action":{"type":"string","enum":["status","enable","disable","reset"],"default":"status"},
            "gravity":{"type":"array","minItems":3,"maxItems":3,"items":{"type":"number"}},
            "select_female":{"type":"boolean","default":false}
        }}
    })json");
    auto inspect_tool = parse_json(R"json({
        "name":"avatelier_inspect",
        "description":"Read the named measurement catalog, pins and optional garment report for one body. This tool does not change a recipe.",
        "inputSchema":{"type":"object","additionalProperties":false,"properties":{
            "preset":{"type":"string","enum":["neutral","male","female"]},
            "height":{"type":"number"},"shoulder":{"type":"number"},"chest":{"type":"number"},
            "waist":{"type":"number"},"hip":{"type":"number"},
            "pattern":{"type":"string","description":"Pattern 1 file compiled against the same body"},
            "revision":{"type":"integer","minimum":1}
        }}
    })json");
    auto measurements_tool = parse_json(R"json({
        "name":"avatelier_measurements",
        "description":"Return named millimetre readings with target, measured value, residual, space and definition.",
        "inputSchema":{"type":"object","additionalProperties":false,"properties":{
            "preset":{"type":"string","enum":["neutral","male","female"]},
            "height":{"type":"number"},"shoulder":{"type":"number"},"chest":{"type":"number"},
            "waist":{"type":"number"},"hip":{"type":"number"}
        }}
    })json");
    auto garment_tool = parse_json(R"json({
        "name":"avatelier_check_garment",
        "description":"Compile a Pattern 1 file against the supplied body and return the static fit report bound to the revision.",
        "inputSchema":{"type":"object","additionalProperties":false,"required":["pattern"],"properties":{
            "pattern":{"type":"string"},
            "preset":{"type":"string","enum":["neutral","male","female"]},
            "height":{"type":"number"},"shoulder":{"type":"number"},"chest":{"type":"number"},
            "waist":{"type":"number"},"hip":{"type":"number"},
            "revision":{"type":"integer","minimum":1}
        }}
    })json");
    return array({std::move(inspect_tool), std::move(measurements_tool), std::move(garment_tool), std::move(gravity_tool),
                  std::move(kimodo)});
}

std::optional<std::string> handle(const std::string &line, bool &initialized, Kimodo &kimodo, const std::filesystem::path &root)
{
    auto reply = object({{"jsonrpc", std::string("2.0")}, {"id", Var()}});
    auto fail = [&](int code, const std::string &message) {
        reply->set("error", object({{"code", code}, {"message", message}}));
    };
    try
    {
        Var request_value = parse_json(line);
        const auto request = as_object(request_value);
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
                    else if (name.convert<std::string>() == "avatelier_inspect")
                        reply->set("result", tool_result(inspect_payload(arguments, false, false)));
                    else if (name.convert<std::string>() == "avatelier_measurements")
                        reply->set("result", tool_result(inspect_payload(arguments, true, false)));
                    else if (name.convert<std::string>() == "avatelier_check_garment")
                        reply->set("result", tool_result(inspect_payload(arguments, false, true)));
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

std::optional<std::string> read_line(std::FILE *input)
{
    std::string line;
    const int first = std::fgetc(input);
    if (first == EOF)
        return std::nullopt;
    for (int ch = first; ch != EOF && ch != '\n'; ch = std::fgetc(input))
        if (ch != '\r')
            line.push_back(static_cast<char>(ch));
    return line;
}
}

int run_mcp()
{
#if defined(_WIN32)
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    const auto root = repository();
    Kimodo kimodo;
    bool initialized = false;
    while (auto line = read_line(stdin))
    {
        if (line->empty())
            continue;
        if (auto reply = handle(*line, initialized, kimodo, root))
        {
            std::fputs(reply->c_str(), stdout);
            std::fputc('\n', stdout);
            std::fflush(stdout);
        }
    }
    return 0;
}
