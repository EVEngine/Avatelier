#include "commands.hpp"
#include "avatelier/body/recipe.hpp"
#include "avatelier/garment/inspect.hpp"
#include "parse_number.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <CLI11.hpp>
#include <Poco/JSON/Object.h>
#include <Poco/JSON/Parser.h>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace
{
const char inspect_usage[] =
    "usage: avatelier inspect [--recipe file] [--preset male|female] [height shoulder chest waist hip] "
    "[--pattern file] [--revision n]\n"
    "usage: avatelier recipe [--recipe file] [--write file] [--preset male|female] "
    "[height shoulder chest waist hip] [--pin id] [--unpin id] [--fit id mm] [--revision n] [--pattern file]\n";

std::string read_file(const std::string &path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
        throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "cannot open file");
    std::ostringstream text;
    text << input.rdbuf();
    return text.str();
}

double json_number(const Poco::JSON::Object::Ptr &object, const char *key, double fallback)
{
    if (!object || !object->has(key))
        return fallback;
    return object->getValue<double>(key);
}

avatelier::AuthorRecipe load_recipe(const std::string &path)
{
    Poco::JSON::Parser parser;
    const auto root = parser.parse(read_file(path)).extract<Poco::JSON::Object::Ptr>();
    if (!root)
        throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "recipe JSON must be an object");
    avatelier::AuthorRecipe recipe;
    if (root->has("schema"))
        recipe.schema = root->getValue<int>("schema");
    if (recipe.schema != 1)
        throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "unsupported recipe schema");
    if (root->has("revision"))
        recipe.revision = root->getValue<Poco::UInt64>("revision");
    if (root->has("preset") && root->get("preset").isString())
        recipe.preset = root->getValue<std::string>("preset");
    if (recipe.preset == "male")
        recipe.body = avatelier::male_recipe();
    else if (recipe.preset == "female")
        recipe.body = avatelier::female_recipe();
    if (root->has("dimensions_mm"))
    {
        const auto dims = root->getObject("dimensions_mm");
        auto &d = recipe.body.dimensions;
        d.height_mm = json_number(dims, "height", d.height_mm);
        d.shoulder_mm = json_number(dims, "shoulder", d.shoulder_mm);
        d.chest_mm = json_number(dims, "chest", d.chest_mm);
        d.waist_mm = json_number(dims, "waist", d.waist_mm);
        d.hip_mm = json_number(dims, "hip", d.hip_mm);
    }
    if (root->has("arms"))
    {
        const auto arms = root->getObject("arms");
        if (!arms)
            throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "arms must be an object");
        auto load_arm = [&](const char *side, avatelier::ArmControls &controls) {
            if (!arms->has(side))
                return;
            const auto arm = arms->getObject(side);
            if (!arm)
                throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "arm controls must be an object");
            controls.upper_scale = json_number(arm, "upper_scale", controls.upper_scale);
            controls.forearm_scale = json_number(arm, "forearm_scale", controls.forearm_scale);
            controls.muscle_mm = json_number(arm, "muscle_mm", controls.muscle_mm);
            controls.tendon_mm = json_number(arm, "tendon_mm", controls.tendon_mm);
            controls.fat_mm = json_number(arm, "fat_mm", controls.fat_mm);
        };
        load_arm("left", recipe.body.left);
        load_arm("right", recipe.body.right);
    }
    if (root->has("pins"))
    {
        const auto pins = root->getObject("pins");
        if (!pins)
            throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "pins must be an object");
        for (const auto &pin : *pins)
            recipe.pins[pin.first] = pin.second.convert<double>();
    }
    if (root->has("pattern") && root->get("pattern").isString())
        recipe.pattern = root->getValue<std::string>("pattern");
    return recipe;
}

void apply_preset(avatelier::AuthorRecipe &recipe, const std::string &preset)
{
    if (preset.empty())
        return;
    if (preset == "male")
        recipe.body = avatelier::male_recipe();
    else if (preset == "female")
        recipe.body = avatelier::female_recipe();
    else
        throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "unknown preset");
    recipe.preset = preset;
}

int run_authoring(int argc, char **argv, bool writable)
{
    if (argc < 1 || (argc >= 2 && std::string_view(argv[1]) == "--help"))
    {
        std::cerr << inspect_usage;
        return 2;
    }
    try
    {
        std::string recipe_path, write_path, preset, pattern, revision_text, pin, unpin, fit_id;
        std::vector<std::string> measurements, fit;
        CLI::App app{writable ? "recipe" : "inspect"};
        app.allow_windows_style_options(false);
        app.add_option("--recipe", recipe_path);
        app.add_option("--preset", preset);
        app.add_option("measurements", measurements)->expected(0, 5);
        app.add_option("--pattern", pattern);
        app.add_option("--revision", revision_text);
        if (writable)
        {
            app.add_option("--write", write_path);
            app.add_option("--pin", pin);
            app.add_option("--unpin", unpin);
            app.add_option("--fit", fit)->expected(2);
        }
        std::vector<char *> flags{argv[0]};
        for (int i = 1; i < argc; ++i)
            flags.push_back(argv[i]);
        try
        {
            app.parse(static_cast<int>(flags.size()), flags.data());
        }
        catch (const CLI::CallForHelp &)
        {
            std::cerr << inspect_usage;
            return 2;
        }
        catch (const CLI::ParseError &)
        {
            throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "invalid arguments");
        }
        if (!measurements.empty() && measurements.size() != 5)
            throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "expected five body measurements");
        const int writes = (!pin.empty()) + (!unpin.empty()) + (!fit.empty());
        if (!writable && writes)
            throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "inspect is read-only");
        if (writes > 1)
            throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "one recipe write at a time");

        avatelier::AuthorRecipe recipe = recipe_path.empty() ? avatelier::AuthorRecipe{} : load_recipe(recipe_path);
        apply_preset(recipe, preset);
        if (measurements.size() == 5)
        {
            double *slots[] = {&recipe.body.dimensions.height_mm, &recipe.body.dimensions.shoulder_mm,
                               &recipe.body.dimensions.chest_mm, &recipe.body.dimensions.waist_mm,
                               &recipe.body.dimensions.hip_mm};
            for (int n = 0; n < 5; ++n)
                if (!parse_number(measurements[static_cast<std::size_t>(n)].c_str(), *slots[n]))
                    throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "expected five body measurements");
        }
        if (!pattern.empty())
            recipe.pattern = pattern;

        std::uint64_t revision = recipe.revision;
        if (!revision_text.empty())
        {
            double parsed = 0;
            if (!parse_number(revision_text.c_str(), parsed) || parsed < 1 || parsed != std::floor(parsed))
                throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "invalid revision");
            revision = static_cast<std::uint64_t>(parsed);
        }
        if (writes && revision_text.empty())
            throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "writes require --revision");

        if (!pin.empty())
            avatelier::pin_measurement(recipe, revision, pin);
        else if (!unpin.empty())
            avatelier::unpin_measurement(recipe, revision, unpin);
        else if (fit.size() == 2)
        {
            double target = 0;
            if (!parse_number(fit[1].c_str(), target))
                throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "invalid fit target");
            const auto result = avatelier::fit_measurement(recipe, revision, fit[0], target);
            if (!result.matched)
            {
                std::cerr << "{\"ok\":false,\"error\":\"" << result.message << "\",\"revision\":" << recipe.revision
                          << ",\"residual\":" << result.measurement.residual << "}\n";
                return 1;
            }
        }
        else if (!revision_text.empty() && recipe.revision != revision)
            throw avatelier::RecipeError(avatelier::RecipeFault::stale, "stale recipe revision");

        std::string json = avatelier::inspect_json(recipe);
        if (!recipe.pattern.empty())
        {
            const auto report =
                avatelier::inspect_outfit(read_file(recipe.pattern), recipe, recipe.revision);
            json.pop_back();
            json += ",\"outfit\":";
            json += avatelier::outfit_json(report);
            json += '}';
        }
        if (!write_path.empty())
        {
            std::ofstream output(write_path, std::ios::binary);
            if (!output)
                throw avatelier::RecipeError(avatelier::RecipeFault::invalid, "cannot write recipe");
            output << avatelier::inspect_json(recipe) << '\n';
        }
        std::cout << json << '\n';
        return std::cout ? 0 : 1;
    }
    catch (const avatelier::RecipeError &error)
    {
        std::cerr << "{\"ok\":false,\"error\":\"" << error.what() << "\"}\n";
        return 2;
    }
    catch (const avatelier::PatternError &error)
    {
        std::cerr << "{\"ok\":false,\"line\":" << error.line << ",\"error\":\"" << error.what() << "\"}\n";
        return 2;
    }
    catch (const std::exception &error)
    {
        std::cerr << "{\"ok\":false,\"error\":\"" << error.what() << "\"}\n";
        return 2;
    }
}
}

int run_inspect(int argc, char **argv)
{
    return run_authoring(argc, argv, false);
}
int run_recipe(int argc, char **argv)
{
    return run_authoring(argc, argv, true);
}
