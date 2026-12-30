#include "avatelier/body/recipe.hpp"
#include "avatelier/garment/inspect.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace avatelier;

void check(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

const Measurement &row(const std::vector<Measurement> &rows, const char *id)
{
    for (const auto &item : rows)
        if (item.id == id)
            return item;
    throw std::runtime_error(id);
}

int main(int argc, char **argv)
{
    AuthorRecipe recipe;
    const auto rows = measure_recipe(recipe.body);
    check(rows.size() >= 13, "catalog size");
    for (const char *id : {"height", "shoulder", "chest", "waist", "hip"})
        check(std::abs(row(rows, id).residual) < 0.1, id);
    check(std::abs(row(rows, "character.waist").value - 800) < 0.1, "character waist");
    check(row(rows, "waist").unit == "mm" && row(rows, "character.chest").space == MeasureSpace::character_bind,
          "units and space");

    pin_measurement(recipe, 1, "height");
    check(recipe.revision == 2 && recipe.pins.contains("height"), "pin height");
    const auto before = measurement_of(recipe.body, "height", recipe.pins);
    const auto fit = fit_measurement(recipe, 2, "waist", 820);
    check(fit.matched && recipe.revision == 3, "fit waist");
    check(std::abs(measurement_of(recipe.body, "waist").value - 820) < 0.1, "fitted waist");
    check(std::abs(measurement_of(recipe.body, "height", recipe.pins).value - before.value) < 0.1, "pinned height");

    bool stale = false;
    try
    {
        fit_measurement(recipe, 2, "chest", 900);
    }
    catch (const RecipeError &error)
    {
        stale = error.fault == RecipeFault::stale;
    }
    check(stale && recipe.body.dimensions.chest_mm == 960, "stale write");

    pin_measurement(recipe, 3, "waist");
    bool locked = false;
    try
    {
        fit_measurement(recipe, 4, "waist", 800);
    }
    catch (const RecipeError &error)
    {
        locked = error.fault == RecipeFault::locked;
    }
    check(locked && recipe.body.dimensions.waist_mm == 820, "locked pin");

    const auto json = inspect_json(recipe);
    check(json.find("\"character.waist\"") != std::string::npos && json.find("\"revision\":4") != std::string::npos,
          "inspect json");

    if (argc == 2)
    {
        std::ifstream input(argv[1]);
        check(static_cast<bool>(input), "pattern");
        std::ostringstream source;
        source << input.rdbuf();
        const auto current = inspect_outfit(source.str(), recipe, recipe.revision);
        check(current.ok && !current.stale && std::abs(current.values.at("body.waist") - 820) < 0.2, "outfit current");
        AuthorRecipe changed = recipe;
        changed.body.dimensions.waist_mm = 760;
        changed.revision = recipe.revision + 1;
        const auto stale_outfit = inspect_outfit(source.str(), changed, recipe.revision);
        check(stale_outfit.stale && !stale_outfit.ok, "outfit stale");
        const auto rebuilt = inspect_outfit(source.str(), changed, changed.revision);
        check(rebuilt.ok && std::abs(rebuilt.values.at("body.waist") - current.values.at("body.waist")) > 1,
              "outfit rebuild");
    }
    return 0;
}
