#include "avatelier/body/recipe.hpp"
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace avatelier
{
namespace
{
const Measurement *find_row(const std::vector<Measurement> &rows, std::string_view id)
{
    for (const auto &row : rows)
        if (row.id == id)
            return &row;
    return nullptr;
}
void check_pins(const AuthorRecipe &recipe)
{
    const auto rows = measure_recipe(recipe.body, recipe.pins);
    for (const auto &[id, target] : recipe.pins)
    {
        const auto *row = find_row(rows, id);
        if (!row || std::abs(row->value - target) > 0.1)
            throw RecipeError(RecipeFault::pin_broken, "pinned measurement drifted");
    }
}
void set_dimension(BodyRecipe &body, std::string_view id, double target)
{
    auto &d = body.dimensions;
    if (id == "height")
        d.height_mm = target;
    else if (id == "shoulder")
        d.shoulder_mm = target;
    else if (id == "chest")
        d.chest_mm = target;
    else if (id == "waist")
        d.waist_mm = target;
    else if (id == "hip")
        d.hip_mm = target;
    else
        throw RecipeError(RecipeFault::unknown, "unknown measurement id");
}
std::string json_escape(std::string_view text)
{
    std::string out;
    out.push_back('"');
    for (unsigned char ch : text)
    {
        if (ch == '"' || ch == '\\')
        {
            out.push_back('\\');
            out.push_back(static_cast<char>(ch));
        }
        else if (ch < 0x20)
            continue;
        else
            out.push_back(static_cast<char>(ch));
    }
    out.push_back('"');
    return out;
}
const char *space_name(MeasureSpace space)
{
    return space == MeasureSpace::character_bind ? "character_bind" : "proxy_bind";
}
const char *kind_name(MeasureKind kind)
{
    return kind == MeasureKind::proxy ? "proxy" : "direct";
}
}

void require_revision(const AuthorRecipe &recipe, std::uint64_t expected)
{
    if (recipe.revision != expected)
        throw RecipeError(RecipeFault::stale, "stale recipe revision");
}

std::uint64_t pin_measurement(AuthorRecipe &recipe, std::uint64_t expected, std::string_view id)
{
    require_revision(recipe, expected);
    const auto row = measurement_of(recipe.body, id, recipe.pins);
    AuthorRecipe next = recipe;
    next.pins[std::string(id)] = row.value;
    ++next.revision;
    recipe = std::move(next);
    return recipe.revision;
}

std::uint64_t unpin_measurement(AuthorRecipe &recipe, std::uint64_t expected, std::string_view id)
{
    require_revision(recipe, expected);
    if (!recipe.pins.contains(std::string(id)))
        throw RecipeError(RecipeFault::unknown, "measurement is not pinned");
    AuthorRecipe next = recipe;
    next.pins.erase(std::string(id));
    ++next.revision;
    recipe = std::move(next);
    return recipe.revision;
}

RecipeFit fit_measurement(AuthorRecipe &recipe, std::uint64_t expected, std::string_view id, double target_mm,
                          double tolerance_mm)
{
    require_revision(recipe, expected);
    if (!(std::isfinite(target_mm) && target_mm > 0 && std::isfinite(tolerance_mm) && tolerance_mm > 0))
        throw RecipeError(RecipeFault::invalid, "invalid fit target");
    if (!writable_measurement(id))
        throw RecipeError(RecipeFault::unknown, "measurement is read-only");
    if (recipe.pins.contains(std::string(id)))
        throw RecipeError(RecipeFault::locked, "pinned measurement cannot take a new target");

    AuthorRecipe trial = recipe;
    RecipeFit result;
    result.revision = recipe.revision;
    try
    {
        if (id == "upper_arm.L" || id == "upper_arm.R")
        {
            const auto side = id == "upper_arm.L" ? Side::left : Side::right;
            const auto fit = fit_upper_arm(trial.body, side, target_mm, tolerance_mm);
            result.status = fit.status;
            if (fit.status == FitStatus::matched)
                (side == Side::left ? trial.body.left : trial.body.right).muscle_mm = 20 * fit.weight;
        }
        else
        {
            set_dimension(trial.body, id, target_mm);
            result.status = FitStatus::matched;
        }
        result.measurement = measurement_of(trial.body, id, trial.pins);
        result.measurement.target = target_mm;
        result.measurement.residual = result.measurement.value - target_mm;
        if (std::abs(result.measurement.residual) > tolerance_mm)
            result.status = FitStatus::unreachable;
        if (result.status != FitStatus::matched)
        {
            result.message = "target was not reached";
            return result;
        }
        check_pins(trial);
    }
    catch (const RecipeError &)
    {
        throw;
    }
    catch (const std::invalid_argument &error)
    {
        throw RecipeError(RecipeFault::invalid, error.what());
    }
    ++trial.revision;
    recipe = std::move(trial);
    result.matched = true;
    result.revision = recipe.revision;
    result.measurement = measurement_of(recipe.body, id, recipe.pins);
    result.measurement.fitted = result.measurement.value;
    result.message = "matched";
    return result;
}

std::string inspect_json(const AuthorRecipe &recipe)
{
    const auto rows = measure_recipe(recipe.body, recipe.pins);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(10);
    out << "{\"ok\":true,\"schema\":" << recipe.schema << ",\"revision\":" << recipe.revision
        << ",\"preset\":" << json_escape(recipe.preset) << ",\"unit\":\"mm\",\"up\":\"Y\",\"dimensions_mm\":{"
        << "\"height\":" << recipe.body.dimensions.height_mm << ",\"shoulder\":" << recipe.body.dimensions.shoulder_mm
        << ",\"chest\":" << recipe.body.dimensions.chest_mm << ",\"waist\":" << recipe.body.dimensions.waist_mm
        << ",\"hip\":" << recipe.body.dimensions.hip_mm << "},\"arms\":{\"left\":{\"upper_scale\":"
        << recipe.body.left.upper_scale << ",\"forearm_scale\":" << recipe.body.left.forearm_scale
        << ",\"muscle_mm\":" << recipe.body.left.muscle_mm << ",\"tendon_mm\":" << recipe.body.left.tendon_mm
        << ",\"fat_mm\":" << recipe.body.left.fat_mm << "},\"right\":{\"upper_scale\":" << recipe.body.right.upper_scale
        << ",\"forearm_scale\":" << recipe.body.right.forearm_scale << ",\"muscle_mm\":" << recipe.body.right.muscle_mm
        << ",\"tendon_mm\":" << recipe.body.right.tendon_mm << ",\"fat_mm\":" << recipe.body.right.fat_mm
        << "}},\"pins\":{";
    bool first = true;
    for (const auto &[id, target] : recipe.pins)
    {
        if (!first)
            out << ',';
        first = false;
        out << json_escape(id) << ':' << target;
    }
    out << "},\"measurements\":[";
    for (size_t i = 0; i < rows.size(); ++i)
    {
        const auto &row = rows[i];
        if (i)
            out << ',';
        out << "{\"id\":" << json_escape(row.id) << ",\"label\":" << json_escape(row.label)
            << ",\"unit\":" << json_escape(row.unit) << ",\"definition\":" << json_escape(row.definition)
            << ",\"space\":\"" << space_name(row.space) << "\",\"kind\":\"" << kind_name(row.kind)
            << "\",\"target\":" << row.target << ",\"value\":" << row.value << ",\"residual\":" << row.residual
            << ",\"min\":" << row.min << ",\"max\":" << row.max << ",\"pinned\":" << (row.pinned ? "true" : "false")
            << ",\"writable\":" << (row.writable ? "true" : "false");
        if (row.fitted)
            out << ",\"fitted\":" << *row.fitted;
        else
            out << ",\"fitted\":null";
        out << '}';
    }
    out << ']';
    if (!recipe.pattern.empty())
        out << ",\"pattern\":" << json_escape(recipe.pattern);
    out << '}';
    return out.str();
}
} // namespace avatelier
