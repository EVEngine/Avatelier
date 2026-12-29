/** @file
 * @ingroup clothing
 * @brief Garment compile report bound to a recipe revision.
 */
#pragma once
#include "avatelier/body/recipe.hpp"
#include "avatelier/garment/garment.hpp"
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace avatelier
{
/// Static garment check compiled against one recipe revision.
struct OutfitReport
{
    bool ok = false;
    bool stale = false;
    std::uint64_t revision = 0;
    std::string fabric;
    std::size_t particles = 0;
    std::size_t triangles = 0;
    std::size_t seams = 0;
    double max_abs_strain = 0;
    double clearance_mm = -1;
    int inside_samples = 0;
    std::map<std::string, double> values;
};
/// Compile a pattern against the recipe body and bind the report to the current revision.
/// @param source Pattern 1 text.
/// @param recipe Body, pins and revision used for sizing.
/// @param expected Optional revision required by the caller. A mismatch marks the report stale.
/// @return Compile diagnostics. Stale reports keep ok false and do not compile.
/// @throws PatternError For invalid pattern text.
/// @throws std::invalid_argument For an invalid body recipe.
OutfitReport inspect_outfit(std::string_view source, const AuthorRecipe &recipe,
                            std::optional<std::uint64_t> expected = {});
/// Serialize an outfit report as compact JSON.
/// @param report Report produced by inspect_outfit.
/// @return UTF-8 JSON object.
std::string outfit_json(const OutfitReport &report);
} // namespace avatelier
