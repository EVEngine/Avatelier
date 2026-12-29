/** @file
 * @ingroup measurements
 * @brief Versioned author recipe, revision checks and pinned fits.
 */
#pragma once
#include "avatelier/body/measure.hpp"
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

namespace avatelier
{
/// Recoverable recipe failure. The recipe is unchanged when this is thrown.
enum class RecipeFault
{
    stale,
    locked,
    unknown,
    pin_broken,
    invalid
};
/// Structured recipe error with a machine-readable fault kind.
struct RecipeError : std::runtime_error
{
    RecipeFault fault;
    /// Store a fault kind and diagnostic message.
    /// @param fault Machine-readable failure class.
    /// @param message Diagnostic text copied into the exception.
    RecipeError(RecipeFault fault, const char *message) : std::runtime_error(message), fault(fault)
    {
    }
};
/// Editable character recipe. Author intent stays separate from the last successful revision.
struct AuthorRecipe
{
    int schema = 1;
    std::uint64_t revision = 1;
    std::string preset = "neutral";
    BodyRecipe body{};
    MeasurementPins pins;
    std::string pattern;
};
/// Result of a revisioned write. The recipe is updated only when matched is true.
struct RecipeFit
{
    bool matched = false;
    FitStatus status = FitStatus::unreachable;
    std::uint64_t revision = 0;
    Measurement measurement{};
    std::string message;
};
/// Reject a write whose expected revision does not match the recipe.
/// @param recipe Current author recipe.
/// @param expected Revision last read by the caller.
/// @throws RecipeError When the revisions differ.
void require_revision(const AuthorRecipe &recipe, std::uint64_t expected);
/// Record the current measured value as a pin and advance the revision.
/// @param recipe Recipe to update. Unchanged when the call throws.
/// @param expected Revision required for this write.
/// @param id Catalog id to pin.
/// @return The new revision.
/// @throws RecipeError For a stale revision or unknown id.
std::uint64_t pin_measurement(AuthorRecipe &recipe, std::uint64_t expected, std::string_view id);
/// Remove one pin and advance the revision.
/// @param recipe Recipe to update. Unchanged when the call throws.
/// @param expected Revision required for this write.
/// @param id Catalog id to release.
/// @return The new revision.
/// @throws RecipeError For a stale revision or an id that is not pinned.
std::uint64_t unpin_measurement(AuthorRecipe &recipe, std::uint64_t expected, std::string_view id);
/// Fit one writable measurement while holding every pin. Failure leaves the recipe intact.
/// @param recipe Recipe to update after a successful match.
/// @param expected Revision required for this write.
/// @param id Writable catalog id. A pinned id is rejected.
/// @param target_mm Requested length in millimetres.
/// @param tolerance_mm Absolute error allowance in millimetres.
/// @return Match status, residual row and the revision after a successful commit.
/// @throws RecipeError For a stale revision, locked id, unknown id or broken pin.
RecipeFit fit_measurement(AuthorRecipe &recipe, std::uint64_t expected, std::string_view id, double target_mm,
                          double tolerance_mm = 0.1);
/// Serialize the recipe, pins and current catalog as compact JSON.
/// @param recipe Recipe to inspect. This call does not change the revision.
/// @return UTF-8 JSON object with measurements, units and residuals.
/// @throws std::invalid_argument For an invalid recipe.
std::string inspect_json(const AuthorRecipe &recipe);
} // namespace avatelier
