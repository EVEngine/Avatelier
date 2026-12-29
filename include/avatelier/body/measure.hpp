/** @file
 * @ingroup measurements
 * @brief Named measurement catalog with targets, fitted values and pin state.
 */
#pragma once
#include "avatelier/body/anatomy.hpp"
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace avatelier
{
/// Mesh used for one catalog reading. Proxy rings and character slices are not interchangeable.
enum class MeasureSpace
{
    proxy_bind,
    character_bind
};
/// How the catalog derives a reading from geometry.
enum class MeasureKind
{
    direct,
    proxy
};
/// One named reading. Residual is value minus target. Fitted is the solver result when present.
struct Measurement
{
    std::string id;
    std::string label;
    std::string unit;
    std::string definition;
    MeasureSpace space = MeasureSpace::proxy_bind;
    MeasureKind kind = MeasureKind::direct;
    double target = 0;
    std::optional<double> fitted;
    double value = 0;
    double residual = 0;
    double min = 0;
    double max = 0;
    bool pinned = false;
    bool writable = false;
};
/// Authoring pins keyed by catalog id. A pinned reading keeps its recorded millimetre target.
using MeasurementPins = std::map<std::string, double>;
/// Build the named catalog from the measurement proxy, arm snapshots and continuous bind surface.
/// @param recipe Dimensions and shape controls evaluated from the neutral template.
/// @param pins Optional pin map. Unknown ids raise std::invalid_argument.
/// @return One row per catalog id. Targets come from the recipe. Values are measured in millimetres.
/// @throws std::invalid_argument For invalid recipe controls or unknown pin ids.
std::vector<Measurement> measure_recipe(const BodyRecipe &recipe, const MeasurementPins &pins = {});
/// Look up one catalog row after measuring the recipe.
/// @param recipe Dimensions and shape controls.
/// @param id Catalog id such as waist or character.chest.
/// @param pins Optional pin map copied onto the matching row.
/// @return The matching measurement row.
/// @throws std::invalid_argument For an unknown id or invalid recipe.
Measurement measurement_of(const BodyRecipe &recipe, std::string_view id, const MeasurementPins &pins = {});
/// True when the id names a catalog row that can accept a millimetre target.
/// @param id Candidate catalog id.
/// @return True for writable proxy drivers and upper-arm girths.
bool writable_measurement(std::string_view id);
} // namespace avatelier
