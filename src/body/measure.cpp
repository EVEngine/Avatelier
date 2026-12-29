#include "avatelier/body/measure.hpp"
#include "avatelier/body/character.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace avatelier
{
namespace
{
double mesh_height_mm(const std::vector<float> &xyz)
{
    if (xyz.size() < 6 || xyz.size() % 3)
        throw std::invalid_argument("mesh needs complete XYZ triples");
    float lo = xyz[1], hi = xyz[1];
    for (size_t i = 1; i < xyz.size(); i += 3)
    {
        lo = std::min(lo, xyz[i]);
        hi = std::max(hi, xyz[i]);
    }
    return (hi - lo) * 1000.;
}
double character_height_mm(const Character &character)
{
    if (character.positions.empty())
        throw std::invalid_argument("character has no vertices");
    float lo = character.positions.front()[1], hi = lo;
    for (const auto &p : character.positions)
    {
        lo = std::min(lo, p[1]);
        hi = std::max(hi, p[1]);
    }
    return (hi - lo) * 1000.;
}
double shoulder_span_mm(const Mannequin &mesh)
{
    const auto &ring = mesh.shoulders;
    return (mesh.xyz[3 * ring[0]] - mesh.xyz[3 * ring[Mannequin::sides / 2]]) * 1000.;
}
Measurement row(std::string id, std::string label, std::string definition, MeasureSpace space, MeasureKind kind,
                double target, double value, double min, double max, bool writable)
{
    Measurement out;
    out.id = std::move(id);
    out.label = std::move(label);
    out.unit = "mm";
    out.definition = std::move(definition);
    out.space = space;
    out.kind = kind;
    out.target = target;
    out.value = value;
    out.residual = value - target;
    out.min = min;
    out.max = max;
    out.writable = writable;
    return out;
}
void apply_pins(std::vector<Measurement> &rows, const MeasurementPins &pins)
{
    for (const auto &[id, target] : pins)
    {
        auto found = std::find_if(rows.begin(), rows.end(), [&](const Measurement &row) { return row.id == id; });
        if (found == rows.end())
            throw std::invalid_argument("unknown measurement pin");
        found->pinned = true;
        found->target = target;
        found->residual = found->value - target;
    }
}
}

bool writable_measurement(std::string_view id)
{
    return id == "height" || id == "shoulder" || id == "chest" || id == "waist" || id == "hip" || id == "upper_arm.L" ||
           id == "upper_arm.R";
}

std::vector<Measurement> measure_recipe(const BodyRecipe &recipe, const MeasurementPins &pins)
{
    const auto snapshot = evaluate_body(recipe);
    const auto &mesh = snapshot.mesh;
    const auto &d = recipe.dimensions;
    const auto character = build_character(recipe);
    const auto girths = measure_girths(character);
    std::vector<Measurement> rows;
    rows.push_back(row("height", "Stature", "Floor to crown on the measurement proxy.", MeasureSpace::proxy_bind,
                       MeasureKind::direct, d.height_mm, mesh_height_mm(mesh.xyz), 1400, 2100, true));
    rows.push_back(row("shoulder", "Shoulder span", "Straight span of the shoulder ring, excluding the arms.",
                       MeasureSpace::proxy_bind, MeasureKind::direct, d.shoulder_mm, shoulder_span_mm(mesh), 320, 540,
                       true));
    rows.push_back(row("chest", "Chest girth", "Closed chest landmark ring on the measurement proxy.",
                       MeasureSpace::proxy_bind, MeasureKind::direct, d.chest_mm, circumference_mm(mesh.xyz, mesh.chest),
                       700, 1300, true));
    rows.push_back(row("waist", "Waist girth", "Closed waist landmark ring on the measurement proxy.",
                       MeasureSpace::proxy_bind, MeasureKind::direct, d.waist_mm, circumference_mm(mesh.xyz, mesh.waist),
                       550, 1250, true));
    rows.push_back(row("hip", "Hip girth", "Closed hip landmark ring on the measurement proxy.", MeasureSpace::proxy_bind,
                       MeasureKind::direct, d.hip_mm, circumference_mm(mesh.xyz, mesh.hip), 750, 1350, true));
    rows.push_back(row("upper_arm.L", "Left upper arm", "Upper-arm landmark ring after regional offsets.",
                       MeasureSpace::proxy_bind, MeasureKind::proxy, snapshot.left.upper_mm, snapshot.left.upper_mm, 0,
                       0, true));
    rows.push_back(row("upper_arm.R", "Right upper arm", "Upper-arm landmark ring after regional offsets.",
                       MeasureSpace::proxy_bind, MeasureKind::proxy, snapshot.right.upper_mm, snapshot.right.upper_mm, 0,
                       0, true));
    rows.push_back(row("forearm.L", "Left forearm", "Forearm landmark ring after regional offsets.",
                       MeasureSpace::proxy_bind, MeasureKind::proxy, snapshot.left.forearm_mm, snapshot.left.forearm_mm,
                       0, 0, false));
    rows.push_back(row("forearm.R", "Right forearm", "Forearm landmark ring after regional offsets.",
                       MeasureSpace::proxy_bind, MeasureKind::proxy, snapshot.right.forearm_mm, snapshot.right.forearm_mm,
                       0, 0, false));
    rows.push_back(row("character.height", "Character stature", "Vertex height of the continuous bind surface.",
                       MeasureSpace::character_bind, MeasureKind::proxy, d.height_mm, character_height_mm(character),
                       1400, 2100, false));
    rows.push_back(row("character.chest", "Character chest", "Horizontal chest slice on the bind surface.",
                       MeasureSpace::character_bind, MeasureKind::proxy, d.chest_mm, girths[0], 700, 1300, false));
    rows.push_back(row("character.waist", "Character waist", "Horizontal waist slice on the bind surface.",
                       MeasureSpace::character_bind, MeasureKind::proxy, d.waist_mm, girths[1], 550, 1250, false));
    rows.push_back(row("character.hip", "Character hip", "Horizontal hip slice on the bind surface.",
                       MeasureSpace::character_bind, MeasureKind::proxy, d.hip_mm, girths[2], 750, 1350, false));
    apply_pins(rows, pins);
    return rows;
}

Measurement measurement_of(const BodyRecipe &recipe, std::string_view id, const MeasurementPins &pins)
{
    const auto rows = measure_recipe(recipe, pins);
    const auto found = std::find_if(rows.begin(), rows.end(), [&](const Measurement &row) { return row.id == id; });
    if (found == rows.end())
        throw std::invalid_argument("unknown measurement id");
    return *found;
}
} // namespace avatelier
