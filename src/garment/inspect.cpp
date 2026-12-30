#include "avatelier/garment/inspect.hpp"
#include "avatelier/body/character.hpp"
#include <iomanip>
#include <locale>
#include <sstream>

namespace avatelier
{
OutfitReport inspect_outfit(std::string_view source, const AuthorRecipe &recipe, std::optional<std::uint64_t> expected)
{
    OutfitReport report;
    report.revision = recipe.revision;
    if (expected && *expected != recipe.revision)
    {
        report.stale = true;
        return report;
    }
    const auto garment = compile_pattern(source, recipe.body);
    const auto girths = measure_girths(build_character(recipe.body));
    report.ok = true;
    report.fabric = garment.fabric.name;
    report.particles = garment.positions_mm.size();
    report.triangles = garment.faces.size();
    report.seams = garment.seams.size();
    report.max_abs_strain = garment.max_strain;
    report.clearance_mm = garment.clearance_mm;
    report.inside_samples = garment.inside_samples;
    report.values = garment.values;
    report.values["body.height"] = recipe.body.dimensions.height_mm;
    report.values["body.shoulder"] = recipe.body.dimensions.shoulder_mm;
    report.values["body.chest"] = girths[0];
    report.values["body.waist"] = girths[1];
    report.values["body.hip"] = girths[2];
    return report;
}

std::string outfit_json(const OutfitReport &report)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(10);
    out << "{\"ok\":" << (report.ok ? "true" : "false") << ",\"stale\":" << (report.stale ? "true" : "false")
        << ",\"revision\":" << report.revision;
    if (!report.ok)
    {
        out << '}';
        return out.str();
    }
    out << ",\"fabric\":\"" << report.fabric << "\",\"particles\":" << report.particles
        << ",\"triangles\":" << report.triangles << ",\"seams\":" << report.seams
        << ",\"max_abs_strain\":" << report.max_abs_strain;
    if (report.clearance_mm >= 0)
        out << ",\"clearance_mm\":" << report.clearance_mm << ",\"inside_samples\":" << report.inside_samples;
    out << ",\"values\":{";
    bool first = true;
    for (const auto &[name, value] : report.values)
    {
        if (!first)
            out << ',';
        first = false;
        out << '"' << name << "\":" << value;
    }
    out << "}}";
    return out.str();
}
} // namespace avatelier
