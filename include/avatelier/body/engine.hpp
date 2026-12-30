/** @file
 * @ingroup measurements
 * @brief Optional body engines and local package import.
 */
#pragma once
#include "avatelier/body/character.hpp"
#include <cstdint>
#include <iosfwd>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace avatelier
{
/// Registered body sources. The procedural engine needs no external package.
enum class BodyEngineId
{
    avatelier,
    momentum,
    metahuman
};
/// Why an engine operation cannot run.
enum class EngineSupport
{
    available,
    requires_package,
    incompatible
};
/// One named operation advertised by an engine.
struct EngineOperation
{
    std::string name;
    EngineSupport support = EngineSupport::available;
    std::string reason;
};
/// Catalog entry for one registered engine.
struct EngineInfo
{
    BodyEngineId id = BodyEngineId::avatelier;
    std::string name;
    bool requires_package = false;
    std::string license;
    std::vector<EngineOperation> operations;
};
/// Measurement tape bound to one package revision. Rings store vertex indices from that mesh only.
struct EngineTape
{
    std::string id;
    std::string kind;
    std::string joint;
    std::vector<std::uint32_t> vertices;
};
/// User-supplied local package. Paths stay outside the repository.
struct EnginePackage
{
    int schema = 1;
    BodyEngineId engine = BodyEngineId::momentum;
    std::string profile = "bind";
    std::string revision;
    std::string mesh;
    std::string sha256;
    std::string units = "m";
    std::string up = "Y";
    std::string forward = "+Z";
    std::uint32_t vertex_count = 0;
    std::uint32_t joint_count = 0;
    std::vector<EngineTape> tapes;
};
/// Bind-pose surface published by any engine. Vertex indices belong to this snapshot only.
struct EngineSurface
{
    BodyEngineId engine = BodyEngineId::avatelier;
    std::string revision;
    std::string digest;
    Character body;
};
/// One millimetre reading from the published surface.
struct EngineMeasure
{
    std::string id;
    std::string unit = "mm";
    std::string definition;
    double value = 0;
};
/// Parse an engine name. Unknown names raise std::invalid_argument.
/// @param name Engine id: avatelier, momentum or metahuman.
/// @return The matching engine id.
BodyEngineId parse_engine(std::string_view name);
/// Canonical engine name.
/// @param id Registered engine.
/// @return Stable engine id string.
std::string_view engine_name(BodyEngineId id);
/// List registered engines and whether each operation is available without a package.
/// @return One catalog row per engine.
std::vector<EngineInfo> list_engines();
/// Read and validate a local package manifest.
/// @param directory Package directory containing manifest.json.
/// @return Validated package description. Does not load the mesh.
/// @throws std::invalid_argument For a missing, unreadable or incompatible manifest.
EnginePackage read_engine_package(std::string_view directory);
/// Load a bind surface from the procedural engine or a local package.
/// @param id Engine to evaluate.
/// @param package_directory Local package path. Required for momentum and metahuman.
/// @return Owned bind surface in metres, Y up.
/// @throws std::invalid_argument For a missing package, digest mismatch or topology error.
EngineSurface load_engine_surface(BodyEngineId id, std::string_view package_directory = {});
/// Measure the published bind surface with named tapes or engine defaults.
/// @param surface Loaded bind surface.
/// @param package Package that supplied the tapes. Empty for the procedural engine.
/// @return Named millimetre readings.
/// @throws std::invalid_argument For an unknown tape or inconsistent mesh.
std::vector<EngineMeasure> measure_engine_surface(const EngineSurface &surface, const EnginePackage &package = {});
/// Serialize an engine inspection report as compact JSON.
/// @param surface Loaded bind surface.
/// @param measures Named readings from measure_engine_surface.
/// @return UTF-8 JSON object.
std::string inspect_engine_json(const EngineSurface &surface, const std::vector<EngineMeasure> &measures);
/// Write the published bind surface as a skinned GLB.
/// @param surface Loaded bind surface.
/// @param output Writable binary stream.
void write_engine_glb(const EngineSurface &surface, std::ostream &output);
/// SHA-256 of a file as lowercase hex. Used to pin a local package mesh.
/// @param path Readable file path.
/// @return 64-character digest.
/// @throws std::invalid_argument If the file cannot be read.
std::string file_sha256(std::string_view path);
} // namespace avatelier
