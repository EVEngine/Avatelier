#include "avatelier/body/character.hpp"
#include "avatelier/body/engine.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace avatelier;
namespace fs = std::filesystem;

void check(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

Character box_body()
{
    Character body;
    body.skeleton.joints = {{"pelvis", -1, {0, 900, 0}, {0, 900, 0}}, {"chest", 0, {0, 400, 0}, {0, 1300, 0}}};
    body.positions = {{-0.2f, 0.f, -0.1f}, {0.2f, 0.f, -0.1f}, {0.2f, 0.f, 0.1f}, {-0.2f, 0.f, 0.1f},
                      {-0.2f, 1.7f, -0.1f}, {0.2f, 1.7f, -0.1f}, {0.2f, 1.7f, 0.1f}, {-0.2f, 1.7f, 0.1f}};
    body.normals.assign(body.positions.size(), {0.f, 1.f, 0.f});
    body.triangles = {{0, 1, 2}, {0, 2, 3}, {4, 6, 5}, {4, 7, 6}, {0, 4, 5}, {0, 5, 1},
                      {1, 5, 6}, {1, 6, 2}, {2, 6, 7}, {2, 7, 3}, {3, 7, 4}, {3, 4, 0}};
    body.skin.assign(body.positions.size(), SkinWeight{{0, 0, 0, 0}, {1.f, 0.f, 0.f, 0.f}});
    return body;
}

void write_package(const fs::path &dir, const std::string &engine, const std::string &digest, int vertices, int joints,
                   const std::string &profile = "bind", const std::string &mesh = "body.glb")
{
    fs::create_directories(dir);
    std::ofstream glb(dir / "body.glb", std::ios::binary);
    write_glb(box_body(), glb);
    glb.close();
    const auto actual = digest.empty() ? file_sha256((dir / "body.glb").string()) : digest;
    std::ofstream manifest(dir / "manifest.json");
    manifest << "{\"schema\":1,\"engine\":\"" << engine << "\",\"profile\":\"" << profile
             << "\",\"revision\":\"synthetic-1\",\"mesh\":\"" << mesh << "\",\"sha256\":\"" << actual
             << "\",\"units\":\"m\",\"up\":\"Y\",\"forward\":\"+Z\",\"vertex_count\":" << vertices
             << ",\"joint_count\":" << joints
             << ",\"tapes\":{\"waist\":{\"kind\":\"ring\",\"vertices\":[0,1,2,3]},"
                "\"chest\":{\"kind\":\"slice\",\"joint\":\"chest\"}}}";
}

int main()
{
    const auto engines = list_engines();
    check(engines.size() == 3 && !engines[0].requires_package && engines[1].requires_package, "engine catalog");

    const auto procedural = load_engine_surface(BodyEngineId::avatelier);
    const auto measured = measure_engine_surface(procedural);
    check(measured.size() >= 4 && std::abs(measured[0].value - 1750) < 1, "procedural height");

    bool missing = false;
    try
    {
        load_engine_surface(BodyEngineId::momentum);
    }
    catch (const std::invalid_argument &)
    {
        missing = true;
    }
    check(missing, "missing package");

    const auto root = fs::temp_directory_path() / "avatelier-engine-test";
    fs::remove_all(root);
    write_package(root / "ok", "momentum", {}, 8, 2);
    const auto surface = load_engine_surface(BodyEngineId::momentum, (root / "ok").string());
    const auto package = read_engine_package((root / "ok").string());
    const auto rows = measure_engine_surface(surface, package);
    check(surface.body.positions.size() == 8 && rows.size() == 3, "imported surface");
    check(std::abs(rows[0].value - 1700) < 0.1, "imported height");
    check(std::abs(rows[1].value - 1200) < 0.1 && std::abs(rows[2].value - 1200) < 1, "imported girths");
    check(std::abs(surface.body.skeleton.at("chest").world_mm.y - 1300) < 0.1, "imported joint");
    const auto json = inspect_engine_json(surface, rows);
    check(json.find("\"engine\":\"momentum\"") != std::string::npos, "inspect json");

    write_package(root / "digest", "momentum", std::string(64, '0'), 8, 2);
    bool bad_digest = false;
    try
    {
        load_engine_surface(BodyEngineId::momentum, (root / "digest").string());
    }
    catch (const std::invalid_argument &)
    {
        bad_digest = true;
    }
    check(bad_digest, "digest mismatch");

    write_package(root / "topo", "metahuman", {}, 7, 2);
    bool bad_topo = false;
    try
    {
        load_engine_surface(BodyEngineId::metahuman, (root / "topo").string());
    }
    catch (const std::invalid_argument &)
    {
        bad_topo = true;
    }
    check(bad_topo, "topology mismatch");

    write_package(root / "native", "momentum", {}, 8, 2, "native");
    bool bad_native = false;
    try
    {
        load_engine_surface(BodyEngineId::momentum, (root / "native").string());
    }
    catch (const std::invalid_argument &)
    {
        bad_native = true;
    }
    check(bad_native, "native topology mismatch");

    write_package(root / "escape", "momentum", {}, 8, 2, "bind", "../body.glb");
    bool bad_mesh = false;
    try
    {
        read_engine_package((root / "escape").string());
    }
    catch (const std::invalid_argument &)
    {
        bad_mesh = true;
    }
    check(bad_mesh, "mesh path escape");

    fs::remove_all(root);
    return 0;
}
