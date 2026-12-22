#pragma once
#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace avatelier::detail
{
struct IntMesh
{
    std::vector<std::array<int, 3>> xyz;
    std::vector<std::array<int, 3>> faces;
};
struct FemurAnchor
{
    unsigned face = 0;
    double weight[3]{};
};
struct FemurTable
{
    IntMesh mesh;
    std::vector<std::pair<std::string, FemurAnchor>> anchors;
    const FemurAnchor &anchor(std::string_view name) const;
};
struct SkullPart
{
    std::string name;
    int vertices = 0;
    int faces = 0;
    std::size_t offset = 0;
};
struct SkullTable
{
    std::vector<short> coords;
    std::vector<SkullPart> parts;
};
struct DisplayBone
{
    std::string key;
    int vertices = 0;
    int faces = 0;
    double origin[3]{};
    double span[3]{};
    bool shaft = false;
    std::size_t offset = 0;
};
struct DisplayTable
{
    std::vector<std::array<unsigned short, 3>> triples;
    std::vector<DisplayBone> bones;
};
struct LegTable
{
    IntMesh sacrum, pelvis, tibia, fibula;
};

std::filesystem::path data_file(const char *relative);
const FemurTable &femur_table();
const LegTable &leg_table();
const SkullTable &skull_table();
const DisplayTable &display_table();
const double (&arm_atlas())[11][25][16];
} // namespace avatelier::detail
