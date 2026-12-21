#pragma once
#include <array>
#include <filesystem>
#include <vector>

namespace hairdeck
{
struct Point
{
    std::array<float, 3> position;
    float width, thickness;
};
struct Card
{
    std::array<float, 3> direction;
    bool triangular;
    std::vector<Point> points;
};
void writeHair(const std::filesystem::path &path, const std::vector<Card> &cards);
} // namespace hairdeck
