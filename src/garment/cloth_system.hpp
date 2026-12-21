#pragma once
#include "avatelier/body/character.hpp"
#include "avatelier/garment/garment.hpp"

namespace avatelier::detail
{
struct ClothSystem
{
    std::vector<double> inv, alpha;
    std::vector<Garment::Fold> hinges;
    std::vector<int> rim, hem;
    double mass_g = 0;
};
ClothSystem prepare_cloth(const Garment &, double dt, bool continuous);
void pose_cloth(const Character &bind, Character &body, const Garment &initial, Action action, double time,
                std::vector<Garment::Point> &targets);
} // namespace avatelier::detail
