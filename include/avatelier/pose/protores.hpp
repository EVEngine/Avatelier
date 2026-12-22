/** @file
 * @ingroup posing
 * @brief Optional ProtoRes predictor.
 */
#pragma once
#include "avatelier/pose/autopose.hpp"
#include <filesystem>

namespace avatelier
{
// Link avatelier_protores. Loads once and retains the EVEngine graph.
PosePredictor loadProtoRes(const std::filesystem::path &file);
}
