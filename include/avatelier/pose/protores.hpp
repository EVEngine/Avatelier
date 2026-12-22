/** @file
 * @ingroup posing
 * @brief Optional ProtoRes predictor.
 */
#pragma once
#include "avatelier/pose/autopose.hpp"
#include <filesystem>

namespace avatelier
{
/// Load the ProtoRes model once and return a prediction callback retaining the EVEngine graph. Link the
/// optional avatelier_protores target.
/// @param file Path to the exported ProtoRes model.
/// @return Reusable callback for AutoPose::setPredictor.
PosePredictor loadProtoRes(const std::filesystem::path &file);
}
