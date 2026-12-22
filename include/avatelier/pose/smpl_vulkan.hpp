/** @file
 * @ingroup posing
 * @brief Optional Vulkan pose inference.
 */
#pragma once
#include "avatelier/pose/autopose.hpp"
#include <filesystem>

namespace avatelier
{
/// Load a six-effector SMPL-IK predictor for the supplied bind controls. Invoke the callback on the
/// Vulkan thread that created it.
/// @param model Model path for the Vulkan backend.
/// @param bind Bind controls used to align input effectors.
/// @return Thread-affine callback for AutoPose::setPredictor.
PosePredictor loadSmplVulkan(const std::filesystem::path &model, const PosePins &bind);
} // namespace avatelier
