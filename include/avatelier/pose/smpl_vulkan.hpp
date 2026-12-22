/** @file
 * @ingroup posing
 * @brief Optional Vulkan pose inference.
 */
#pragma once
#include "avatelier/pose/autopose.hpp"
#include <filesystem>

namespace avatelier
{
// Fixed six-effector Neural-IK-SMPL graph. Call on the creating Vulkan thread.
PosePredictor loadSmplVulkan(const std::filesystem::path &model, const PosePins &bind);
} // namespace avatelier
