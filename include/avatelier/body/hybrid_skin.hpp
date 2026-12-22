/** @file
 * @ingroup physiology
 * @brief Hybrid shoulder skin deformation.
 */
#pragma once
#include "avatelier/body/shoulder.hpp"

namespace avatelier {
/// Rigid bind-to-pose transform. XYZW unit rotation, translation in metres.
struct SkinTransform {
  std::array<double, 4> rotation{0, 0, 0, 1};
  Vec3 translation{};
};
/// Skin an existing bind mesh. One finite DQS fraction in [0,1] per vertex.
/// Positions/normals are output in bind coordinates; connectivity and rig are
/// retained.
Character hybrid_skin(const Character &bind,
                      std::span<const SkinTransform> palette,
                      std::span<const float> dq_fraction);
/// Includes both collars, both blades (if rigged) and the full arm subtrees.
std::vector<SkinTransform> shoulder_palette(const Skeleton &,
                                            const ShoulderPose &left,
                                            const ShoulderPose &right);
/// A continuous starting mask. Override individual values for art direction.
float joint_dq_fraction(Vec3 position, PointMm pivot, bool knee);
} // namespace avatelier
