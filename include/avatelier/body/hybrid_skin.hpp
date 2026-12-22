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
/// @param bind Weighted reference mesh.
/// @param palette Rigid transforms indexed by joint.
/// @param dq_fraction Dual-quaternion fraction per vertex from 0 to 1.
/// @return Deformed positions and normals on the original topology.
/// @throws std::invalid_argument For inconsistent vertex counts, nonrigid transforms,
/// out-of-range blend fractions or missing valid influences.
Character hybrid_skin(const Character &bind,
                      std::span<const SkinTransform> palette,
                      std::span<const float> dq_fraction);
/// Includes both collars, both blades (if rigged) and the full arm subtrees.
/// @param rig Skeleton defining palette order.
/// @param left Left shoulder transform.
/// @param right Right shoulder transform.
/// @return Transforms ordered by skeleton joint index.
std::vector<SkinTransform> shoulder_palette(const Skeleton &rig,
                                            const ShoulderPose &left,
                                            const ShoulderPose &right);
/// A continuous starting mask. Override individual values for art direction.
/// @param position Bind position in metres.
/// @param pivot Joint centre in mm.
/// @param knee Select the knee falloff profile when true.
/// @return Suggested dual-quaternion blend fraction.
float joint_dq_fraction(Vec3 position, PointMm pivot, bool knee);
} // namespace avatelier
