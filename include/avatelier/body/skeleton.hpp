/** @file
 * @ingroup measurements
 * @brief Bind hierarchy and limb proportions.
 */
#pragma once
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>
namespace avatelier
{
/// Cartesian point or displacement in millimetres. Convert to metres before combining with character
/// mesh positions.
struct PointMm
{
    double x = 0, y = 0, z = 0;
};
/// Symmetric length ratios. The ankle and upper chest stay fixed in height.
struct LegControls
{
    double thigh_scale = 1, shin_scale = 1;
    /// Hip joint spacing relative to the height-scaled template (0.9 to 1.15).
    double hip_span_scale = 1;
};
/// Parent precedes child. Bind axes are parallel to the model axes (Y up).
struct Joint
{
    std::string name;
    int parent;
    PointMm local_mm, world_mm;
};
/// Ordered joint hierarchy with parent-relative and model-space positions in millimetres. A parent
/// precedes its children.
struct Skeleton
{
    std::vector<Joint> joints;
    /// Borrow the joint with the exact supplied name. Throws std::out_of_range if no joint matches.
    /// @param name Case-sensitive joint name.
    /// @return A reference into the joint array.
    const Joint &at(std::string_view name) const;
    /// Interpolate from parent to child, then offset in the segment's local frame.
    /// Lateral is perpendicular to the segment and model forward, depth points forward.
    /// @param child Distal joint with a valid parent.
    /// @param fraction Position from parent (0) to child (1).
    /// @param lateral_mm Side offset in mm.
    /// @param depth_mm Forward offset in mm.
    /// @return Offset point on the selected segment in mm.
    /// @throws std::out_of_range If the child is unknown.
    /// @throws std::invalid_argument For the root, a fraction outside [0,1] or non-finite offsets.
    PointMm attachment(std::string_view child, double fraction, double lateral_mm = 0, double depth_mm = 0) const;
};
} // namespace avatelier
