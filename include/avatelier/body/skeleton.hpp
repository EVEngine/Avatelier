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
struct Skeleton
{
    std::vector<Joint> joints;
    const Joint &at(std::string_view name) const;
    /// Interpolate from parent to child, then offset in the segment's local frame.
    /// Lateral is perpendicular to the segment and model forward, depth points forward.
    PointMm attachment(std::string_view child, double fraction, double lateral_mm = 0, double depth_mm = 0) const;
};
} // namespace avatelier
