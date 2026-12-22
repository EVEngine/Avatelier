/** @file
 * @ingroup physiology
 * @brief Shoulder geometry and pose constraints.
 */
#pragma once
#include "avatelier/body/character.hpp"
#include <span>
namespace avatelier
{
/// Rigid maps from bind coordinates (mm). Elevation is relative to the template arm.
struct ShoulderPose
{
    Girdle rest, frame;
    PointMm axis;
    double collar_rad{}, blade_rad{}, tilt_rad{}, lift_rad{}, twist_rad{}, contact_rad{};
    PointMm clavicle(PointMm) const;
    PointMm scapula(PointMm) const;
    /// Fractional rotation and joint travel for blended muscle attachments.
    PointMm arm(PointMm, double weight = 1) const;
};
/// Frontal lift in [0,150] degrees. Includes coupled external rotation.
ShoulderPose shoulder_pose(const Skeleton &, Side, double degrees);
/// Posterior clearance (mm) relative to a rounded rib envelope.
struct ScapularContact
{
    double rest_mm{}, before_mm{}, after_mm{};
};
/// Adjust a fresh pose about the AC joint. parent_yaw is the subsequent
/// reach rotation around the sternum, in radians.
ScapularContact fit_scapula(ShoulderPose &, Side, std::span<const AnatomyPart>, double scale, double parent_yaw = 0);
/// Independent left/right lifts. Returns a surface snapshot retaining the bind rig.
Character pose_shoulders(const Character &bind, double left_deg, double right_deg,
                         std::span<const AnatomyPart> anatomy = {});
} // namespace avatelier
