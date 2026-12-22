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
    /// Map a bind point in mm through the collar's rotation about the medial clavicle.
    /// @param point Bind point in mm.
    /// @return Posed clavicle point in mm.
    PointMm clavicle(PointMm point) const;
    /// Transform a bind point in mm with the shoulder blade, including its travel and tilt.
    /// @param point Bind point in mm.
    /// @return Posed scapular point in mm.
    PointMm scapula(PointMm point) const;
    /// Fractional rotation and joint travel for blended muscle attachments.
    /// @param point Bind attachment point in mm.
    /// @param weight Fraction of the arm transform to apply.
    /// @return Blended attachment position in mm.
    PointMm arm(PointMm point, double weight = 1) const;
};
/// Frontal lift in [0,150] degrees. Includes coupled external rotation.
/// @param rig Skeleton defining the neutral girdle.
/// @param side Shoulder to lift.
/// @param degrees Elevation from 0 to 150 degrees.
/// @return Rigid shoulder maps and rotation diagnostics.
ShoulderPose shoulder_pose(const Skeleton &rig, Side side, double degrees);
/// Posterior clearance (mm) relative to a rounded rib envelope.
struct ScapularContact
{
    double rest_mm{}, before_mm{}, after_mm{};
};
/// Adjust a fresh pose about the AC joint. parent_yaw is the subsequent
/// reach rotation around the sternum, in radians.
/// @param pose Fresh pose adjusted in place.
/// @param side Character side to fit.
/// @param parts Anatomical meshes defining the rib envelope.
/// @param scale Body scale relative to the reference rig.
/// @param parent_yaw Subsequent sternum rotation in radians.
/// @return Rest, initial and corrected clearance in mm.
ScapularContact fit_scapula(ShoulderPose &pose, Side side, std::span<const AnatomyPart> parts, double scale, double parent_yaw = 0);
/// Independent left/right lifts. Returns a surface snapshot retaining the bind rig.
/// @param bind Weighted reference character.
/// @param left_deg Left elevation in degrees.
/// @param right_deg Right elevation in degrees.
/// @param anatomy Optional contact geometry for scapular fitting.
/// @return Posed skin with the original bind hierarchy.
Character pose_shoulders(const Character &bind, double left_deg, double right_deg,
                         std::span<const AnatomyPart> anatomy = {});
} // namespace avatelier
