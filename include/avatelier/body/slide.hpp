/** @file
 * @ingroup physiology
 * @brief Shoulder sliding corrections.
 */
#pragma once
#include "avatelier/body/character.hpp"
namespace avatelier
{
struct ShoulderStudy;
struct ShoulderSkin
{
    Character skin;
    std::vector<Vec3> fat_inner;            // muscle/fat interface in metres
    std::vector<double> inner_mm, outer_mm; // signed normal displacements
};
/// Use matching zero-angle and posed solves for one side, before scapular_slide.
/// Replaces shoulder_support. skin.fat_mm contains the deformed thickness.
ShoulderSkin transfer_shoulder(const Character &bind, const Character &posed, Side side, const ShoulderStudy &neutral,
                               const ShoulderStudy &current);
/// Normalized arm lift (0..1), signed slide gain (-1..1).
struct ShoulderControl
{
    double lift = 0, slide = 1;
};
/// Selected moving parts in bind and elevated coordinates (metres).
struct ShoulderLayer
{
    std::vector<AnatomyPart> rest, moving;
};
/// Elevations in degrees, left then right. Supply anatomy_geometry for this rig.
ShoulderLayer shoulder_layer(const Skeleton &, const std::vector<AnatomyPart> &, double left, double right);
/// Transfer the change in posterior support depth to the upright skinned body.
Character shoulder_support(const Character &posed, const ShoulderLayer &);
/// Apply once after skinning, in upright torso coordinates. Same topology as bind.
/// Returns a snapshot with updated positions and normals, retaining bind rig data.
Character scapular_slide(const Character &bind, const Character &posed, ShoulderControl left, ShoulderControl right);
/// Bind-space corrective for the specified shoulder angles in degrees.
Character shoulder_slide_target(const Character &bind, double left, double right);
} // namespace avatelier
