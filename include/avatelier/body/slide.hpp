/** @file
 * @ingroup physiology
 * @brief Shoulder sliding corrections.
 */
#pragma once
#include "avatelier/body/character.hpp"
namespace avatelier
{
struct ShoulderStudy;
/// Shoulder transfer output containing the outer skin, inner fat boundary in metres and signed normal
/// displacements in mm.
struct ShoulderSkin
{
    Character skin;
    std::vector<Vec3> fat_inner;            // muscle/fat interface in metres
    std::vector<double> inner_mm, outer_mm; // signed normal displacements
};
/// Use matching zero-angle and posed solves for one side, before scapular_slide.
/// Replaces shoulder_support. skin.fat_mm contains the deformed thickness.
/// @param bind Original weighted skin.
/// @param posed Matching posed mesh before sliding.
/// @param side Shoulder to transfer.
/// @param neutral Reference study at zero angle.
/// @param current Study for the current pose.
/// @return Deformed skin, inner fat interface and layer displacements.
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
/// @param rig Bind hierarchy.
/// @param parts Matching contact geometry.
/// @param left Left elevation in degrees.
/// @param right Right elevation in degrees.
/// @return Matched rest and elevated support surfaces.
ShoulderLayer shoulder_layer(const Skeleton &rig, const std::vector<AnatomyPart> &parts, double left, double right);
/// Transfer the change in posterior support depth to the upright skinned body.
/// @param posed Upright skinned mesh.
/// @param layer Rest and moving support surfaces.
/// @return Character adjusted for posterior support changes.
Character shoulder_support(const Character &posed, const ShoulderLayer &layer);
/// Apply once after skinning, in upright torso coordinates. Same topology as bind.
/// Returns a snapshot with updated positions and normals, retaining bind rig data.
/// @param bind Original weighted mesh.
/// @param posed Matching upright character after skinning.
/// @param left Left lift and slide gain.
/// @param right Right lift and slide gain.
/// @return Character with the sliding correction applied once.
Character scapular_slide(const Character &bind, const Character &posed, ShoulderControl left, ShoulderControl right);
/// Bind-space corrective for the specified shoulder angles in degrees.
/// @param bind Weighted character in bind pose.
/// @param left Left elevation in degrees.
/// @param right Right elevation in degrees.
/// @return Corrective shape in bind coordinates.
Character shoulder_slide_target(const Character &bind, double left, double right);
} // namespace avatelier
