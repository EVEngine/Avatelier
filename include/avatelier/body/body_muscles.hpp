/** @file
 * @ingroup physiology
 * @brief Posed muscle geometry and activation.
 */
#pragma once
#include "avatelier/body/slide.hpp"
#include <map>
#include <span>

namespace avatelier
{
/// Fixed-pose contraction of a belly, with optional prescribed attachment
/// displacements in millimetres. The posed bones and skin are supplied by the caller.
struct MuscleDrive
{
    double activation = 0;
    PointMm origin_mm{}, insertion_mm{};
};
/// One history per continuous sequence. Reset on cuts or topology changes.
struct TissueHistory {
    Character skin;
    std::vector<AnatomyPart> muscles;
    std::vector<Vec3> base;
    std::vector<bool> active;
};
/// Output of a whole-body muscle solve, including deformed layers and diagnostics for contact, volume
/// preservation and passive motion.
struct BodyMuscles
{
    ShoulderSkin layers;
    double first_impact=2, peak_step_mm=0, raw_step_mm=0;
    std::vector<Vec3> transport_mm;
    // Neutral clearance offset along smoothed posed normals, excluded from contraction displacement.
    std::vector<double> fit_mm;
    double peak_reaction_mm = 0;
    /// Tangential displacement at the fascia/fat interface, on the skin topology.
    std::vector<Vec3> fascia_slide_mm;
    /// Skin-side tangential motion after shear through the fat pad (mm).
    std::vector<Vec3> skin_slide_mm;
    size_t secondary_solids = 0, fascia_contacts = 0;
    double peak_fascia_slip_mm = 0;
    std::vector<AnatomyPart> muscles, tendons, bones;
    size_t solids = 0, tetrahedra = 0, inversions = 0, contact_samples = 0;
    /// Driven tetrahedra and active sphere constraints summed over pressure sweeps.
    size_t interior_spheres = 0, bone_sphere_contacts = 0, muscle_sphere_contacts = 0;
    size_t passive_solids = 0, passive_spheres = 0;
    double passive_displacement_mm = 0;
    double peak_bone_sphere_mm = 0, peak_muscle_sphere_mm = 0;
    double mean_local_error = 0, max_volume_error = 0, peak_contact_mm = 0;
};
/// Pass matching posed surfaces in metres, including bones. The six shoulder
/// groups keep their specialized topology and can be supplied already solved.
/// All other muscle lofts use the 24-sample anatomy_geometry format.
/// @param posed Skinned character before the muscle pass.
/// @param anatomy Posed anatomy including bone obstacles.
/// @param drives Activation and deformation controls keyed by muscle.
/// @param passive_neighbors Include response of adjacent passive tissue.
/// @param history Optional persistent state updated across frames.
/// @return Solved layers and contact and volume diagnostics.
BodyMuscles solve_body_muscles(const Character &posed, std::span<const AnatomyPart> anatomy,
                               const std::map<std::string, MuscleDrive> &drives, bool passive_neighbors = false, TissueHistory *history = nullptr);
/// Snapshot from the straight-arm bind, flexion in degrees [0,110].
/// @param bind Character in straight-arm bind pose.
/// @param anatomy Matching bind anatomy.
/// @param side Arm to bend.
/// @param degrees Elbow flexion from 0 to 110 degrees.
/// @return A muscle snapshot at the requested elbow angle.
BodyMuscles flex_elbow(const Character &bind, std::span<const AnatomyPart> anatomy, Side side, double degrees);
} // namespace avatelier
