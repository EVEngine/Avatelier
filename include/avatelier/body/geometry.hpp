/** @file
 * @ingroup measurements
 * @brief Anatomical parts and display geometry.
 */
#pragma once
#include "avatelier/body/anatomy.hpp"
namespace avatelier
{
enum class Tissue
{
    bone,
    muscle,
    tendon,
    fat,
    skin
};
/// Closed component, in metres, with zero-based face indices local to this part.
struct AnatomyPart
{
    std::string name;
    Tissue tissue;
    std::vector<float> xyz;
    std::vector<std::array<std::uint32_t, 3>> triangles;
    /// Optional parent control for a separately adjustable muscle bundle.
    std::string group{};
    /// Number of transverse samples per row of each face, zero for a loft.
    unsigned sheetColumns=0;
    /// Enable sliding deltopectoral seam constraints for the shoulder study.
    bool deltopectoral = false;
    bool elasticInsertion = false;
    /// Neutral volume is already included in the exterior cage.
    bool embedded = false;
};
/// Independent authoring landmarks, in mm. Angles in degrees.
struct Girdle
{
    PointMm sternum, acromion, glenoid, medial, inferior, coracoid;
};
Girdle shoulder_frame(const Skeleton &rig, Side side, double elevation_deg = 0);
/// Quadriceps to tibial tuberosity via the patella. Frontal +Z, flexion in degrees.
std::vector<PointMm> knee_path(const Skeleton &rig, Side side, double flexion_deg = 0);
/// Sagittal bone-only study, angles in degrees. Returns the selected hip
/// bone, femur, tibia, fibula and patella. Hip and knee flexion are positive.
std::vector<AnatomyPart> leg_joint_geometry(const BodyRecipe &recipe, Side side, double hip_deg, double knee_deg);
/// Display and OBJ export only. The topology differs from solver meshes.
std::vector<AnatomyPart> display_anatomy_geometry(const BodyRecipe &recipe);
/// Contact and attachment geometry. Pass these meshes to the tissue solvers.
std::vector<AnatomyPart> anatomy_geometry(const BodyRecipe &recipe);
} // namespace avatelier
