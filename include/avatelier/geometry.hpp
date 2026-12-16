#pragma once
#include "avatelier/anatomy.hpp"
namespace avatelier
{
enum class Tissue
{
    bone,
    muscle,
    tendon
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
};
/// Independent authoring landmarks, in mm. Angles in degrees.
struct Girdle
{
    PointMm sternum, acromion, glenoid, medial, inferior, coracoid;
};
Girdle shoulder_frame(const Skeleton &rig, Side side, double elevation_deg = 0);
/// Quadriceps to tibial tuberosity via the patella. Frontal +Z, flexion in degrees.
std::vector<PointMm> knee_path(const Skeleton &rig, Side side, double flexion_deg = 0);
/// Optional modelling proxies. Does not replace the fitting surface or skin it.
std::vector<AnatomyPart> anatomy_geometry(const BodyRecipe &recipe);
} // namespace avatelier
