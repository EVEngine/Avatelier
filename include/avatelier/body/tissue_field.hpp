/** @file
 * @ingroup physiology
 * @brief Spatial tissue fields and deformation diagnostics.
 */
#pragma once
#include "avatelier/body/geometry.hpp"
#include "avatelier/body/shoulder.hpp"
#include <memory>
#include <span>
namespace avatelier
{
struct FieldSample
{
    double distance_mm;
    PointMm normal;
    int component; // -1 outside the requested band
};
// Immutable mesh field. Closed components, negative inside, union by minimum.
class TissueField
{
    struct Data;
    std::shared_ptr<const Data> data;

  public:
    explicit TissueField(std::span<const AnatomyPart> surfaces);
    FieldSample sample(PointMm p, double band_mm = 1e6) const;
    /// Proper non-coplanar triangle crossing, excluding mere touching.
    bool crosses(PointMm a, PointMm b, PointMm c) const;
    /// Last surface hit along the displacement of a translating triangle.
    /// Result is a fraction in [0,1], zero for a clear sweep.
    double sweep(PointMm a, PointMm b, PointMm c, PointMm displacement) const;
};
struct SkinHit
{
    std::array<unsigned,3> face;
    double time;
    PointMm remaining_mm;
};
/// Continuous triangle contact under linear vertex motion. Conservative lower
/// bound on first impact in [0,1], or 2 if separated throughout.
double skin_impact(const Character &start, const Character &end, const AnatomyPart &from, const AnatomyPart &to, std::vector<SkinHit> *hits = nullptr);
enum class ShoulderMotion
{
    lift,
    reach,
    twist
};
struct SkinStep
{
    double from = 0;
    std::vector<float> delta;
    std::shared_ptr<const SkinStep> parent;
};
struct ShoulderStudy
{
    std::vector<AnatomyPart> bones, rest, driven, solved;
    // Unseated targets for diagnostics. driven contains the locked anchors.
    std::vector<AnatomyPart> raw;
    ScapularContact scapular_clearance;
    double max_anchor_shift_mm = 0;
    double max_volume_error = 0;
    double mean_slide_mm = 0;
    double peak_compression = 0;
    double local_error = 0, min_ratio = 1, tendon_strain = 0;
    int bind_inverted = 0, flips23 = 0;
    double bind_min_quality = 1;
    std::vector<PointMm> bind_mm, transfer_mm;
    std::vector<std::array<int, 3>> tendon_faces, aponeurosis_faces;
    std::vector<std::vector<int>> fibers;
    std::vector<double> fiber_strain;
    std::vector<std::array<int, 3>> footprints;
    double trap_compression = 0, overlap_mm = 0;
    std::vector<double> membrane_mm;
    double membrane_shift_mm = 0;
    // Shared external sheet and its distributed deep footprint.
    bool compartments = false;
    bool linked = false, fixed_skin = false, membrane = false, sliding = false;
    std::vector<double> skin_friction, skin_tether, slip_mm, slip_total;
    std::vector<PointMm> shear_memory;
    bool dynamic_skin = false;
    int recovery = 0;
    std::vector<PointMm> neutral_bed, material_rest, material_flow;
    std::vector<double> fascia_compliance;
    double inverse_error_mm = 0;
    std::vector<PointMm> viscous_slip;
    std::vector<PointMm> skin_velocity_mm_s;
    std::vector<unsigned char> skin_sticking;
    ShoulderMotion skin_motion{};
    double skin_angle = 0, skin_deficit = 0;
    int skin_thin = 0, skin_residual = 0, skin_pairs = 0, skin_limited = 0;
    std::vector<float> material_xyz;
    std::shared_ptr<const SkinStep> path_step;
    AnatomyPart skin_bind{};
    PointMm bind_pivot{}, bind_axis{};
    std::vector<double> skin_weights;
    double opening = 0, reverse_mm = 0;
    int coupling_columns = 0;
    AnatomyPart pectoral_sheet;
    bool templated = false;
    int edge_hits_ccd = 0;
    std::vector<PointMm> sheet_bind;
    bool active_arm = false;
    AnatomyPart arm_sheet;
    std::vector<double> fiber_rest;
    double sheet_slip = 0, peak_activation = 0;
    int swept_hits = 0;
    AnatomyPart septa;
    std::vector<double> regional_depth;
    bool volumetric = false;
    std::vector<PointMm> arm_nodes_mm, fat_grid;
    std::vector<std::array<int, 4>> arm_cells;
    std::vector<std::array<int, 8>> fat_cells;
    std::vector<std::array<int, 2>> arm_tendons;
    std::vector<double> arm_rest6, arm_rest_length, fat_mass;
    double arm_min = 0, arm_volume_mm3 = 0, arm_reference_mm3 = 0, arm_strain = 0;
    int arm_inverted = 0;
    std::vector<AnatomyPart> arm_heads;
    double arm_support = 1.;
    int cap_node_start = 0, cap_tet_start = 0, pre_cap_flips = 0;
    double pre_cap_error = 0, cap_min_mm3 = 0, cap_slide_mm = 0, fat_moved_mm3 = 0, fat_balance_mm3 = 0;
    std::vector<PointMm> predictor_nodes, cap_anchors, cap_fascia;
    std::vector<double> cap_rest, cap_lengths, cap_fat_mm, cap_gaps_mm;
    AnatomyPart deltoid_surface{};
    std::vector<int> cap_attachment;
    std::vector<double> cap_offsets_mm;
    AnatomyPart adipose_surface{}, skin_surface{};
    int interface_hits = 0;
    std::vector<PointMm> fascia_mm;
    std::vector<std::array<int, 3>> anterior_fold, posterior_fold, fascia_faces;
    int tetrahedra = 0, inverted_tets = 0;
    double tet_error = 0;
    std::vector<PointMm> solid_nodes_mm, tet_flips_mm;
    std::vector<std::array<int, 4>> elements;
    int probes = 0, inversions = 0;
    std::string worst_group;
    std::vector<PointMm> inverted_centers_mm;
};
// Quasistatic pose relative to the template arm. Surfaces in metres.
// Set local and solid to true for experimental fibre/tetrahedron constraints.
// elements use VTK winding and index solid_nodes_mm. tet_error measures
// deviation from the regularized positive target, including folded bind cells.
ShoulderStudy solve_shoulder(const Skeleton &, std::span<const AnatomyPart>, Side, ShoulderMotion, double degrees,
                             bool local = true, bool solid = false, bool rebuild = false, bool fibers = false);
ShoulderStudy solve_fascia(const Skeleton &, std::span<const AnatomyPart>, Side, ShoulderMotion, double,
                           ShoulderStudy *predictor = nullptr);
// Muscle-only candidate for replaying the layered contact comparison.
ShoulderStudy contact_proposal(const Skeleton &, std::span<const AnatomyPart>, Side, ShoulderMotion, double);
ShoulderStudy solve_layers(const Skeleton &, std::span<const AnatomyPart>, Side, ShoulderMotion, double,
                           const Dimensions &, ShoulderStudy *predictor = nullptr, bool regional_wrap = false,
                           bool coupled = false, bool layered = false);
// Ordered quasistatic step. Pass null history on reset or a change of rig.
ShoulderStudy advance_shoulder(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side,
                               ShoulderMotion motion, double degrees, const Dimensions &dims, const ShoulderStudy &seed,
                               const ShoulderStudy *previous, bool shared_cap = false, bool unified = false,
                               bool rhythm = false, bool volumetric = false, bool compartments = false, bool active_arm = false, bool templated = false, bool linked = false, bool fixed_skin = false, bool membrane = false, bool sliding = false, bool dynamic_skin = false, int recovery = 0);
// Apply once to an unposed skeleton and matching anatomy, before generating seeds.
PointMm bind_thorax(Skeleton &rig, std::span<AnatomyPart> parts);
// Register posed geometry for export. Keep the unregistered state for continuation.
PointMm register_thorax(ShoulderStudy &s,const Skeleton &rig,Side side);
AnatomyPart shoulder_envelope(const ShoulderStudy &, double pitch_mm = 5.);
double muscle_volume_mm3(const AnatomyPart &);
} // namespace avatelier
