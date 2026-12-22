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
/// Signed distance in mm and surface normal for the selected component. Component -1 indicates no
/// result inside the query band.
struct FieldSample
{
    double distance_mm;
    PointMm normal;
    int component; // -1 outside the requested band
};
/// Immutable signed-distance field for closed anatomical meshes. Negative values indicate interiors and
/// the minimum combines components.
class TissueField
{
    struct Data;
    std::shared_ptr<const Data> data;

  public:
    /// Build an independent spatial index from metre-scale triangle meshes. Invalid coordinates or
    /// malformed geometry raise std::invalid_argument.
    /// @param surfaces Closed anatomical components with coordinates in metres.
    explicit TissueField(std::span<const AnatomyPart> surfaces);
    /// Query a model-space point in mm within band_mm. Check the returned component before using the
    /// normal or distance.
    /// @param p Query point in mm.
    /// @param band_mm Positive finite search radius in mm.
    /// @return Distance and normal, with component -1 outside the band.
    FieldSample sample(PointMm p, double band_mm = 1e6) const;
    /// Proper non-coplanar triangle crossing, excluding mere touching.
    /// @param a First triangle vertex in mm.
    /// @param b Second triangle vertex in mm.
    /// @param c Third triangle vertex in mm.
    /// @return True for a proper crossing, excluding mere contact.
    bool crosses(PointMm a, PointMm b, PointMm c) const;
    /// Last surface hit along the displacement of a translating triangle.
    /// Result is a fraction in [0,1], zero for a clear sweep.
    /// @param a First vertex in mm.
    /// @param b Second vertex in mm.
    /// @param c Third vertex in mm.
    /// @param displacement Shared translation of all three vertices in mm.
    /// @return Last intersection fraction or zero for a clear sweep.
    double sweep(PointMm a, PointMm b, PointMm c, PointMm displacement) const;
};
/// Continuous skin collision record identifying a triangle, impact fraction and remaining displacement
/// in mm.
struct SkinHit
{
    std::array<unsigned,3> face;
    double time;
    PointMm remaining_mm;
};
/// Continuous triangle contact under linear vertex motion. Conservative lower
/// bound on first impact in [0,1], or 2 if separated throughout.
/// @param start Initial skin.
/// @param end Final skin with matching topology.
/// @param from Initial obstacle mesh.
/// @param to Final obstacle with matching topology.
/// @param hits Optional output list of triangle impacts.
/// @return Lower bound on first impact in [0,1], or 2 if separated.
double skin_impact(const Character &start, const Character &end, const AnatomyPart &from, const AnatomyPart &to, std::vector<SkinHit> *hits = nullptr);
enum class ShoulderMotion
{
    lift,
    reach,
    twist
};
/// One segment of skin transport history. The parent pointer links prior segments for reconstructing
/// cumulative motion.
struct SkinStep
{
    double from = 0;
    std::vector<float> delta;
    std::shared_ptr<const SkinStep> parent;
};
/// Research snapshot for one shoulder pose. Contains reference and solved geometry, optional layer
/// state, and diagnostics for compression, volume and inversions.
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
/// Solve one quasistatic lift, reach or twist in degrees. Surfaces use metres. Enable local and solid
/// for tetrahedral constraints. Element indices refer to solid_nodes_mm with VTK winding.
/// @param rig Bind skeleton.
/// @param parts Matching anatomy.
/// @param side Shoulder to solve.
/// @param motion Lift, reach or twist.
/// @param degrees Angle relative to bind in degrees.
/// @param local Enable local deformation constraints.
/// @param solid Enable the solid tetrahedral model.
/// @param rebuild Rebuild the experimental topology.
/// @param fibers Include fibre constraints.
/// @return Solved surfaces and diagnostics for the selected constraints.
/// @note The tetrahedral error compares against a regularized positive volume target,
/// including cells that were folded in the bind pose.
ShoulderStudy solve_shoulder(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side, ShoulderMotion motion, double degrees,
                             bool local = true, bool solid = false, bool rebuild = false, bool fibers = false);
/// Apply opposing fascia contact loads to a fibre-based shoulder prediction at the requested angle in
/// degrees. Supply predictor to retain the initial solve for comparison.
/// @param rig Bind skeleton.
/// @param parts Matching anatomy.
/// @param side Shoulder to solve.
/// @param motion Motion family.
/// @param degrees Angle in degrees.
/// @param predictor Optional output for the pre-contact prediction.
/// @return Fascia-adjusted solution after contact load backtracking.
ShoulderStudy solve_fascia(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side, ShoulderMotion motion, double degrees,
                           ShoulderStudy *predictor = nullptr);
/// Generate a muscle-only candidate at the specified angle in degrees for comparison with layered
/// contact results.
/// @param rig Bind skeleton.
/// @param parts Matching anatomy.
/// @param side Shoulder to solve.
/// @param motion Motion family.
/// @param degrees Angle in degrees.
/// @return Muscle geometry and diagnostics before layered correction.
ShoulderStudy contact_proposal(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side, ShoulderMotion motion, double degrees);
/// Fit shoulder layers to the supplied body dimensions and pose in degrees. Enable regional wrapping,
/// coupling or separate layers to compare experimental models.
/// @param rig Bind skeleton.
/// @param parts Matching anatomy.
/// @param side Shoulder to solve.
/// @param motion Motion family.
/// @param degrees Angle in degrees.
/// @param dims Body dimensions for fitting the layers.
/// @param predictor Optional output for the preceding fascia solve.
/// @param regional_wrap Use regional wrapping.
/// @param coupled Couple adjacent tissue responses.
/// @param layered Enable the layered model.
/// @return Layered geometry and contact diagnostics.
ShoulderStudy solve_layers(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side, ShoulderMotion motion, double degrees,
                           const Dimensions &dims, ShoulderStudy *predictor = nullptr, bool regional_wrap = false,
                           bool coupled = false, bool layered = false);
/// Advance an ordered pose sequence using a matching seed and previous study. Pass a null previous
/// pointer after reset or rig changes. Keep registration for export separate from this history.
/// @param rig Bind skeleton.
/// @param parts Matching anatomy.
/// @param side Shoulder to solve.
/// @param motion Motion family.
/// @param degrees Angle in degrees.
/// @param dims Body dimensions.
/// @param seed Reference solid with matching topology.
/// @param previous Previous unregistered result or null on reset.
/// @param shared_cap Share the shoulder cap.
/// @param unified Use a unified solid.
/// @param rhythm Enable arm rhythm with the unified solid.
/// @param volumetric Use volumetric tissue with rhythm.
/// @param compartments Separate volumetric compartments.
/// @param active_arm Activate the compartmental arm model.
/// @param templated Use the matched active-arm template.
/// @param linked Link the templated arm and shoulder.
/// @param fixed_skin Register material skin on the linked model.
/// @param membrane Enable the fixed-skin membrane.
/// @param sliding Permit membrane sliding.
/// @param dynamic_skin Enable dynamics on the sliding membrane.
/// @param recovery Recovery mode 0 to 4, nonzero requires dynamic skin.
/// @return New study to retain as history for the next pose.
/// @throws std::invalid_argument For incompatible topology, history or feature combinations.
/// @note Enable each feature from unified through dynamic_skin in declaration order.
/// A nonzero recovery mode also requires dynamic_skin. Reset history when changing the model.
ShoulderStudy advance_shoulder(const Skeleton &rig, std::span<const AnatomyPart> parts, Side side,
                               ShoulderMotion motion, double degrees, const Dimensions &dims, const ShoulderStudy &seed,
                               const ShoulderStudy *previous, bool shared_cap = false, bool unified = false,
                               bool rhythm = false, bool volumetric = false, bool compartments = false, bool active_arm = false, bool templated = false, bool linked = false, bool fixed_skin = false, bool membrane = false, bool sliding = false, bool dynamic_skin = false, int recovery = 0);
/// Warp the unposed skeleton and matching anatomy in place before generating shoulder seeds. Apply once
/// and retain the returned thoracic correction in mm.
/// @param rig Bind skeleton adjusted in place.
/// @param parts Matching anatomy warped in place.
/// @return Applied registration correction in mm.
PointMm bind_thorax(Skeleton &rig, std::span<AnatomyPart> parts);
/// Register the posed study in place for export and return the correction in mm. Work on a copy if the
/// unregistered state will seed the next solve.
/// @param s Posed study to modify for export.
/// @param rig Reference skeleton.
/// @param side Shoulder to register.
/// @return Thoracic correction in mm for the selected side.
PointMm register_thorax(ShoulderStudy &s,const Skeleton &rig,Side side);
/// Extract an enclosing shoulder surface at the requested sampling pitch in mm. Finer spacing increases
/// sampling cost.
/// @param study Solved shoulder geometry.
/// @param pitch_mm Sampling pitch in mm.
/// @return An envelope mesh in metres.
AnatomyPart shoulder_envelope(const ShoulderStudy &study, double pitch_mm = 5.);
/// Compute muscle mesh volume in cubic millimetres from the part's metre-scale triangles.
/// @param part Triangulated muscle surface in metres.
/// @return Enclosed volume in cubic millimetres.
double muscle_volume_mm3(const AnatomyPart &part);
} // namespace avatelier
