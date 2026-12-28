/** @file
 * @ingroup posing
 * @brief Motion channels, pose solving and skinning.
 */
#pragma once
#include "avatelier/body/body_muscles.hpp"
#include <memory>
namespace avatelier
{
/// Bind-to-pose rigid frame with three basis vectors and a translation in millimetres.
struct RigidMotion
{
    PointMm x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}, translation{};
    /// Transform a bind point by the frame basis and add the translation. Both input and result use mm.
    /// @param bind_mm Model-space bind point in mm.
    /// @return Transformed model-space point in mm.
    PointMm apply(PointMm bind_mm) const;
};
/// Lower and upper limits in the native units of one named motion channel.
struct MotionAxis
{
    double min, max;
};
using Channels = std::map<std::string, double>;
/// Weighted IK goal mapping a bind point on a named frame to a desired world position, both in
/// millimetres.
struct MotionTarget
{
    std::string frame;
    PointMm bind_mm, goal_mm;
    double weight = 1;
};
enum class AutoContact
{
    off,
    audit,
    resolve
};
/// Diagnostic for a pair of anatomical parts comparing posed penetration to bind overlap in mm and
/// optionally counting face crossings.
struct ContactHit
{
    std::string first, second;
    double depth_mm, bind_mm;
    bool joint;
    size_t crossing_faces = 0, bind_crossing_faces = 0;
};
/// Inputs for a single pose solve, including starting channels, adjustable axes, foot support, IK
/// targets and contact policy.
struct MotionRequest
{
    Channels pose;
    std::vector<MotionTarget> targets;
    std::vector<std::string> free_axes;
    std::vector<Side> planted;
    double floor_mm = 0;
    bool balance = false;
    unsigned iterations = 20;
    // Moving and obstacle collision part names. Preserve existing bind overlap.
    std::vector<std::pair<std::string, std::string>> contacts;
    AutoContact automatic = AutoContact::resolve;
    // Soft deviation from initial pose in mm per channel unit.
    Channels stiffness;
    double supportMarginMm = 0; // Lateral tolerance during weight transfer.
    bool previewShoulders = false; // Skip expensive scapula surface fitting during drag only.
};
/// Solved channel values and posed frames with target, floor, balance and contact diagnostics. Inspect
/// residuals before accepting a constrained pose.
struct MotionResult
{
    Channels pose;
    std::map<std::string, RigidMotion> frames;
    Skeleton skeleton;
    PointMm center_mm{};
    double target_error_mm = 0, floor_error_mm = 0, imbalance_mm = 0, contact_correction = 0;
    std::map<std::string, double> penetration_mm;
    std::vector<ContactHit> contacts_before, contacts_after;
};
/// Muscle drive for a named axis. Activation scales force in newtons and the specified inertia in kg·m²
/// governs angular response.
struct MuscleMotor
{
    std::string muscle, axis;
    double activation = 0, max_force_n = 0, inertia_kg_m2 = 1;
};
/// Per-character integration state carrying pose, angular speeds in degrees per second and torques in
/// N·m between motion steps.
struct MotionState
{
    Channels pose, velocity_deg_s, torque_nm;
};
/// Reusable rig for one body recipe. Use a matching bind character when applying a result.
class MotionRig
{
    struct Data;
    std::shared_ptr<const Data> data;

  public:
    /// Prepare a reusable bind skeleton and motion constraints for the supplied recipe. Keep downstream
    /// skin and anatomy consistent with that recipe.
    /// @param recipe Body proportions and anatomy defining the rig.
    explicit MotionRig(const BodyRecipe &recipe);
    /// Return the rigid frame used by geometry for a named display bone.
    static std::string bone_frame(const std::string &name);
    /// Borrow the channel ranges supported by this rig. Use these names when setting pose values or
    /// selecting free axes.
    /// @return Borrowed per-channel limits for this rig.
    const std::map<std::string, MotionAxis> &axes() const;
    /// Bind frame names for the first and last vertex of a muscle or tendon.
    /// @param name Muscle or tendon part name.
    /// @return Names of the proximal and distal attachment frames.
    std::pair<std::string, std::string> attachment_frames(const std::string &name) const;
    /// Solve one pose with optional IK targets and contact constraints.
    /// @param request Channel values, target positions in mm and solver options.
    /// @return Solved pose and diagnostics. Use skin() to obtain the posed character.
    /// @note Known channels are clamped to their axis limits. Balance requires a planted foot.
    /// @throws std::invalid_argument For unknown channels, invalid goals or support, or more than 200 iterations.
    MotionResult solve(const MotionRequest &request = {}) const;
    /// Generate posed anatomical parts. Select display geometry for visualization or collision geometry
    /// for contact analysis.
    /// @param pose Solved joint frames.
    /// @param display Select detailed display parts when true.
    /// @return Transformed parts in metres with local triangle indices.
    std::vector<AnatomyPart> geometry(const MotionResult &pose, bool display) const;
    /// Sample posed muscles and the distal biceps tendon against contact bones.
    /// @param pose Solved pose to inspect.
    /// @param shoulder_faces Include triangle crossing diagnostics for selected shoulder muscles.
    /// @return Contact measurements including reference overlap.
    std::vector<ContactHit> muscle_contacts(const MotionResult &pose, bool shoulder_faces = false) const;
    /// Skin a matching bind character using the solved joint frames. Return a new character with the
    /// original vertex order. Use muscles() for additional soft-tissue deformation.
    /// @param bind Character built from the same recipe.
    /// @param pose Joint transforms from this rig.
    /// @return Posed skin with vertex correspondence preserved.
    /// @details Applies linear blend skinning to positions and normals, updates local and world joint
    /// positions, and preserves the input weights and connectivity. Neither input is modified.
    /// @throws std::invalid_argument If the skin weight count differs from the position count.
    /// @throws std::out_of_range For missing normals, joint indices, named frames or posed joints.
    Character skin(const Character &bind, const MotionResult &pose) const;
    /// Evaluate posed muscle and skin layers with named activations. Keep a separate history per
    /// character when continuing tissue motion over successive frames.
    /// @param bind Bind character matching this rig.
    /// @param pose Current motion solution.
    /// @param activation Activation keyed by muscle name.
    /// @param history Optional mutable state preserved across steps.
    /// @return Deformed layers with muscle and contact diagnostics.
    BodyMuscles muscles(const Character &bind, const MotionResult &pose, const Channels &activation, TissueHistory *history = nullptr) const;
    /// Advance the supplied motion state by the requested time in seconds.
    /// Preserve that state between frames and keep it separate for each character.
    /// @param state Pose and angular state updated in place.
    /// @param request Constraints for this step.
    /// @param motors Muscle drives acting on named axes.
    /// @param seconds Integration interval in seconds.
    /// @return Solved motion after advancing the supplied state.
    /// @note State channels override the corresponding initial request values. Motors sharing an axis
    /// must agree on inertia. Root and grip channels cannot be driven by muscle motors.
    /// @throws std::invalid_argument For invalid motors or a duration outside (0, 0.03334] seconds.
    MotionResult step(MotionState &state, MotionRequest request, std::span<const MuscleMotor> motors, double seconds) const;
};
} // namespace avatelier
