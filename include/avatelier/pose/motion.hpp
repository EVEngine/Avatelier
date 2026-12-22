/** @file
 * @ingroup posing
 * @brief Motion channels, pose solving and skinning.
 */
#pragma once
#include "avatelier/body/body_muscles.hpp"
#include <memory>
namespace avatelier
{
struct RigidMotion
{
    PointMm x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}, translation{};
    PointMm apply(PointMm bind_mm) const;
};
struct MotionAxis
{
    double min, max;
};
using Channels = std::map<std::string, double>;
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
struct ContactHit
{
    std::string first, second;
    double depth_mm, bind_mm;
    bool joint;
    size_t crossing_faces = 0, bind_crossing_faces = 0;
};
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
struct MuscleMotor
{
    std::string muscle, axis;
    double activation = 0, max_force_n = 0, inertia_kg_m2 = 1;
};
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
    explicit MotionRig(const BodyRecipe &recipe);
    const std::map<std::string, MotionAxis> &axes() const;
    /// Bind frame names for the first and last vertex of a muscle or tendon.
    std::pair<std::string, std::string> attachment_frames(const std::string &name) const;
    /// Solve one pose with optional IK targets and contact constraints.
    /// @param request Channel values, target positions in mm and solver options.
    /// @return Solved pose and diagnostics. Use skin() to obtain the posed character.
    MotionResult solve(const MotionRequest &request = {}) const;
    std::vector<AnatomyPart> geometry(const MotionResult &, bool display) const;
    /// Sample posed muscles and the distal biceps tendon against contact bones.
    std::vector<ContactHit> muscle_contacts(const MotionResult &, bool shoulder_faces = false) const;
    Character skin(const Character &bind, const MotionResult &) const;
    BodyMuscles muscles(const Character &bind, const MotionResult &, const Channels &activation, TissueHistory *history = nullptr) const;
    /// Advance the supplied motion state by the requested time in seconds.
    /// Preserve that state between frames and keep it separate for each character.
    MotionResult step(MotionState &, MotionRequest, std::span<const MuscleMotor>, double seconds) const;
};
} // namespace avatelier
