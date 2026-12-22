/** @file
 * @ingroup measurements
 * @brief Character recipes, bind snapshots and arm fitting.
 */
#pragma once
#include "avatelier/body/body.hpp"
#include "avatelier/body/mannequin.hpp"
#include <map>

namespace avatelier
{
/// Authoring inputs for one side. Scales are relative to the neutral template.
/// Radii are additive displacements in mm, not medical tissue measurements.
struct ArmControls
{
    double upper_scale = 1, forearm_scale = 1;
    double muscle_mm = 0, tendon_mm = 0, fat_mm = 0;
};
enum class Age { toddler, child, teen, adult, senior };
enum class Style { natural, anime, heroic, chibi };
/// Stature and silhouette overrides applied to an age and style preset. Zero height, head count or leg
/// fraction inherits the preset.
struct Proportions
{
    Age age = Age::adult;
    Style style = Style::natural;
    // Zero inherits the preset. Leg fraction is floor to hip / total height.
    double heads = 0, leg_fraction = 0, height_mm = 0;
    double head_width = 1, body_width = 1;
    // Inward displacement of each outer arm as a fraction of stature.
    double arm_inset = 0;
    /// Compare every stored override exactly, including the preset selectors, before reusing a
    /// generated shape.
    /// @param other Proportions to compare against.
    /// @return True if all controls match, including inherited settings.
    bool operator==(const Proportions &other) const = default;
};
/// Signed artistic controls in [-1,1]. Zero preserves the neutral template.
struct BodyShape
{
    double pelvic_flare = 0, rib_size = 0, shoulder_slope = 0, waist_curve = 0;
    // Regional defaults in mm. Explicit BodyRecipe::fat entries take precedence.
    double chest = 0, glute = 0, outer_thigh = 0, hips = 0, back = 0;
};
/// Art controls in [-1,1], relative to the shared head.
struct FaceShape
{
    double brow = 0, cheeks = 0, jaw = 0, chin = 0;
    double bridge_width = 0, alar_width = 0;
};
/// Relative facial measurements on the detailed surface.
struct FaceControls
{
    double eye_spacing = 1, eye_width = 1, nose_projection = 1, mouth_width = 1;
    /// Independent lid openings in [0,1]. Zero places both lids at the crease.
    double left_open = 1, right_open = 1;
    bool eye_colors = false;
    /// Normalized jaw opening. The maximum rotates the chin by 14 degrees.
    double jaw_open = 0;
    /// Tongue elevation gain [0,1] on the detailed oral surface.
    double tongue_lift = .5;
    FaceShape shape{};
    /// Shared gaze in degrees. Positive yaw looks towards +X, positive pitch upwards.
    bool eye_joints = false;
    double gaze_yaw = 0, gaze_pitch = 0;
    /// Normalized bilateral cheek and lip-corner lift.
    double smile = 0;
    /// Independent eyebrow lifts in [0,1].
    double left_brow = 0, right_brow = 0;
    /// Fraction of the remaining eye opening closed by a full smile.
    double smile_squint = .2;
    /// Distance from the eye midpoint along the gaze ray. Zero means parallel gaze.
    double focus_mm = 0;
    /// Close-cropped scalp pigment in rest coordinates.
    bool buzz_cut = false;
    /// Return the selected eye's remaining aperture after smile-induced squint. True selects the
    /// character's left eye.
    /// @param left Select the left lid if true and right lid otherwise.
    /// @return Aperture after squint, with zero representing a closed lid.
    double lid_open(bool left) const
    {
        return (left ? left_open : right_open) * (1 - smile_squint * smile);
    }
};
/// Forefoot length, breadth and medial arch gain relative to the template.
struct FootControls
{
    double length = 1, width = 1, arch = 1;
};
/// Palm breadth, digit reach and digit girth relative to the template.
struct HandControls
{
    double width = 1, length = 1, thickness = 1;
};
/// Character-local sides. Left is +X in the template's forward +Z frame.
struct BodyRecipe
{
    Dimensions dimensions{};
    ArmControls left{}, right{};
    LegControls legs{};
    /// Per-part girth multipliers, e.g. quadriceps.L. Valid range 0.5 to 1.6.
    std::map<std::string, double> muscles;
    /// Regional additional subcutaneous thickness in mm. Valid range 0 to 25.
    std::map<std::string, double> fat;
    /// Landmark relief gain on the continuous skin only, from 0 to 1.5.
    double definition = 1;
    Proportions proportions{};
    BodyShape shape{};
    /// Dense procedural surface for close-up rendering.
    bool detailed = false;
    FaceControls face{};
    /// Append three joints per digit after the 25 core joints.
    bool finger_joints = false;
    FootControls foot{};
    /// Append two hallux and three lesser-toe segments on each foot.
    bool toe_joints = false;
    /// Append two posterior skin drivers after all other character joints.
    bool scapula_joints = false;
    HandControls hand{};
};
/// Editable artistic starting points with the same joint hierarchy.
/// @return An independent male preset with a 1780 mm stature.
inline BodyRecipe male_recipe()
{
    BodyRecipe r;
    r.dimensions = {1780, 450, 1000, 830, 970};
    r.proportions.arm_inset = .034;
    r.left = r.right = ArmControls{1.02, 1.03};
    r.legs = {1.01, 1.02, .98};
    r.face.shape = {.78, -.24, .78, .6};
    r.face.shape.bridge_width = .55;
    r.face.shape.alar_width = .48;
    r.face.nose_projection = 1.08;
    r.face.mouth_width = 1.04;
    r.shape = {-.55, 1, -.55, -.45, 4, 2, 0, 0, 4};
    return r;
}
/// Create an editable 1650 mm female starting recipe with regional, limb and facial defaults. Each call
/// returns an independent value.
/// @return A female preset with the same base joint hierarchy as male_recipe().
inline BodyRecipe female_recipe()
{
    BodyRecipe r;
    r.dimensions = {1650, 380, 900, 710, 990};
    r.proportions.arm_inset = .039;
    r.left = r.right = ArmControls{.98, .97};
    r.legs = {1.02, .99, 1.10};
    r.face.shape = {-.35, .62, -.64, -.35};
    r.face.shape.bridge_width = -.45;
    r.face.shape.alar_width = -.42;
    r.face.eye_width = 1.07;
    r.face.nose_projection = .83;
    r.face.mouth_width = .96;
    r.hand = {.93, .97, .95};
    r.foot = {.94, .93, 1.05};
    r.shape = {1, -1, .85, 1, 22, 14, 9, 7, 1};
    return r;
}
/// Bind-space landmarks in mm and index loops into the owning snapshot.
struct ArmSnapshot
{
    PointMm shoulder, elbow, wrist;
    PointMm origin, insertion;
    Mannequin::Loop upper_ring, elbow_ring, forearm_ring;
    double upper_mm, forearm_mm;
};
/// Value snapshot. Does not borrow input data or require a graphics context.
struct BodySnapshot
{
    Mannequin mesh;
    Skeleton skeleton;
    ArmSnapshot left, right;
};
/// Build from neutral coordinates every time. Throws invalid_argument on invalid inputs.
/// @param recipe Dimensions and per-side controls. Left is the character's positive X side.
/// @return Owned measurement mesh, bind skeleton and both arm snapshots.
/// @see build_character for a continuous skinned surface.
BodySnapshot evaluate_body(const BodyRecipe &recipe);
enum class Side
{
    left,
    right
};
/// Fit only muscle_mm on the selected side. The returned weight maps to [0,20] mm.
/// Other controls stay locked. No recipe mutation, even on success.
/// @param recipe Baseline measurements and locked controls.
/// @param side Arm to measure.
/// @param target_mm Requested upper-arm circumference in mm.
/// @param tolerance_mm Absolute error allowance in mm.
/// @return Result of fit_channel. On success set the selected arm's muscle_mm to 20 times
/// the returned weight and evaluate the updated recipe again.
Fit fit_upper_arm(const BodyRecipe &recipe, Side side, double target_mm, double tolerance_mm = 0.1);
} // namespace avatelier
