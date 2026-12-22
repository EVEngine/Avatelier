/** @file
 * @ingroup measurements
 * @brief Continuous skin, joint weights and binary glTF export.
 */
#pragma once
#include "avatelier/body/geometry.hpp"
#include <iosfwd>
#include <optional>
#include <string_view>
namespace avatelier
{
/// Up to four joint indices into Character::skeleton. Unit-sum linear blend weights.
struct SkinWeight
{
    std::array<std::uint16_t, 4> joints{};
    std::array<float, 4> weights{};
};
using Vec3 = std::array<float, 3>;
/// Unified bind surface in metres. The legacy fitting mannequin remains independent.
struct Character
{
    Skeleton skeleton;
    std::array<double, 4> eye_rotation{0, 0, 0, 1};
    std::vector<Vec3> positions, normals;
    std::vector<std::array<std::uint32_t, 3>> triangles;
    std::vector<SkinWeight> skin;
    std::vector<float> fat_mm;
    /// Optional linear RGB multipliers, one per vertex when present.
    std::vector<Vec3> colors;
    /// Authoring topology. Triangles are the indexed evaluation and GLB view.
    std::vector<std::array<std::uint32_t, 4>> quads;
    /// Bind proportions for grip evaluation.
    HandControls hand{};
    /// Absolute local rotations for finite fixation, left then right.
    std::optional<std::array<std::array<double, 4>, 2>> focused_eyes;
};
/// Unsubdivided editing mesh in metres, before soft tissue and girth fitting.
struct QuadCage
{
    std::vector<Vec3> positions;
    std::vector<std::array<std::uint32_t, 4>> quads;
};
/// Construct the editable quadrilateral control mesh before subdivision and final surface fitting.
/// @param recipe Base dimensions and shape controls.
/// @return An unsubdivided mesh with positions in metres.
QuadCage control_cage(const BodyRecipe &recipe);
/// Horizontal trunk sections in millimetres, ordered chest, waist, hip.
/// @param character Weighted body in its bind pose.
/// @return Chest, waist and hip circumferences in mm, in that order.
std::array<double, 3> measure_girths(const Character &character);
/// Evaluate fixed topology, implicit tissue offsets and automatic bind weights.
/// @param recipe Bind dimensions, regional offsets, face and optional joint controls.
/// @return Owned bind mesh with skeleton and skin weights. Positions are in metres.
/// @throws std::invalid_argument For unsupported control values.
/// @see measure_girths for the fitted chest, waist and hip measurements in mm.
Character build_character(const BodyRecipe &recipe);
/// Append both scapula joints and reweight posterior torso anchors on a matched bind mesh.
/// @param character Matched character to modify, without existing scapula joints.
/// @throws std::invalid_argument If the scapulae already exist or the skin streams are incompatible.
void bind_scapulae(Character &character);
/// Independent normalized hand closure. Zero preserves the bind pose.
struct Grip
{
    double left = 0, right = 0;
    /// Local glTF quaternion in XYZW order.
    /// @param joint Named finger joint in the character hierarchy.
    /// @param hand Hand proportions used to compute curl.
    /// @return Local joint quaternion in XYZW order.
    std::array<double, 4> rotation(std::string_view joint, HandControls hand = {}) const;
};
/// Total abduction from bind in degrees, split between collar and upper arm.
struct ArmRaise
{
    double left = 0, right = 0;
    /// Enable the pose-specific shoulderSlide GLB morph.
    bool slide = false;
    /// Export independent angle samples instead of a fixed-pose correction.
    bool slide_targets = false;
    static constexpr std::array<double, 10> slide_angles{15, 20, 25, 30, 40, 50, 60, 90, 120, 150};
    /// Interleaved left/right weights in ascending angle order.
    /// @return Twenty weights interleaved by side at increasing angles.
    std::array<double, 2 * slide_angles.size()> slide_weights() const;
};
/// Write a glTF 2 binary with the joint hierarchy, inverse binds and skin attributes.
/// @param character Bind character to export.
/// @param output Writable binary stream owned by the caller. Check stream state after writing.
/// @param grip Initial finger curl on each side from 0 to 1.
/// @param raise Initial left and right arm elevation in degrees and optional slide corrections.
void write_glb(const Character &character, std::ostream &output, Grip grip = {}, ArmRaise raise = {});
/// Generate neutral and open positions from the same recipe. The initial
/// jawOpen morph weight is taken from recipe.face.jaw_open.
/// @param recipe Neutral character controls and initial jaw opening.
/// @param output Writable binary GLB stream.
/// @param grip Initial finger curl.
/// @param raise Arm angles and shoulder correction options.
void write_jaw_glb(const BodyRecipe &recipe, std::ostream &output, Grip grip = {}, ArmRaise raise = {});
/// Independent eyes with blink targets and optional jawOpen and mouthSmile.
/// @param recipe Character and expression controls.
/// @param output Writable binary GLB stream.
/// @param jaw Include jawOpen.
/// @param grip Initial finger curl.
/// @param smile Include mouthSmile.
/// @param brows Include eyebrow targets.
/// @param raise Arm angles and shoulder corrections.
void write_blink_glb(const BodyRecipe &recipe, std::ostream &output, bool jaw = false, Grip grip = {},
                     bool smile = false, bool brows = false, ArmRaise raise = {});
} // namespace avatelier
