#pragma once
#include "avatelier/body.hpp"
#include "avatelier/mannequin.hpp"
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
};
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
BodySnapshot evaluate_body(const BodyRecipe &recipe);
enum class Side
{
    left,
    right
};
/// Fit only muscle_mm on the selected side. The returned weight maps to [0,20] mm.
/// Other controls stay locked. No recipe mutation, even on success.
Fit fit_upper_arm(const BodyRecipe &recipe, Side side, double target_mm, double tolerance_mm = 0.1);
} // namespace avatelier
