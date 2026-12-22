/** @file
 * @ingroup posing
 * @brief Pose prediction from pinned landmarks.
 */
#pragma once
#include <array>
#include <functional>
#include "avatelier/pose/motion.hpp"

namespace avatelier
{
using PosePins = std::map<std::string, PointMm>;
using PosePredictor = std::function<std::array<double,18>(const std::array<double,60>&)>;
/// Pose editor solver combining a learned initial estimate with joint limits and pinned world-space
/// landmarks in mm.
class AutoPose
{
    MotionRig rig;
    PosePins bind;
    PosePredictor predictor;

  public:
    /// Build the motion rig and neutral control locations for a recipe. Recreate the solver when
    /// changing body proportions.
    /// @param recipe Body parameters defining the neutral pose.
    explicit AutoPose(const BodyRecipe &recipe = {});
    /// Borrow the bind positions in mm keyed by the names accepted as pin targets.
    /// @return Borrowed named landmark positions in mm.
    const PosePins &controls() const { return bind; }
    /// Borrow the underlying rig for applying a solved pose to matching geometry.
    /// @return A reference valid for the lifetime of this solver.
    const MotionRig &motionRig() const { return rig; }
    /// Install a custom prediction callback. An empty callback selects the built-in predictor for
    /// subsequent estimates.
    /// @param fn Replacement predictor or an empty function to restore built-in inference.
    void setPredictor(PosePredictor fn) { predictor = std::move(fn); }
    /// Borrow the named motion channels and their allowable ranges from the underlying rig.
    /// @return Borrowed channel bounds indexed by name.
    const auto &axes() const { return rig.axes(); }
    /// Solve pins in mm while preserving the supplied channel locks. Iterations limit refinement,
    /// neural enables prediction and interactive selects preview behaviour.
    /// @param pins World-space control targets in mm.
    /// @param locked Fixed named channel values.
    /// @param iterations IK refinement budget.
    /// @param neural Seed the solve with prediction.
    /// @param interactive Enable responsive preview behaviour.
    /// @return Solved pose and residuals under the specified locks.
    MotionResult solveLocked(const PosePins &pins, const Channels &locked, unsigned iterations,
                             bool neural = true, bool interactive = false) const;
    /// Estimate initial channel values from pinned controls before IK refinement. Supply known control
    /// names and finite targets in mm.
    /// @param pins World-space landmark targets in mm.
    /// @return Channel estimates for use as an IK starting point.
    Channels predict(const PosePins &pins) const;
    /// Solve world-space pins in mm without explicit channel locks. Pinning an ankle releases that foot
    /// from the floor. Use interactive during dragging and inspect target errors in the result.
    /// @param pins World-space landmark targets in mm.
    /// @param iterations IK refinement budget.
    /// @param neural Seed the solve with prediction.
    /// @param interactive Enable responsive preview behaviour.
    /// @return Pose and residuals after refinement.
    MotionResult solve(const PosePins &pins, unsigned iterations = 18, bool neural = true, bool interactive = false) const;
};
}
