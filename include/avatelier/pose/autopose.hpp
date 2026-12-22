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
class AutoPose
{
    MotionRig rig;
    PosePins bind;
    PosePredictor predictor;

  public:
    explicit AutoPose(const BodyRecipe &recipe = {});
    const PosePins &controls() const { return bind; }
    const MotionRig &motionRig() const { return rig; }
    void setPredictor(PosePredictor fn) { predictor = std::move(fn); }
    const auto &axes() const { return rig.axes(); }
    MotionResult solveLocked(const PosePins &, const Channels &locked, unsigned iterations,
                             bool neural = true, bool interactive = false) const;
    Channels predict(const PosePins &pins) const;
    // World-space millimetres. An ankle pin releases that foot from the floor.
    MotionResult solve(const PosePins &pins, unsigned iterations = 18, bool neural = true, bool interactive = false) const;
};
}
