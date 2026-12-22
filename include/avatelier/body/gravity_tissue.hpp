/** @file
 * @ingroup physiology
 * @brief Stateful gravity-driven tissue deformation.
 */
#pragma once
#include "avatelier/pose/motion.hpp"

namespace avatelier
{
struct GravityBlockStats
{
    std::string name;
    size_t vertices = 0, cells = 0;
    PointMm surface_mm{};
    double volume_error = 0, min_ratio = 1, max_ratio = 1;
};
// Persistent, per-character. Advance once per frame before fascia/contact.
class GravityTissue
{
    struct Data;
    std::unique_ptr<Data> data;

  public:
    explicit GravityTissue(const Character &bind);
    ~GravityTissue();
    void reset();
    // World acceleration in mm/s^2. With a static pose, repeated calls settle under gravity.
    Character step(const MotionRig &, const MotionResult &, double seconds, PointMm gravity = {0, -9810, 0});
    // For hosts with their own skinning and contact pass. World-space deltas in metres, bind vertex order.
    void offsets(std::span<Vec3> output, const RigidMotion &chest, const RigidMotion &pelvis, double seconds,
                 PointMm gravity = {0,-9810,0});
    // Combined pipeline. Call instead of step() to advance exactly once.
    BodyMuscles muscles(const MotionRig &, const MotionResult &, const Channels &activation, double seconds,
                        TissueHistory *history = nullptr, PointMm gravity = {0, -9810, 0});
    const std::array<GravityBlockStats, 4> &stats() const;
};
} // namespace avatelier
