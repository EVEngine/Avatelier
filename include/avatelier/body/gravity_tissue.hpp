/** @file
 * @ingroup physiology
 * @brief Stateful gravity-driven tissue deformation.
 */
#pragma once
#include "avatelier/pose/motion.hpp"

namespace avatelier
{
/// Per-block diagnostics after gravity integration, including affected vertex count, mean surface shift
/// in mm and cell volume ratios.
struct GravityBlockStats
{
    std::string name;
    size_t vertices = 0, cells = 0;
    PointMm surface_mm{};
    double volume_error = 0, min_ratio = 1, max_ratio = 1;
};
/// Persistent gravity model for paired chest and gluteal blocks. Advance exactly one of step(),
/// offsets() or muscles() per frame. Use a positive interval up to one second and world acceleration of
/// magnitude at most 30000 mm/s².
class GravityTissue
{
    struct Data;
    std::unique_ptr<Data> data;

  public:
    /// Bind four local blocks to a copy of a weighted character. A trunk without suitable skin weights
    /// raises std::invalid_argument.
    /// @param bind Character with trunk skin weights.
    explicit GravityTissue(const Character &bind);
    /// Release the integration state and invalidate references to block statistics.
    ~GravityTissue();
    /// Rebuild the blocks from the original bind mesh after a timeline cut. Previously borrowed
    /// statistics become invalid.
    void reset();
    /// Skin the matching rig at the supplied pose and advance gravity for the elapsed seconds. Return
    /// the deformed character before fascia and contact processing.
    /// @param rig Rig for the bound character.
    /// @param pose Solved pose for the frame.
    /// @param seconds Elapsed interval in (0,1].
    /// @param gravity World acceleration in mm/s².
    /// @return A posed character with the gravity displacement applied.
    /// @throws std::invalid_argument For invalid time or gravity magnitude.
    /// @throws std::runtime_error If a volume collapses or the resulting skin inverts.
    Character step(const MotionRig &rig, const MotionResult &pose, double seconds, PointMm gravity = {0, -9810, 0});
    /// Advance using chest and pelvis transforms and overwrite one world-space offset in metres per
    /// bind vertex. A mismatched span raises std::invalid_argument.
    /// @param output Writable buffer in bind vertex order.
    /// @param chest Thoracic frame.
    /// @param pelvis Pelvic frame.
    /// @param seconds Elapsed interval in (0,1].
    /// @param gravity World acceleration in mm/s².
    void offsets(std::span<Vec3> output, const RigidMotion &chest, const RigidMotion &pelvis, double seconds,
                 PointMm gravity = {0,-9810,0});
    /// Advance gravity and evaluate muscle activation and fascia on the same pose. Pass persistent
    /// per-character history for continuity across frames.
    /// @param rig Rig for the bound character.
    /// @param pose Current solved frames.
    /// @param activation Muscle activation by name.
    /// @param seconds Elapsed interval in (0,1].
    /// @param history Optional mutable per-character tissue history.
    /// @param gravity World acceleration in mm/s².
    /// @return Combined muscle and skin result for this frame.
    BodyMuscles muscles(const MotionRig &rig, const MotionResult &pose, const Channels &activation, double seconds,
                        TissueHistory *history = nullptr, PointMm gravity = {0, -9810, 0});
    /// Borrow the four most recent block measurements. Copy them before advancing again to preserve a
    /// snapshot.
    /// @return Borrowed diagnostics for the four blocks.
    const std::array<GravityBlockStats, 4> &stats() const;
};
} // namespace avatelier
