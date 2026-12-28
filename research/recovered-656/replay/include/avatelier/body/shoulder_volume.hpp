#pragma once
#include "avatelier/body/spatial_shoulder.hpp"
#include "avatelier/pose/motion.hpp"

namespace avatelier {
// One shoulder, nine anatomical meshes. Internal geometry is in mm, output in m.
struct ShoulderVolume {
    struct Frame {
        std::vector<AnatomyPart> bones, routed, muscles, fascia;
        AnatomyPart deltoid_fan; // open superficial sheet, local shells retained for history
        SpatialShoulder::Vector reaction{}; // generalized surface reactions, SI
        double volume_error{}, bone_depth_mm{}, muscle_depth_mm{}, slip_mm{};
        double max_correction_mm{};
        size_t routed_bone_crossings{}, routed_muscle_crossings{};
        size_t contacts{}, bone_crossings{}, muscle_crossings{};
    };
    ShoulderVolume(const BodyRecipe &, Side);
    Frame solve(const SpatialShoulder::State &, double fascia_scale=1,
                const Frame *previous=nullptr, double dt=1./120) const;
    // Single partitioned predictor/corrector. Commit the corrected state only
    // after the surfaces at that pose have been successfully reconstructed.
    Frame step(SpatialShoulder::State &, const SpatialShoulder::Input &, double dt,
               const Frame *previous=nullptr) const;
    SpatialShoulder model;
private:
    MotionRig rig;
    std::string tag;
    std::vector<AnatomyPart> bind;
};
}
