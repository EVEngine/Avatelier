#pragma once
#include "avatelier/body/spatial_shoulder.hpp"
#include "avatelier/pose/motion.hpp"

namespace avatelier {
// One shoulder, six anatomical meshes. Internal geometry is in mm, output in m.
struct ShoulderVolume {
    struct Frame {
        std::vector<AnatomyPart> bones, routed, muscles, fascia;
        SpatialShoulder::Vector reaction{}; // generalized surface reactions, SI
        double volume_error{}, bone_depth_mm{}, muscle_depth_mm{}, slip_mm{};
        size_t contacts{}, bone_crossings{}, muscle_crossings{};
    };
    ShoulderVolume(const BodyRecipe &, Side);
    Frame solve(const SpatialShoulder::State &, double fascia_scale=1) const;
    SpatialShoulder model;
private:
    MotionRig rig;
    std::string tag;
    std::vector<AnatomyPart> bind;
};
}
