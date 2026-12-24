#pragma once
#include "avatelier/body/shoulder_system.hpp"

namespace avatelier {
// Experimental spatial paths. The arm reference remains a frontal elevation.
struct SpatialShoulder {
    using Input = ShoulderSystem::Input;
    using Fibres = ShoulderSystem::Fibres;
    enum Axis { thorax, collar, blade, arm, protraction, yaw, tilt, fibre, fascia=fibre+4, size };
    enum Segment { chest, clavicle, scapula, humerus };
    using Vector = std::array<double,size>;
    struct State {
        Vector q{}, velocity{};
        Fibres activation{}, tension{};
    };
    struct Geometry {
        PointMm wrist;
        std::array<std::array<PointMm,3>,4> path;
        Fibres length;
        double clearance;
    };
    explicit SpatialShoulder(const BodyRecipe &, Side);
    Geometry geometry(const Vector &) const;
    PointMm transform(const Vector &, Segment, PointMm) const;
    State step(const State &, const Input &, double dt) const;
    static double activeGain(double lengthRatio, double shorteningRate);
    double neutralArm;
private:
    Girdle rest;
    double sign, scale;
    PointMm wrist, root;
    std::array<std::array<PointMm,3>,4> anchors;
    std::vector<PointMm> ribs;
    Geometry neutral;
};
}
