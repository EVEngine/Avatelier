#pragma once
#include "avatelier/body/shoulder_system.hpp"

namespace avatelier {
// Experimental spatial paths. The arm reference remains a frontal elevation.
struct SpatialShoulder {
    using Input = ShoulderSystem::Input;
    using Fibres = ShoulderSystem::Fibres;
    enum Axis { thorax, collar, blade, arm, protraction, yaw, tilt, lateral, superior, anterior, fibre, fascia=fibre+4, size };
    enum Segment { chest, clavicle, scapula, humerus };
    using Vector = std::array<double,size>;
    struct State {
        Vector q{}, velocity{}; // scapular-frame translations in metres
        double limb_kg{}, gravity_Nm{}, inertia_kgm2{};
        double contact_N{}, capsule_N{}, head_gap_mm{};
        Fibres activation{}, tension{};
        std::array<double,3> cuff_activation{}, cuff_force{};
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
    State step(const State &, const Input &, double dt, const Vector &surfaceLoad = {}) const;
    static double activeGain(double lengthRatio, double shorteningRate);
    double neutralArm;
private:
    Girdle rest;
    double sign, scale;
    PointMm wrist, root;
    std::array<std::array<PointMm,3>,4> anchors;
    std::vector<PointMm> ribs;
    Geometry neutral;
    struct Link { PointMm centre; double fraction, gyration_m; };
    std::array<Link,3> limb;
    struct Support { Vector normal; double limit; };
    std::vector<Support> cup;
    std::vector<Support> capsule;
    struct Bundle { PointMm origin, insertion; double rest; };
    std::array<std::array<Bundle,3>,3> cuff{};
};
}
