#pragma once
#include "avatelier/body/shoulder.hpp"
#include <array>

namespace avatelier
{
// Experimental frontal-plane model. SI units. Positive arm rotation elevates either side.
struct ShoulderSystem {
    enum Muscle { deltoid, cuff, trapezius, serratus, count };
    using Fibres = std::array<double, count>;
    enum Coordinate { thorax, collar, blade, arm, fibre, fascia = fibre + count, size };
    using Vector = std::array<double, size>;
    struct State {
        Vector q{}, velocity{};
        Fibres activation{};
    };
    struct Input {
        double arm_rad{}, collar_rad{}, hand_kg{}, fascia_scale = 1;
        Fibres drive{};
    };
    double arm_length_m{}, collar_length_m{}, rest_collar_rad{};
    ShoulderSystem(const Skeleton &, Side);
    // q[collar..arm] relative to thorax. q[fibre..fascia] in metres.
    State step(const State &, const Input &, double dt) const;
};
}
