#include "avatelier/body/shoulder_system.hpp"
#include <cmath>
#include <stdexcept>
#include <string>

namespace avatelier
{
ShoulderSystem::ShoulderSystem(const Skeleton &rig, Side side)
{
    const std::string tag = side == Side::left ? ".L" : ".R";
    auto point = [&](std::string name) { return rig.at(name + tag).world_mm; };
    auto length = [](PointMm a, PointMm b) {
        return .001 * std::hypot(a.x-b.x, a.y-b.y, a.z-b.z);
    };
    auto h = point("shoulder"), c = point("clavicle"), e = point("elbow");
    arm_length_m = length(h,e) + length(e,point("wrist"));
    collar_length_m = length(c,h);
    rest_collar_rad = std::atan2(h.y-c.y, std::abs(h.x-c.x));
    if (!(arm_length_m > 0 && collar_length_m > 0))
        throw std::invalid_argument("invalid shoulder landmarks");
}

ShoulderSystem::State ShoulderSystem::step(const State &prev, const Input &u, double dt) const
{
    if (!(dt > 0 && dt <= .04 && u.hand_kg >= 0 && u.fascia_scale >= 0 &&
          std::isfinite(u.arm_rad + u.collar_rad + u.hand_kg + u.fascia_scale)))
        throw std::invalid_argument("shoulder step");
    State next = prev;
    std::array<Vector,size> matrix{};
    Vector rhs{};
    // Backward Euler. Effective inertias around the bind posture, with
    // a compliant thorax support. The same unknowns enter every force pair.
    constexpr Vector mass{2, .04, .09, .24, .12, .07, .13, .11, .06};
    constexpr Vector drag{9, .9, 1.1, 3.5, 22, 16, 22, 20, 14};
    for (int i=0; i<size; ++i) {
        matrix[i][i] = mass[i]/(dt*dt) + drag[i]/dt;
        rhs[i] = matrix[i][i]*prev.q[i] + mass[i]*prev.velocity[i]/dt;
    }
    auto spring = [&](Vector j, double k, double target=0.) {
        for (int i=0; i<size; ++i) {
            rhs[i] += k*j[i]*target;
            for (int r=0; r<size; ++r) matrix[i][r] += k*j[i]*j[r];
        }
    };
    spring({1}, 180);
    spring({0,1}, 28, u.collar_rad);
    spring({0,0,0,1}, 95, u.arm_rad);
    spring({0,-1,1}, 12); // AC relative motion
    spring({0,0,1,-.32}, 21); // compliant rhythm prior
    // Signed effective moment arms (m). Constant local approximations.
    constexpr Vector paths[count] = {{0,-.008,-.023,.031}, {0,0,.012,-.012},
                                    {0,.019,.021,0}, {0,0,.037,0}};
    constexpr Fibres force{230, 95, 140, 160};
    for (int m=0; m<count; ++m) {
        if (!(u.drive[m]>=0 && u.drive[m]<=1)) throw std::invalid_argument("activation");
        next.activation[m] += (u.drive[m]-prev.activation[m]) * (-std::expm1(-dt/.045));
        auto path = paths[m];
        path[fibre+m] = -1;
        spring(path, 12000);
        Vector shortening{};
        shortening[fibre+m] = 1;
        spring(shortening, 2400);
        rhs[fibre+m] += force[m]*next.activation[m];
        shortening[fascia] = -1;
        spring(shortening, 1100*u.fascia_scale);
    }
    Vector bed{};
    bed[fascia] = 1;
    bed[blade] = -.016;
    spring(bed, 1800*u.fascia_scale);
    // Vertical force at the wrist of an extended arm. Linearize the
    // point-mass Jacobian at the last accepted pose for this time step.
    double c = prev.q[thorax]+prev.q[collar]+rest_collar_rad;
    double a = prev.q[thorax]+prev.q[arm];
    double cx = collar_length_m*std::cos(c), cy = collar_length_m*std::sin(c);
    double ax = arm_length_m*std::sin(a), ay = -arm_length_m*std::cos(a);
    Vector dx{-cy-ay, -cy, 0, -ay}, dy{cx+ax, cx, 0, ax};
    for (int i=0; i<size; ++i) {
        rhs[i] -= u.hand_kg*9.81*dy[i];
        for (int j=0; j<size; ++j) {
            double h = u.hand_kg*(dx[i]*dx[j]+dy[i]*dy[j])/(dt*dt);
            matrix[i][j] += h;
            rhs[i] += h*(prev.q[j]+dt*prev.velocity[j]);
        }
    }
    // Cholesky solve of the full coupled system.
    for (int i=0; i<size; ++i) {
        for (int j=0; j<=i; ++j) {
            double v = matrix[i][j];
            for (int k=0; k<j; ++k) v -= matrix[i][k]*matrix[j][k];
            if (i==j && !(v>0)) throw std::runtime_error("singular shoulder step");
            matrix[i][j] = i==j ? std::sqrt(v) : v/matrix[j][j];
        }
        for (int j=0; j<i; ++j) rhs[i] -= matrix[i][j]*rhs[j];
        rhs[i] /= matrix[i][i];
    }
    for (int i=size-1; i>=0; --i) {
        for (int j=i+1; j<size; ++j) rhs[i] -= matrix[j][i]*next.q[j];
        next.q[i] = rhs[i]/matrix[i][i];
        next.velocity[i] = (next.q[i]-prev.q[i])/dt;
        if (!std::isfinite(next.velocity[i])) throw std::runtime_error("invalid shoulder state");
    }
    return next;
}
}
