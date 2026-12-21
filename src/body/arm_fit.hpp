#pragma once
#include "field_math.hpp"
namespace avatelier::field
{
// Shared across the four body recipes. Smoothly interpolate in material
// coordinates to share a single neutral pose and a stationary turnaround.
inline P arm_fit(P p,P origin,P axis,double scale,double side,ShoulderMotion motion,double degrees)
{
    using Weights=std::array<double,4>;
    constexpr Weights neutral{-2.0,-2.0,-3.0,1.0};
    constexpr Weights elevation{1.0,5.0,5.0,-6.0};
    constexpr Weights flexion{5.0,4.0,6.0,-7.0};
    constexpr Weights rotation{-2.0,-2.0,-3.0,1.0};
    auto target=motion==ShoulderMotion::lift?elevation:motion==ShoulderMotion::reach?flexion:rotation;
    double phase=std::clamp(degrees/(motion==ShoulderMotion::twist?45.:90.),0.,1.);
    phase=phase*phase*(3-2*phase);
    for(int i=0;i<4;++i)target[i]=std::lerp(neutral[i],target[i],phase);
    P q=(p-origin)*(1./scale);
    double t=dot(q,axis);
    P radial=q-axis*t;
    double d=len(radial);
    double weight=std::exp(-std::pow((t-70)/93,2)-std::pow((d-48)/36,2));
    double spread=std::exp(-std::pow((t-138)/84,2)-std::pow((d-48)/30,2));
    auto [tip,bed,dx,dy]=target;
    // Ease the superior arm into the deltoid during flexion.
    double upper=std::clamp((q.y-8.)/30.,0.,1.);
    double fall=motion==ShoulderMotion::reach?2.*phase*spread*upper*upper*(3.-2.*upper):0.;
    return p-P{0,scale*fall,0}+(radial*((tip*weight+bed*spread)/std::max(1.,d))+P{side*dx,dy,0}*weight)*scale;
}
}
