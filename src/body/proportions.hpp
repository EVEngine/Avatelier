#pragma once
#include "avatelier/body/anatomy.hpp"
#include "bind_height.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace avatelier::detail
{
// Artistic reduction of adult torso contours, independent of stature.
inline double torso_youth(Age age)
{
    switch (age)
    {
    case Age::toddler: return 1;
    case Age::child: return .78;
    case Age::teen: return .24;
    default: return 0;
    }
}
// Apply one monotone bind-space transform to finished geometry and joint centres.
class ProportionMap
{
    static constexpr double chin = .866;
    double source, height, hip, targetHip, targetChin, body, head, width;
    double inset, shoulderY, armOffset;
    double youth, waist, pelvis, chest, waistGain, hipGain, senior;
    static double ramp(double a)
    {
        a = std::clamp(a, 0., 1.);
        return a * a * (3 - 2 * a);
    }

  public:
    explicit ProportionMap(const BodyRecipe &r)
    {
        const auto &p = r.proportions;
        source = r.dimensions.height_mm;
        hip = bind_height(.505, r.legs);
        youth = torso_youth(p.age);
        senior = p.age == Age::senior ? 1. : 0.;
        // Interpolate toward a common rounded template. Bound the
        // change for custom recipes with extreme girth ratios.
        const auto &d = r.dimensions;
        waistGain = youth * std::clamp(.94 * d.chest_mm / d.waist_mm - 1., -.08, .22);
        hipGain = youth * std::clamp(.99 * d.chest_mm / d.hip_mm - 1., -.12, .06);
        waist = bind_height(.603, r.legs);
        pelvis = bind_height(.53, r.legs);
        chest = bind_height(.705, r.legs);
        double count = 1 / (1 - chin), stature = 1, breadth = 1, legBias = 0;
        switch (p.age)
        {
        case Age::toddler: count = 4.5; stature = .54; breadth = 1.18; legBias = -.07; break;
        case Age::child: count = 5.75; stature = .73; breadth = 1.06; legBias = -.035; break;
        case Age::teen: count = 6.9; stature = .93; breadth = .95; break;
        case Age::adult: break;
        case Age::senior: count = 7.1; stature = .97; legBias = .01; break;
        default: throw std::invalid_argument("invalid age");
        }
        switch (p.style)
        {
        case Style::natural: break;
        case Style::anime: count *= .91; breadth *= .91; legBias += .035; break;
        case Style::heroic: count *= 1.13; breadth *= 1.12; legBias += .02; break;
        case Style::chibi: count = 2.5 + (count - 4.5) * .17; breadth *= 1.12; legBias -= .055; break;
        default: throw std::invalid_argument("invalid style");
        }
        if (p.heads != 0)
            count = p.heads;
        height = p.height_mm == 0 ? source * stature : p.height_mm;
        if (!(count >= 2.5 && count <= 10 && height >= 600 && height <= 2500 &&
              p.body_width >= .6 && p.body_width <= 1.5 && p.head_width >= .6 && p.head_width <= 1.5))
            throw std::invalid_argument("invalid head count, height or width scale");
        targetChin = 1 - 1 / count;
        targetHip = p.leg_fraction == 0 ? targetChin * (hip / chin + legBias) : p.leg_fraction;
        if (!(targetHip >= .20 && targetHip <= targetChin - .15))
            throw std::invalid_argument("leg fraction leaves insufficient leg or torso height");
        body = height / source * breadth * p.body_width;
        head = height / source / (count * (1 - chin));
        // Broaden the chibi skull independently of crown-to-chin length.
        width = p.head_width * (p.style == Style::chibi ? 1.18 : 1.);
        inset = p.arm_inset;
        if (!(inset >= 0 && inset <= .05))
            throw std::invalid_argument("arm inset outside [0,.05]");
        shoulderY = .789 - 12. * r.shape.shoulder_slope / 1750.;
        armOffset = (targetHip - hip * targetChin / chin) * (chin - shoulderY) / (chin - hip);
    }
    PointMm operator()(PointMm v, double units = 1) const
    {
        double y = v.y / (source * units);
        double t = std::clamp((y - .845) / (.891 - .845), 0., 1.);
        t = t * t * (3 - 2 * t);
        // The projecting chin belongs to the head even at neck height.
        // Keep the throat on the original body-to-head transition.
        if (head > body)
            t += (1 - t) * ramp((y - .842) / .024) * ramp((v.z / (source * units) - .033) / .015);
        double h = y <= hip ? y * targetHip / hip
                 : y <= chin ? targetHip + (y - hip) * (targetChin - targetHip) / (chin - hip)
                             : targetChin + (y - chin) * (1 - targetChin) / (1 - chin);
        // The hip split passes through the forearm in the bind pose.
        // Preserve the authored arm segment ratios with one shoulder-
        // anchored scale, blending into the trunk at the axilla.
        const double x = std::abs(v.x) / (source * units);
        if (y > hip - .1 && y < chest && (youth || senior) && x < .137)
        {
            // Anchor the abdomen to the actual lumbar joint even when
            // thigh and shin lengths change. Fade out before the arms.
            const double weight = ramp((.137 - x) / .026);
            const double abdomen = ramp((y - pelvis) / (waist - pelvis)) *
                                   ramp((chest - y) / (chest - waist));
            const double basin = ramp((y - hip + .1) / (pelvis - hip + .1)) *
                                 ramp((waist - y) / (waist - pelvis));
            const double lateral = waistGain - .035 * youth + .035 * senior;
            const double depth = waistGain + .045 * youth + .078 * senior;
            v.x *= 1 + weight * (lateral * abdomen + (hipGain - .012 * youth) * basin);
            v.z *= 1 + weight * (depth * abdomen + (hipGain + .012 * youth) * basin);
            v.z += source * units * weight * (.005 * youth + .003 * senior) * abdomen;
        }
        if (x > .111 && y < shoulderY && armOffset != 0)
        {
            const double blend = ramp((x - .111) / .036) * ramp((shoulderY - y) / .106);
            h = std::lerp(h, y * targetChin / chin + armOffset, blend);
        }
        if (inset > 0)
        {
            // Above the chest section, carry the clavicle and deltoid
            // inward together. Below it, leave the measured trunk intact.
            const double shoulder = ramp((y - .707) / .073);
            const double inner = .116 - .018 * ramp((y - .55) / .10) - .043 * shoulder;
            // Below the elbow the transition lies in the empty gap
            // between trunk and arm, keeping the palm and fingers rigid.
            const double span = .050 + .042 * ramp((y - .58) / .13) + .034 * shoulder;
            const double u = std::clamp((std::abs(v.x) / (source * units) - inner) / span, 0., 1.);
            // Round both ends of a linear falloff to keep the surface
            // tangent continuous as the elbow leaves the blend region.
            constexpr double edge = .15;
            const double lateral = u < edge ? u * u / (2 * edge * (1 - edge))
                                 : u > 1 - edge ? 1 - (1 - u) * (1 - u) / (2 * edge * (1 - edge))
                                                : (u - .5 * edge) / (1 - edge);
            // Keep the medial biceps from being compressed against the
            // outer arm. Below the axilla move both sides nearly together.
            const double upper = ramp((y - .59) / .064) * ramp((.735 - y) / .055);
            const double arm = ramp((x - .098) / .043);
            const double shift = lateral + upper * (.83 * arm - lateral);
            // Lifting the axillary fold while narrowing the shoulders
            // must move the pectoral and latissimus insertions with the
            // skin. Keep the measuring plane and shoulder pivot fixed.
            const double axilla = ramp((x - .067) / .032) * ramp((.146 - x) / .036);
            // Keep the entire strip straddling the measurement plane
            // level before beginning the lift on the next row.
            const double fold = ramp((y - chest - .002) / .005) * ramp((shoulderY - y) / .060);
            h += .35 * inset * axilla * fold * (targetChin - targetHip) / (chin - hip);
            v.x -= std::copysign(source * units * inset * shift, v.x);
        }
        // Stature sets foot length. Fade into trunk breadth above the ankle.
        const double depthScale = std::lerp(height / source, body, ramp((y - .075) / .085));
        return {v.x * (body + t * (head * width - body)), h * height * units, v.z * (depthScale + t * (head - body))};
    }
    void apply(std::vector<float> &xyz) const
    {
        for (size_t i = 0; i < xyz.size(); i += 3)
        {
            auto v = (*this)({xyz[i], xyz[i + 1], xyz[i + 2]}, .001);
            xyz[i] = float(v.x);
            xyz[i + 1] = float(v.y);
            xyz[i + 2] = float(v.z);
        }
    }
    void apply(Skeleton &rig) const
    {
        for (auto &j : rig.joints)
        {
            auto a = j.parent < 0 ? PointMm{} : rig.joints.at(j.parent).world_mm;
            auto b = j.world_mm = (*this)(j.world_mm);
            j.local_mm = {b.x - a.x, b.y - a.y, b.z - a.z};
        }
    }
};
} // namespace avatelier::detail
