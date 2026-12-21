#pragma once
#include "avatelier/body/anatomy.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace avatelier::detail
{
inline double cartoon_amount(Style style)
{
    return style == Style::chibi ? 1. : style == Style::anime ? .68 : 0.;
}
// Evaluate in neutral template millimetres before the global head/stature map.
// The same continuous field moves the lips, dental arch and jaw together.
class FaceShapeMap
{
    double height, scale, youth = 0, age = 0, stylization = 0, heroic = 0;
    FaceShape shape;
    double chinPad;
    static double smooth(double x)
    {
        x = std::clamp(x, 0., 1.);
        return x * x * (3 - 2 * x);
    }
    static double bell(double t)
    {
        return std::exp(-t * t);
    }

  public:
    FaceShapeMap(const BodyRecipe &r, const Proportions &p)
        : height(r.dimensions.height_mm), scale(height / 1750.), shape(r.face.shape)
    {
        // The dense sculpt projects the chin farther forward than the
        // cage, exposing more of the underside to the vertical field.
        chinPad = r.detailed ? 12.2 - 1.25 * shape.chin : 15.3;
        for (auto value : {shape.brow, shape.cheeks, shape.jaw, shape.chin, shape.bridge_width, shape.alar_width})
            if (!(value >= -1 && value <= 1))
                throw std::invalid_argument("face shape outside [-1,1]");
        switch (p.age)
        {
        case Age::toddler:
            youth = 1;
            break;
        case Age::child:
            youth = .68;
            break;
        case Age::teen:
            youth = .25;
            break;
        case Age::adult:
            break;
        case Age::senior:
            age = 1;
            break;
        }
        switch (p.style)
        {
        case Style::natural:
            break;
        case Style::anime:
        case Style::chibi:
            stylization = cartoon_amount(p.style);
            break;
        case Style::heroic:
            heroic = 1;
            break;
        }
    }
    PointMm operator()(PointMm p) const
    {
        double d = (height - p.y) / scale;
        if (d >= 278)
            return p;
        double x = std::abs(p.x) / scale, z = p.z / scale;
        // Sum both sides across the sagittal plane. Mirroring a single
        // off-centre Gaussian at x=0 leaves a cusp in the surface normal.
        const double chinBlend = smooth((d - 187) / 10);
        // Give mirrored features a horizontal tangent at the centreline.
        // Match the original value and slope beyond the philtral groove.
        const double medial = x < 4 ? 2 + x * x / 8 : x;
        auto paired = [x, medial, chinBlend](double center, double radius) {
            return std::lerp(bell((medial - center) / radius),
                             bell((x - center) / radius) + bell((x + center) / radius), chinBlend);
        };
        double front = smooth((z - 10) / 65), lower = bell((d - 192) / 42);
        double strength = 1 - .63 * youth;
        double jaw = shape.jaw * strength + .35 * heroic - .26 * stylization;
        double chin = shape.chin * strength + .45 * heroic - .45 * stylization;
        double brow = shape.brow * strength + .38 * heroic - .6 * youth;
        double cheek = shape.cheeks + .42 * youth;
        double side = smooth((x - 15) / 42), cheekbone = bell((d - 155) / 32);
        double eye = bell((d - 122) / 22) * smooth((70 - x) / 22);
        double nose = bell(x / 20) * bell((d - 151) / 20);
        double forehead = bell((d - 63) / 48);
        double taper = smooth((278 - d) / 52);
        double width = .082 * jaw * lower * (.32 + .68 * side) + .04 * cheek * cheekbone + .08 * youth * lower -
                       .065 * bell((d - 218) / 20) * side + .06 * chin * bell((d - 218) / 19) * front +
                       .065 * youth * forehead;
        double orbit = (.25 * stylization + .075 * youth) * eye * front * smooth(x / 15);
        double delta = orbit * (x - 32);
        // Keep the inner eye corners fixed above the nasal sidewalls.
        // Below the tip, carry the nostril lining with its surrounding rim.
        const double baseBlend = smooth((d - 139) / 16);
        const double sidewall = 8 + 10 * smooth((d - 129) / 15);
        const double bridge = shape.bridge_width * smooth((d - 99) / 22) * smooth((sidewall - x) / 7);
        const double alae = shape.alar_width * smooth((180 - d) / 13) * smooth((36 - x) / 18);
        width += .18 * strength * front * std::lerp(bridge, alae, baseBlend);
        // Taper the mandibular angles into the chin and soften the temples.
        // Keep the ramus beneath the cheekbone. Start narrowing below
        // the jaw angle so the cheek does not fall straight into the neck.
        width -= .065 * lower * side + .036 * forehead * side;
        width += (.065 - .028 * jaw) * bell((d - 181) / 25) * side;
        // Keep some breadth along the mandibular body before it turns
        // inward under the chin. Blend out behind the jaw and below the ear.
        const double mandible = smooth((z - 12) / 38) * smooth((d - 166) / 27) *
                                bell((d - 208) / 22) * (1 - stylization);
        width += (.073 - .032 * jaw) * mandible * side;
        width += stylization * (.09 * forehead + .05 * cheekbone - .064 * lower * side);
        // Keep a rounded lower cheek on short chibi heads. Fade below
        // the jaw before the neck and leave the eye loops untouched.
        if (stylization == 1.)
            width += .14 * side * bell((d - 188) / 32) * smooth((d - 140) / 26);
        p.x += scale * taper * (p.x < 0 ? -1 : 1) * (x * width + delta);
        // Lower the eye line and shorten the midface on younger heads.
        p.y -= scale * taper * front *
               ((13 * youth + 6 * stylization) * bell((d - 118) / 66) +
                (.38 * stylization + .08 * youth) * eye * (d - 122) + 2.5 * age * side * lower);
        double ridge = bell((d - 103 - .006 * (x - 35) * (x - 35)) / 11) * bell((x - 30) / 29);
        double depth = 4.8 * brow * ridge + (2 + 5 * chin) * bell((d - 212) / 19) * bell(x / 34) +
                       5 * cheek * cheekbone * bell((x - 48) / 22) + 5 * youth * forehead -
                       (4 * youth + 3 * stylization) * nose + 2 * heroic * nose;
        // Carry the mouth and its lining forward together, with a broad
        // transition into the cheek. Round the upper forehead towards the crown.
        depth += 2 * bell((d - 182) / 22) * bell(x / 33) +
                 6 * bell((d - 44) / 36) * bell(x / 70) * smooth(d / 32);
        // Carry both lid margins forward together. Fill the infraorbital
        // hollow and blend the cheek pad into the sides of the mouth.
        depth += 4.2 * bell((x - 32) / 28) * bell((d - 123) / 19) -
                 1.8 * ridge + 4.4 * bell((medial - 38) / 26) * bell((d - 153) / 34) +
                 2.5 * paired(28, 23) * bell((d - 174) / 32) +
                 3.6 * paired(29, 19) * bell((d - 203) / 23);
        // Continue the cheek pad down to the mandibular body. Let the
        // commissures rest lower, moving the wet and dry lip together.
        const double lowerCheek = bell((medial - 46) / 22) * bell((d - 178) / 34);
        // The cheek turns under the zygoma before meeting the jaw.
        // Sweep the high point up toward the temple, away from the lips.
        const double malar = bell((medial - 43) / 23) * bell((d - 152 + .22 * (medial - 43)) / 25);
        depth += 4 * lowerCheek + smooth((d - 136) / 23) * (2.6 * malar - 2.3 * lowerCheek);
        p.x += std::copysign(scale * front * 2.1 * lowerCheek * side, p.x);
        const double corner = bell((medial - 25) / 12) * bell((d - 182) / 13);
        p.y -= scale * front * 1.25 * corner;
        depth -= .85 * corner;
        // Blend the lateral orbital rim into the cheek. Keep the bridge
        // and medial canthus clear of the extra volume.
        depth += smooth((x - 12) / 15) *
                 (2.8 * bell((x - 41) / 22) * bell((d - 138) / 12) +
                  1.9 * bell((x - 51) / 15) * bell((d - 121) / 17));
        // Roll the nasal base underneath the tip. The shear spans the
        // entire alar rim so the recessed nostril follows the outer skin.
        double base = bell(x / 19) * bell((d - 161) / 12);
        p.y -= scale * front * (3.1 * base + 1.4 * bell(x / 11) * bell((d - 153) / 10));
        depth -= 3.2 * bell((medial - 9) / 12) * bell((d - 167) / 7);
        // Carry the alar lining and rim together and round the midline
        // ridge. Fade with nasal projection on short, stylized faces.
        const double relief = strength * (1 - stylization);
        // Give the tip a distinct forward plane above the alar wings.
        // Roll its lower margin over the opening without closing the lining.
        const double dome = relief * bell(x / 10.5) * bell((d - 155) / 13);
        depth += 3.4 * dome;
        p.y -= scale * front * 1.4 * dome;
        depth += relief * (2 * bell((medial - 15) / 5.5) * bell((d - 160) / 10) -
                           .28 * bell(x / 2.3) * bell((d - 157) / 8));
        // Support the philtrum under the columella and keep the lip
        // seal between the upper bow and a slightly recessed lower lip.
        // Carry both sides of the seam together under the central tubercle.
        const double bow = .36 * bell(x / 5.2) - .22 * (bell((x - 9) / 5) + bell((x + 9) / 5));
        p.y -= scale * front * bow * bell((d - 184) / 8);
        depth += 3.7 * bell(x / 13) * bell((d - 173) / 6) +
                 2.1 * bell((medial - 6) / 7) * bell((d - 180) / 4) +
                 1.1 * bell(x / 11) * bell((d - 180) / 5) +
                 .25 * bell(x / 17) * bell((d - 188) / 6);
        if (age > 0)
        {
            double fold = x - 17 - .42 * (d - 164);
            depth += 2 * bell((d - 158) / 20) * bell(x / 18) - 2.6 * bell(fold / 3.7) * bell((d - 178) / 18) -
                     2.7 * bell((x - 46) / 18) * bell((d - 165) / 26) + 2 * bell((x - 32) / 22) * bell((d - 133) / 6) -
                     1.7 * bell((x - 32) / 23) * bell((d - 140) / 5);
        }
        // A wider cheek plane carries the larger orbit. Blend the muzzle
        // and its lining toward a common plane to soften lip projection.
        depth += stylization * (5 * bell((x - 36) / 29) * cheekbone -
                                3 * ridge + 4 * forehead * smooth(d / 40));
        const double muzzle = bell(x / 33) * bell((d - 181) / 27);
        // Project the dental arch and lips together, fading above the chin.
        depth += (1 - stylization) * 4.5 * bell(x / 23) * bell((d - 182) / 17);
        depth -= .31 * stylization * muzzle * (z + depth - 107);
        p.z += scale * front * taper * depth;
        // Move the whole auricle with its temporal attachment, including
        // the sculpted concha. Keep the orbital and mouth loops out of it.
        const double ear = smooth((x - 48) / 24) * smooth((60 - std::abs(z - 10)) / 32) *
                           smooth((79 - std::abs(d - 135)) / 38);
        // A stronger brow sweeps the forehead back toward the hairline.
        // Blend into the side planes before the auricle and leave the
        // eyelid attachment and crown untouched.
        const double hairline = smooth(d / 38) * smooth((102 - d) / 50);
        p.z -= scale * front * hairline * (1.5 + 6 * brow) * (1 - .65 * youth);
        const double vault = bell((d - 78) / 78);
        const double occiput = smooth((-z - 12) / 58);
        const double nape = bell((d - 202) / 32);
        const double angle = smooth((x - 22) / 30) * bell((d - 203) / 32);
        // Round the rear vault above the nape. Sweep the lower border
        // of the mandible up towards the ear, leaving the chin in place.
        p.z += scale * taper * (-13 * ear - (6 + 2 * jaw) * vault * occiput +
                                14 * nape * occiput - 9 * front * smooth(d / 60) -
                                8 * bell((d - 253) / 32) * smooth((z - 15) / 36));
        p.y += scale * taper * (4 * ear + 7 * angle + 8 * occiput * nape);
        p.x *= 1 - taper * (.055 * ear + .025 * angle + (.115 - .055 * jaw) * bell((d - 236) / 30));
        // Recline the helix towards the skull. Carry the concha with it
        // and tuck the lobe into the narrowing jaw rather than scaling
        // the entire head or flattening the inner folds.
        const double localZ = z - 10 + .13 * (135 - d);
        const double pinna = bell(localZ / 47) * smooth((78 - std::abs(d - 135)) / 45);
        const double temple = 75 - 11 * smooth((d - 109) / 60) + .08 * localZ;
        const double excess = std::abs(p.x) / scale - temple;
        const double tuck = .32 * (excess + std::hypot(excess, 3.));
        p.x -= std::copysign(scale * tuck * pinna * smooth(x / 60), p.x);
        // Form an underside to the chin ahead of the throat. The lowest
        // point in profile should lie near the .866 stature landmark even
        // when the horizontal chin projection changes between presets.
        const double below = (height - p.y) / scale;
        const double pad = bell((below - 217) / 19) * bell(x / (43 + 3 * jaw));
        const double underside = smooth((p.z / scale - 60) / 25);
        p.y -= scale * chinPad * pad * underside;
        // Sweep the submandibular plane up and back into the throat.
        // The fade ends behind the chin pad, preserving the head count.
        const double reach = p.z / scale;
        const double throat = smooth((reach - 5) / 35) * smooth((82 - reach) / 26) * taper * strength;
        // The front of the neck recedes over a longer arc than the
        // underside of the jaw. Keep the lift concentrated under the chin.
        p.z -= scale * 5 * throat * bell((below - 254) / 35);
        p.y += scale * 2.5 * throat * smooth((reach - 12) / 55) * bell((below - 235) / 23);
        return p;
    }
};
} // namespace avatelier::detail
