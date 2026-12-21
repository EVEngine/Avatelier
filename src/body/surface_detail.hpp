#pragma once
#include "avatelier/body/anatomy.hpp"
#include "foot_frame.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace avatelier::detail
{
// Linear pigment in the eye's local frame. Both the sculpted cap and
// rigid globe use chord distance in template millimetres. Highlights
// belong to the cornea material, so they can move with the light.
inline std::array<float, 3> eye_pigment(double radius, double angle, double corner = 0)
{
    auto fade = [](double t) {
        t = std::clamp(t, 0., 1.);
        return t * t * (3 - 2 * t);
    };
    const double pupil = fade((2.65 - radius) / .65);
    const double iris = fade((6.4 - radius) / .75);
    const double outer = fade((radius - 2.65) / 1.65);
    const double limbus = 1 - .68 * fade((radius - 4.9) / .85);
    const double fibers = 1 + .14 * std::sin(16 * angle + .7 * radius) + .1 * std::cos(23 * angle - .3 * radius);
    std::array<float, 3> result{};
    for (int k = 0; k < 3; ++k)
    {
        double tint = std::lerp(.22 - .05 * k, .14 + .063 * k, outer) * fibers * limbus;
        double sclera = .84 - .025 * k - corner * (k == 0 ? .12 : .51);
        result[k] = float(std::lerp(std::lerp(sclera, tint, iris), .012, pupil));
    }
    return result;
}

// Upper-face motion relative to the eye centre. Positive u points towards
// the temple. The lid margins share one translation at each lateral position.
inline void upper_expression(PointMm &p, const FaceControls &face, int side, double scale,
                             double u, double h, double depth, double margin = 0)
{
    double brow = side > 0 ? face.left_brow : face.right_brow;
    if ((face.smile == 0 && brow == 0) || std::abs(u) >= 38 || h < -52 || h > 60)
        return;
    auto ramp = [](double t) {
        t = std::clamp(t, 0., 1.);
        return t * t * (3 - 2 * t);
    };
    auto bell = [](double t) { return std::exp(-t * t); };
    double mask = ramp((38 - std::abs(u)) / 12) * ramp((u + 30) / 14) *
                  ramp((h + 52) / 18) * ramp((60 - h) / 20) * ramp((depth + 24) / 22);
    double browArc = bell((u + 1) / 23) * bell((h - 20) / 14) * ramp((h - 6) / 12);
    double lift = (6.2 * brow + .9 * face.smile) * browArc;
    double cheek = bell((u - 10) / 19) * bell((h + 20) / 15);
    double lateral = ramp((u + 14) / 29);
    double corner = (.35 + 1.25 * lateral) * bell(h / 11);
    double dy = lift + face.smile * (3.2 * cheek + corner);
    double dz = .15 * lift + face.smile * (2.25 * cheek + .48 * corner);
    // Lift the central lid with the cheek pad, tapering into the canthi.
    // Both margins travel together even when the eye is fully closed.
    double edgeLift = face.smile * (.28 + 1.22 * lateral + .28 * bell((u - 2) / 9));
    p.y += scale * std::lerp(mask * dy, edgeLift, margin);
    p.z += scale * std::lerp(mask * dz, .36 * edgeLift, margin);
}

// Measurements in template mm. Signed depth fields keep a single skin
// surface through the eyelids, lips and folds.
inline void sculpt(PointMm &p, const Skeleton &rig, const BodyRecipe &r, double s, std::array<float, 3> &color,
                   double lining, double oral, double cartoon, double &jawWeight)
{
    const double x = std::abs(p.x) / s, z = p.z / s;
    const double down = (r.dimensions.height_mm - p.y) / s;
    auto g = [](double a, double b) { return std::exp(-a * a - b * b); };
    auto smooth = [](double t) {
        t = std::clamp(t, 0., 1.);
        return t * t * (3 - 2 * t);
    };
    if (down < 285)
    {
        auto patch = [&](double cx, double cy, double w, double h) { return g((x - cx) / w, (down - cy) / h); };
        double front = smooth((z - 28) / 47);
        // Ear-local coordinates follow the tilted helix of the control cage.
        if (x > 72 && down > 96 && down < 174 && std::abs(z - 10) < 26)
        {
            const double h = 135 - down, u = z - 10 + .13 * h;
            const double gate = smooth((x - 72) / 9) * smooth((39 - std::abs(h)) / 8) *
                                smooth((26 - std::abs(z - 10)) / 8);
            const double fork = g((u + 5 - .85 * (h - 5)) / 3.4, (h - 10) / 7);
            const double ridge = g((u + 6 - .016 * h * h) / 3.5, (h - 1) / 16);
            const double tragus = g((u - 8) / 3.7, (h + 5) / 5);
            const double bowl = g((u - 1) / 5.3, (h + 3) / 8);
            const double lobe = g((u - 2) / 7, (h + 22) / 6);
            p.x += std::copysign(s, p.x) * gate * (6 * fork + 3 * ridge + 7 * tragus - 3 * bowl + 4 * lobe);
        }
        if (lining > 0)
        {
            double shade = 1 - .94 * smooth(lining * 1.45);
            color = {float(shade), float(shade), float(shade)};
        }
        // Evaluate both eyelid margins on a common convex ocular surface.
        // Closing the eye advances the upper lid farther than the lower lid.
        // The rig builds its own moving margins after subdivision. Keep the
        // supporting rim fixed so blinking cannot translate the eye joints.
        double open = r.face.eye_joints ? 1. : r.face.lid_open(p.x >= 0);
        double dx = x - 32, u = dx / 15;
        double eye = down - 122 + .09 * dx;
        double arch = std::max(0., 1 - u * u);
        double follow = open * r.face.gaze_pitch / 18;
        double upper = (2.0 - 7.3 * open - 2.7 * follow + .95 * open * u) * arch;
        double lower = (2.0 + 2.5 * open - 1.4 * follow + 1.1 * open * u) * arch;
        double lid = smooth((17 - std::abs(dx)) / 4);
        double eyes = -3.4 * patch(32, 121, 28, 20) + 2.2 * patch(33, 103, 31, 15) + 1.8 * patch(34, 136, 21, 11);
        // Extend the ocular dome tangentially into the socket. An elliptical
        // falloff avoids four creases where horizontal and vertical masks meet.
        double radial = dx * dx + eye * eye;
        double globe = 104 - .32 * dx + std::sqrt(484 - std::min(256., radial)) - 22 -
                       std::max(0., radial - 256) / (2 * std::sqrt(228.));
        double blend = front * smooth((1 - std::hypot(dx / 24, eye / 17)) / .60);
        eyes += blend * (globe - z - eyes);
        eyes += lid * (.72 * g(0, (eye - upper + 1.4) / 2.1) + .45 * g(0, (eye - lower - 1) / 1.8) -
                       .85 * open * g(0, (eye - upper + 4.5) / 2.3) - .65 * g(0, (eye - upper) / 1.0));
        if (!r.face.eye_joints && front > .9 && std::abs(dx) < 17 && std::abs(eye) < 12)
        {
            // Rotate the corneal axis in head space. Project a circular iris
            // onto the visible spherical cap so side glances foreshorten it.
            constexpr double rad = std::numbers::pi / 180;
            const double yaw = r.face.gaze_yaw * rad, pitch = r.face.gaze_pitch * rad;
            const double lateral = p.x < 0 ? -dx : dx, vertical = 121.3 - down;
            constexpr double ball = 15;
            const double depth = std::sqrt(std::max(0., ball * ball - lateral * lateral - vertical * vertical));
            const double axial = (lateral * std::sin(yaw) + depth * std::cos(yaw)) * std::cos(pitch) +
                                 vertical * std::sin(pitch);
            const double radius = std::sqrt(std::max(0., 2 * ball * (ball - axial)));
            const double pigmentRadius = radius / (1 + .32 * cartoon);
            double exposed = smooth((eye - upper) / .8) * smooth((lower - eye) / .8);
            eyes += 1.05 * exposed * g(radius / 5.4, 0);
            double lash = lid * g(0, (eye - upper) / (.92 + .22 * u));
            if (r.face.eye_colors)
            {
                // Iris variation is anchored in the rotated eye frame, so
                // the pattern follows gaze without baking in a light source.
                double across = lateral * std::cos(yaw) - depth * std::sin(yaw);
                double up = vertical * std::cos(pitch) -
                            (lateral * std::sin(yaw) + depth * std::cos(yaw)) * std::sin(pitch);
                double shade = .54 + .46 * smooth((eye - upper) / 5);
                double corner = g((dx + 13) / 3.2, (eye - 1) / 2);
                auto pigment = eye_pigment(pigmentRadius, std::atan2(up, across), corner);
                for (int i = 0; i < 3; ++i)
                    color[i] = float(std::lerp(1., shade * pigment[i], exposed) * (1 - .8 * lash));
            }
        }
        // The alar groove curves around the wing and fades into the
        // cheek above it. Keep the inner rim continuous with the tip.
        const double wing = 18.5 - .065 * (down - 160) * (down - 160);
        const double sulcus = g((x - wing) / 3.1, (down - 159) / 7) * smooth((x - 6) / 7);
        double nose = 10 * patch(0, 137, 11, 26) + 14 * patch(0, 156, 11, 11) +
                      4.8 * (patch(14, 160, 6, 7) + patch(-14, 160, 6, 7)) -
                      1.45 * sulcus + 2 * patch(0, 164, 4.5, 6);
        double line = down - 184 + 2 * std::pow(x / 25, 2) - .7 * std::cos(x * .27);
        double lips = std::exp(-std::pow(x / 22, 4)) *
                          (3.7 * g(0, (line + 3.8) / 3.7) + 4.4 * g(0, (line - 4) / 4.6) - 2 * g(0, line / 1.6)) -
                      .85 * patch(21, 183, 4, 4) - 2.5 * patch(0, 196, 18, 5) +
                      1.1 * (patch(4, 174, 3.4, 6) + patch(-4, 174, 3.4, 6)) -
                      .7 * patch(0, 173, 3, 6);
        // Anchor the brow pad and pigment in the same rest coordinates.
        // A straight medial third rises toward the arch over the outer iris.
        const double fullness = r.face.shape.brow;
        const double tail = smooth((x - 40) / 20);
        const double browY = 104.5 + 1.6 * fullness - (1.8 - fullness) * smooth((x - 17) / 24) + 7 * tail;
        const double offset = down - browY;
        const double pad = smooth((x - 6) / 14) * smooth((64 - x) / 18) * g(offset / 7.5, 0);
        eyes += (1.1 + .4 * fullness) * pad;
        if (r.face.eye_colors && front > .5 && lining < .8)
        {
            // Feather the upper edge and keep a denser lower border.
            const double thickness = (4.1 + fullness) * (1 - .6 * smooth((x - 30) / 29));
            const double brow = smooth((x - 10 + .45 * offset) / 10) * smooth((61 - x) / 11) *
                                smooth((offset / thickness + 1.55) / 1.32) *
                                smooth((1.05 - offset / thickness) / .72);
            // The vermilion narrows at the commissures. The upper border
            // dips at the philtrum and the lower lip is fullest centrally.
            const double seam = down - 184 + .003 * x * x;
            const double bow = patch(6, 179, 4, 8) + patch(-6, 179, 4, 8);
            const double extent = (seam < 0 ? 6.8 + bow : 7.8) * (1 - .46 * smooth((x - 9) / 15));
            double lip = smooth((25 - x) / 6) * smooth((extent - std::abs(seam)) / 3) * smooth((.8 - lining) / .4);
            for (int i = 0; i < 3; ++i)
                color[i] *= float((1 - (.84 + .025 * i) * brow) *
                                  (1 - lip * ((i == 0 ? .15 : .39) + .27 * smooth(lining / .18))));
        }
        if (r.face.buzz_cut && down < 220)
        {
            // Map the hairline before facial motion and head proportion edits.
            // Descend at the temples, then turn around the helix to the nape.
            const double a = std::atan2(x, z - 8) * 180 / std::numbers::pi;
            const double hairline = 55 - 4 * smooth(a / 19) + 9 * smooth((a - 19) / 19) +
                                    33 * smooth((a - 38) / 23) + 34 * smooth((14 - std::abs(z - 40)) / 11) *
                                    smooth((a - 50) / 12) + 99 * smooth((a - 95) / 44);
            // Decorrelate successive samples on regular scalp rings.
            const double seed = std::sin(12.9898 * p.x / s + 78.233 * down + 37.719 * z) * 43758.5453;
            const double noise = 2 * (seed - std::floor(seed)) - 1;
            const double coverage = smooth((hairline - down + 4 + 1.35 * noise) / 10);
            const double fade = smooth((down - 61) / 88);
            const double tint = .076 + .13 * fade + .026 * noise;
            for (int i = 0; i < 3; ++i)
                color[i] = float(std::lerp(double(color[i]), tint * (1.18 - .16 * i), coverage));
        }
        double jaw = 13 * patch(0, 214, 29, 18) + 5 * (patch(46, 143, 24, 21) + patch(-46, 143, 24, 21)) +
                     4 * (patch(32, 166, 17, 25) + patch(-32, 166, 17, 25)) - 1.25 * patch(52, 171, 12, 27);
        p.z +=
            s * front * (1 - lining) *
            (eyes + r.face.nose_projection * nose + lips + jaw + 14 * patch(0, 65, 60, 42) + 4 * patch(0, 186, 36, 30));
        double orbit = smooth(x / 14) * smooth((70 - x) / 18) * smooth((35 - std::abs(down - 122)) / 15);
        double mouth = smooth((48 - x) / 20) * smooth((24 - std::abs(down - 184)) / 12);
        double shift = orbit * (32 * (r.face.eye_spacing - 1) + (x - 32) * (r.face.eye_width - 1)) +
                       mouth * x * (r.face.mouth_width - 1);
        p.x += (p.x < 0 ? -1 : 1) * s * front * shift;
        if (down > 148 && z > 2 && x < 71)
        {
            // Blend the mandible into the cheeks, tapering to a narrow
            // separation at the lips and a broad transition at the throat.
            double seal = down - 184 + .003 * x * x;
            double band = 1.1 + 15 * smooth((x - 5) / 38) + 11 * smooth((90 - z) / 38);
            // Compress the wet lip line without welding the two surfaces.
            double contact = smooth((26 - x) / 9) * smooth((z - 93) / 11) * std::exp(-seal * seal / 12);
            p.y += s * .76 * seal * contact;
            // Turn the wet lip upward behind the visible seam. The two
            // sheets overlap in projection while retaining a physical gap.
            const double tuck = smooth((110 - z) / 5) * smooth((z - 99) / 4) *
                                smooth((21 - x) / 8) * g(0, seal / 4);
            p.y += s * (1.25 + .65 * r.face.smile) * tuck * (1 - r.face.jaw_open);
            double lift = smooth((24 - x) / 12) * smooth((z - 100) / 9) * g(0, (seal + 2) / 5);
            p.y += s * 2.8 * lift * r.face.jaw_open;
            double corner = g((x - 22) / 9, seal / 8) * front;
            p.x -= (p.x < 0 ? -1 : 1) * 1.3 * s * corner * r.face.jaw_open;
            double weight = smooth(.5 + .5 * seal / band) * smooth((285 - down) / 61) * smooth((z - 2) / 63) *
                            smooth((71 - x) / 34);
            // Roll the wet margin into an oval instead of letting the full
            // mandible rotation end abruptly at the lip corners.
            // Ease into the commissure with zero slope. A fractional
            // power at the endpoint creases the adjacent cheek strips.
            const double span = std::min(1., x / 24.);
            const double oval = (1 - span * span) * (1 - smooth((x - 16) / 8));
            const double margin = .5 + .48 * oval * std::tanh(seal / .83);
            const double vermilion = smooth((26 - x) / 5) * smooth((z - 97) / 6) *
                                      g(0, seal / 5.5) * (1 - smooth(oral / 1.4));
            weight = std::lerp(weight, margin, vermilion);
            if (oral > 0)
            {
                double dental = smooth((oral - 2) / 2) * smooth((11 - oral) / 2);
                double inner = smooth((oral + .05) / .7) * smooth((3 - oral) / 1.4);
                weight = std::lerp(weight, smooth(.5 + seal / .9), inner * smooth((20 - x) / 8));
                double local = seal - 3.5;
                double lowerArch = smooth(.5 + local / .95);
                double width = smooth((18 - x) / 4);
                weight = std::lerp(weight, lowerArch, dental * width);
                // Carve the gaps between adjacent anterior crowns without
                // introducing disconnected surfaces or additional skin seams.
                double pitch = local < 0 ? 7.8 : 5.9;
                double gap = std::abs(std::remainder(x, pitch));
                double groove = g(gap / .66, 0);
                // The side wall bridges both arches. Fade enamel before
                // the jaw weights mix, or the bridge stretches into a
                // vertical tooth when the mouth opens.
                double enamel = smooth((std::abs(weight - .5) - .38) / .11);
                double crown = smooth((oral - 4) / .65) * smooth((8.7 - oral) / .65) * width;
                double edge = g((oral - 6.9) / 1.15, 0);
                p.z -= s * .65 * groove * crown * smooth((7 - oral) / 2);
                p.y += s * (1 - 2 * lowerArch) * edge * crown * (.75 * groove + .22 * x / 18);
                double gum = smooth((oral - 1) / 1.5) * smooth((11 - oral) / 2) *
                             (1 - .8 * dental * (1 - enamel * width));
                double tongue = smooth((oral - 9.8) / 2) * smooth((local + 5) / 4) * smooth((16 - x) / 5);
                double lift = 3.5 + 4 * r.face.tongue_lift;
                p.y += s * tongue * (lift * g(x / 13, (oral - 11.7) / 1.3) - .9 * g(x / 2, 0));
                p.z += s * tongue * 4 * g(x / 13, (oral - 12) / 1.5);
                for (int i = 0; i < 3; ++i)
                {
                    double c = std::lerp(double(color[i]), i == 0 ? .42 : .15, gum);
                    c = std::lerp(c, (.86 - .055 * i) * (1 - .52 * groove), crown * enamel);
                    color[i] = float(std::lerp(c, i == 0 ? .5 : .17, tongue));
                }
            }
            if (r.face.smile > 0)
            {
                // Exclude the temporal attachment before the skull map moves it posteriorly.
                const double gain = r.face.smile * s * smooth((z - 53) / 34) * smooth((71 - x) / 18) *
                                    smooth((down - 148) / 30) * smooth((228 - down) / 23);
                const double pull = g((x - 26) / 19, (seal + 2) / 19) * smooth(x / 24) *
                                    (1 - smooth(oral / 3.5));
                const double cheek = g((x - 40) / 16, (down - 162) / 21);
                const double upperLip = g(x / 18, (seal + 3) / 9) * (1 - smooth(oral / 2.5));
                p.x += std::copysign(gain * (4 * pull + 1.6 * cheek), p.x);
                p.y += gain * (4.6 * pull + 2 * cheek + 2.1 * upperLip);
                p.z += gain * (1.4 * cheek - 2.1 * pull);
            }
            jawWeight = weight;
        }
        if (!r.face.eye_joints)
            upper_expression(p, r.face, p.x >= 0 ? 1 : -1, s, dx, 122 - down, z - 86);
        return;
    }
    if (x > 220 && down > 650)
    {
        // Invert HandFrame::place so palm relief follows the wrist tilt and
        // hand length even when the arm span changes.
        const double side = p.x > 0 ? 1 : -1;
        const auto &wrist = rig.at(side > 0 ? "wrist.L" : "wrist.R").world_mm;
        const auto &hand = rig.at(side > 0 ? "hand.L" : "hand.R").world_mm;
        const double dx = hand.x - wrist.x;
        const double t = (p.y - wrist.y - .23 * side * (p.x - wrist.x)) / (hand.y - wrist.y - .23 * side * dx);
        const double u = side * (p.x - wrist.x - t * dx) / s;
        const double b = (p.z - std::lerp(wrist.z, hand.z, t)) / (s * r.hand.width);
        const double fade = smooth((t + .15) / .24) * smooth((.64 - t) / .11) * smooth((50 - std::abs(b)) / 12);
        double dorsum = 0;
        for (double target : {-31.5, -10.5, 10.5, 31.5})
        {
            double lane = target * (.42 + t);
            dorsum += .84 * g((b - lane) / 4.5, (t - .25) / .27) +
                      1.65 * g((b - target) / 8, (t - .505) / .065);
        }
        const double thenar = 4.2 * g((b - 11 - 31 * t) / 16, (t - .25) / .17);
        const double hypothenar = 3 * g((b + 25) / 14, (t - .27) / .21);
        // The two transverse creases overlap near the middle of the
        // palm. Curve the radial fold around the base of the thumb.
        const double distalFold = g((b + 14) / 23, (t - .46 + .0016 * b + .00005 * b * b) / .016);
        const double proximalFold = g((b - 6) / 24, (t - .37 - .0018 * b) / .018);
        const double radialFold = g((b - 4 - 320 * (t - .22) * (t - .22)) / 3.6, (t - .26) / .16);
        const double palm = thenar + hypothenar - 3 * g(b / 15, (t - .32) / .14) -
                            .92 * distalFold - .76 * proximalFold - .82 * radialFold;
        p.x += side * s * r.definition * fade * (smooth(u / 14) * dorsum - smooth(-u / 14) * palm);
    }
    if (p.y < 220 * s)
    {
        double side = p.x > 0 ? 1 : -1;
        const auto &ankle = rig.at(side > 0 ? "ankle.L" : "ankle.R").world_mm;
        double lateral = side * (p.x - ankle.x) / s;
        double height = p.y / s;
        // Paired malleoli, posterior tendon and the shallow dorsal tendons.
        double outer = g((height - 78) / 17, (z + 9) / 18) * smooth(lateral / 28);
        double inner = g((height - 92) / 16, (z - 3) / 19) * smooth(-lateral / 28);
        p.x += side * s * (6 * outer - 5 * inner);
        p.z -= s * smooth(-z / 32) * g((height - 133) / 48, 0) *
               (5 * g(lateral / 10, 0) - 2 * g((std::abs(lateral) - 16) / 7, 0));
        const FootFrame foot(r.foot);
        const double along = foot.neutral(z);
        double dorsal = smooth((height - 23) / 16) * g((along - 107) / 37, 0);
        for (double target : {-37., -14., 6., 25., 41.})
            p.y += s * dorsal * g((lateral / foot.breadth(along) - target * along / 157) / 4, 0);
        return;
    }
    if (down > 1000 && x < 200)
    {
        const double side = p.x > 0 ? 1 : -1;
        const auto &knee = rig.at(side > 0 ? "knee.L" : "knee.R").world_mm;
        const auto &ankle = rig.at(side > 0 ? "ankle.L" : "ankle.R").world_mm;
        const double t = (knee.y - p.y) / (knee.y - ankle.y);
        const double u = x - side * std::lerp(knee.x, ankle.x, t) / s;
        const double h = t * 350;
        const double fade = smooth((p.y / s - 220) / 55) * smooth((down - 1000) / 65) *
                            smooth((200 - x) / 35) * smooth(x / 24);
        // Patella, patellar ligament and the medial head of the quadriceps.
        const double cap = 5 * g(u / 23, (h + 3) / 26) - 2 * g((std::abs(u) - 27) / 9, h / 25);
        const double tendon = 3 * g(u / 11, (h - 35) / 22);
        const double vastus = 5 * g((u + 28 + .16 * (h + 50)) / 21, (h + 53) / 41);
        const double shin = 3 * g((u + 5) / 12, (h - 138) / 90);
        // The medial calf belly extends lower than the lateral one.
        const double calf = 7 * g((u + 22) / 25, (h - 135) / 75) + 5 * g((u - 23) / 23, (h - 103) / 60);
        const double hollow = -4 * g(u / 27, (h - .12 * u) / 16);
        const double cords = 3 * g((std::abs(u) - 32) / 11, (h + 19) / 47);
        p.z += s * fade * r.definition * (smooth((z - 12) / 33) * (cap + tendon + vastus + shin) -
                                          smooth((-z - 9) / 30) * (calf + hollow + cords));
    }
    if (down < 620 && z > 12)
    {
        // Follow the anterior deltoid border from the lateral clavicle
        // towards the humeral insertion of the pectoralis major.
        const auto &joint = rig.at(p.x > 0 ? "shoulder.L" : "shoulder.R").world_mm;
        const double h = (joint.y - p.y) / s;
        const double u = x - std::abs(joint.x) / s + 64 - .58 * h;
        const double fade = smooth((z - 12) / 38) * smooth((down - 285) / 40) * smooth((620 - down) / 50);
        const double groove = g(u / 13, (h - 42) / 58);
        const double cap = g((u - 37) / 35, (h - 49) / 70);
        p.z += s * r.definition * fade * (5 * cap - 3.8 * groove);
    }
    if (x > 195 || down > 1000)
        return;
    auto y = [&](const char *key) { return (p.y - rig.at(key).world_mm.y) / s; };
    double waist = y("lumbar"), chest = y("chest"), shoulder = y("upper_chest");
    double hip = y("hip.L");
    double front = smooth((z - 42) / 40), back = smooth((-z - 36) / 42);
    double relief = r.definition * smooth((195 - x) / 55);
    double clavicle = 4 * g((x - 88) / 74, (shoulder + 16 - .12 * x) / 9) - 3 * g(x / 18, (shoulder + 15) / 13);
    double belly = -5 * g(x / 8, (waist + 15) / 9) - 2 * g(x / 8, (waist - 75) / 130);
    for (double level : {12., 64., 114.})
        belly += 3 * g((x - 33) / 25, (waist - level) / 26);
    double pec = -3 * g((x - 72) / 58, (chest + 41 - .002 * (x - 68) * (x - 68)) / 10);
    double spine = -6 * g(x / 12, (waist - 72) / 210) + 4 * g((x - 25) / 15, waist / 130);
    double scapula = 5 * g((x - 82 - .23 * chest) / 34, (chest - 45) / 73);
    double dimples = -5 * g((x - 44) / 12, (hip - 81) / 14);
    double fold = -4 * g((x - 83) / 55, (hip + 63 - .003 * (x - 80) * (x - 80)) / 11);
    p.z += s * relief * (front * (clavicle + belly + pec) - back * (spine + scapula + dimples + fold));
}
} // namespace avatelier::detail
