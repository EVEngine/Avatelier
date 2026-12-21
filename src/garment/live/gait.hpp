#pragma once
// Millimetre-space joint maps. The renderer consumes the same travel as the feet.
struct Gait
{
    using P = PointMm;
    static P add(P a, P b)
    {
        return {a.x + b.x, a.y + b.y, a.z + b.z};
    }
    static P sub(P a, P b)
    {
        return {a.x - b.x, a.y - b.y, a.z - b.z};
    }
    static P scale(P a, double f)
    {
        return {a.x * f, a.y * f, a.z * f};
    }
    static double ease(double t)
    {
        t = std::clamp(t, 0., 1.);
        return t * t * (3. - 2. * t);
    }
    struct Map
    {
        P x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}, offset{};
        P rotate(P v) const
        {
            return add(add(scale(x, v.x), scale(y, v.y)), scale(z, v.z));
        }
        P apply(P v) const
        {
            return add(rotate(v), offset);
        }
        static Map at(P joint, P goal, double pitch = 0, double yaw = 0, double roll = 0)
        {
            double a = std::cos(pitch), b = std::sin(pitch), c = std::cos(yaw), d = std::sin(yaw), e = std::cos(roll),
                   f = std::sin(roll);
            Map m{{e * c, f * c, -d},
                  {e * d * b - f * a, f * d * b + e * a, c * b},
                  {e * d * a + f * b, f * d * a - e * b, c * a}};
            m.offset = sub(goal, m.rotate(joint));
            return m;
        }
    };
    // Six alternating steps with half-length entry and exit. Hold world-space
    // support anchors while the other foot advances, with brief double support.
    static double walk(const Character &rest, Character &out, double drop, double lowered, double time)
    {
        const auto &rig = rest.skeleton;
        auto id = [&](const std::string &key) { return int(&rig.at(key) - rig.joints.data()); };
        auto joint = [&](const std::string &key) { return rig.at(key).world_mm; };
        constexpr double pi = 3.141592653589793;
        double step = std::clamp((time - .2) / .6, 0., 6.);
        double env = ease(step) * ease(6. - step);
        double travel = 500. * (step < 1   ? .5 * step * step
                                : step > 5 ? 5. - .5 * (6. - step) * (6. - step)
                                           : step - .5);
        double phase = step * pi;
        double swing = -std::cos(phase) * env, shift = -std::sin(phase) * env;
        double pelvic = -.065 * swing, chest = .080 * swing;
        P pelvis = joint("pelvis");
        P delta{28. * shift, 0, 0};
        struct Leg
        {
            P hip, knee, ankle, foot;
            double upper, lower, roll;
        };
        Leg legs[2];
        double sink = 0;
        for (int k = 0; k < 2; k++)
        {
            std::string tag = k ? ".R" : ".L";
            auto &l = legs[k];
            l.hip = joint("hip" + tag);
            l.knee = joint("knee" + tag);
            l.ankle = joint("ankle" + tag);
            l.upper = std::hypot(l.hip.y - l.knee.y, l.hip.z - l.knee.z);
            l.lower = std::hypot(l.knee.y - l.ankle.y, l.knee.z - l.ankle.z);
            double z = 0, h = 0, roll = 0;
            for (int j = k; j < 6; j += 2)
            {
                double u = std::clamp((step - j - .055) / .89, 0., 1.);
                double lift = std::sin(pi * u);
                lift *= lift;
                z += 500. * (std::min(j + 1, 5) - std::max(j - 1, 0)) * ease(u);
                h += lift * 74.;
                roll += .29 * std::sin(2 * pi * u) * lift;
            }
            l.roll = roll;
            l.foot = add(l.ankle, {0, h, z - travel});
            P hip = Map::at(pelvis, add(pelvis, delta), 0, pelvic, .023 * shift).apply(l.hip);
            double reach = l.upper + l.lower - 3. * env;
            sink = std::max(sink,
                            hip.y - l.foot.y - std::sqrt(std::max(0., reach * reach - std::pow(hip.z - l.foot.z, 2))));
        }
        delta.y = -sink;
        std::vector<Map> map(rig.joints.size());
        std::vector<bool> driven(map.size());
        auto set = [&](std::string key, Map m) {
            int j = id(key);
            driven[j] = true;
            map[j] = m;
            return m;
        };
        auto hips = set("pelvis", Map::at(pelvis, add(pelvis, delta), 0, pelvic, .023 * shift));
        auto lumbar = joint("lumbar"), sternum = joint("chest"), neck = joint("neck");
        auto waist = set("lumbar", Map::at(lumbar, hips.apply(lumbar), .035 * env, .2 * pelvic, -.013 * shift));
        auto torso = set("chest", Map::at(sternum, waist.apply(sternum), .025 * env, chest, -.023 * shift));
        set("neck", Map::at(neck, torso.apply(neck), .005 * env, .15 * chest, 0));
        for (int k = 0; k < 2; k++)
        {
            std::string tag = k ? ".R" : ".L";
            double side = k ? -1. : 1.;
            auto &l = legs[k];
            auto hip = hips.apply(l.hip);
            double dz = l.foot.z - hip.z, dy = hip.y - l.foot.y;
            double r = std::hypot(dz, dy);
            double alpha =
                std::acos(std::clamp((r * r + l.upper * l.upper - l.lower * l.lower) / (2 * r * l.upper), -1., 1.));
            double thigh = std::atan2(dz, dy) + alpha;
            P knee{(hip.x + l.foot.x) * .5 + l.knee.x - .5 * (l.hip.x + l.ankle.x), hip.y - l.upper * std::cos(thigh),
                   hip.z + l.upper * std::sin(thigh)};
            double shin = std::atan2(l.foot.z - knee.z, knee.y - l.foot.y);
            set("hip" + tag, Map::at(l.hip, hip, std::atan2(l.knee.z - l.hip.z, l.hip.y - l.knee.y) - thigh, 0,
                                     (knee.x - hip.x - l.knee.x + l.hip.x) / l.upper));
            set("knee" + tag, Map::at(l.knee, knee, std::atan2(l.ankle.z - l.knee.z, l.knee.y - l.ankle.y) - shin, 0,
                                      (l.foot.x - knee.x - l.ankle.x + l.knee.x) / l.lower));
            set("ankle" + tag, Map::at(l.ankle, l.foot, l.roll));
            // Small elevation and protraction around the sternum follow the
            // opposite leg. Blend the scapular skin separately from the humerus.
            double arm = side * swing, lag = -side * std::cos(phase - .52) * env;
            auto blade = shoulder_pose(rig, k ? Side::right : Side::left, lowered * (9. + 6. * std::abs(arm)));
            auto sc = blade.rest.sternum, ac = blade.rest.acromion;
            double reach = .067 * swing;
            auto collar = set("clavicle" + tag,
                              Map::at(sc, torso.apply(sc), .025 * env, chest + reach, blade.collar_rad - .023 * shift));
            set("scapula" + tag, Map::at(ac, collar.apply(ac), blade.tilt_rad + .036 * arm,
                                         chest + reach + side * .018 * lag, blade.blade_rad - .023 * shift));
            auto sh = joint("shoulder" + tag), el = joint("elbow" + tag);
            double angle = side * (std::atan2(sh.y - el.y, std::abs(el.x - sh.x)) - drop);
            el = Map::at(sh, sh, 0, 0, angle).apply(el);
            double pitch = .085 * lowered + .32 * arm;
            auto upper = set("shoulder" + tag, Map::at(sh, collar.apply(sh), pitch, chest, -side * .042 * lowered));
            double flex = .23 * lowered + .18 * env - .15 * lag;
            set("elbow" + tag, Map::at(el, upper.apply(el), pitch - flex, chest, -side * .042 * lowered));
        }
        for (size_t j = 0; j < map.size(); j++)
            if (!driven[j] && rig.joints[j].parent >= 0)
                map[j] = map[rig.joints[j].parent];
        for (size_t i = 0; i < out.positions.size(); i++)
        {
            auto &skin = rest.skin[i];
            auto v = out.positions[i], n = out.normals[i];
            P pos{}, normal{};
            for (int j = 0; j < 4; j++)
                if (skin.weights[j] > 0)
                {
                    auto &m = map[skin.joints[j]];
                    pos = add(pos, scale(m.apply({v[0] * 1000., v[1] * 1000., v[2] * 1000.}), skin.weights[j]));
                    normal = add(normal, scale(m.rotate({n[0], n[1], n[2]}), skin.weights[j]));
                }
            out.positions[i] = {float(pos.x * .001), float(pos.y * .001), float(pos.z * .001)};
            out.normals[i] = {float(normal.x), float(normal.y), float(normal.z)};
        }
        return travel * .001;
    }
};
