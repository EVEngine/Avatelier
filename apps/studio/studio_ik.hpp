#pragma once
#include "../desktop_paths.hpp"
#include "avatelier/pose/smpl_vulkan.hpp"
#include <filesystem>
#include <glm/gtc/quaternion.hpp>
#include <iomanip>

// Control coordinates remain in the native rig's millimetres, independent of
// Studio height and camera. Only the GPU palette and view use template metres.
#include "avatelier/body/body_rig.hpp"
struct StudioIK : avatelier::BodyRig
{
    struct Snapshot
    {
        Pins pins;
        Angles angles;
    };
    std::vector<Snapshot> history;
    int hand = -1;
    P center{}, up{}, outward{};
    float distance = .63f;
    // One stable slot per control and axis. Keep the body list in sync
    // with the direction labels in main.nut.
    struct View
    {
        P eye, target, vertical, right, normal;
    };
    View handView(float turn) const
    {
        P n = P(glm::rotate(M(1), turn, up) * glm::vec4(outward, 0));
        P right = glm::normalize(glm::cross(up, n));
        P target = center + right * (.12f * distance);
        return {target + n * distance, target, up, right, n};
    }
    template <class Model, class Deform>
    void fingers(StudioPose &pose, const Model &model, Deform deform, int side, int b, P wrist)
    {
        auto &m = pose.palette;
        auto move = StudioPose::translate;
        int start = side * 15;
        if (!model.hasHands)
        {
            for (int i = 0; i < 15; i++)
                m[17 + start + i] = m[b + 2];
            return;
        }
        P joints[15];
        for (int i = 0; i < 15; i++)
        {
            auto v = deform(model.knuckles[start + i], 1.f, 0.f);
            joints[i] = P(v[0], v[1], v[2]);
        }
        P longitudinal = glm::normalize(joints[6] - wrist);
        P lateral = glm::normalize(joints[3] - joints[12]);
        P palm = glm::normalize(glm::cross(longitudinal, lateral)) * (side ? -1.f : 1.f);
        if (hand == side)
        {
            auto point = [&](P p) { return P(m[b + 2] * glm::vec4(p, 1)); };
            center = point(wrist + longitudinal * .099f * pose.height * pose.reach);
            up = glm::normalize(point(joints[6]) - point(wrist));
            outward = glm::normalize(glm::cross(up, point(joints[3]) - point(joints[12]))) * (side ? 1.f : -1.f);
            distance = .64f * pose.height * pose.reach;
        }
        for (int i = 0; i < 15; i++)
        {
            int n = i + start, id = 3 * (15 + n);
            const M &parent = i % 3 ? m[16 + n] : m[b + 2];
            P pivot = joints[i];
            digits[n] = P(parent * glm::vec4(pivot, 1));
            P along = glm::normalize(i % 3 == 2 ? pivot - joints[i - 1] : joints[i + 1] - pivot);
            P curl = glm::normalize(glm::cross(along, i < 3 ? glm::normalize(palm - lateral) : palm));
            M spread = glm::rotate(M(1), glm::radians(float(value(id + 1))) * (side ? -1.f : 1.f), palm);
            M flex = glm::rotate(M(1), glm::radians(float(value(id))), curl);
            m[17 + n] = parent * move(pivot) * spread * flex * move(-pivot);
        }
    }

    bool gpu = false;
    int selected = -1;
    float startX = 0, startY = 0, depth = 0;
    Point origin{};
    void init()
    {
        if (rig)
            return;
        auto next = std::make_unique<avatelier::AutoPose>();
        std::filesystem::path model;
        if (auto path = std::getenv("AVATELIER_SMPL_MODEL"))
            model = path;
        else
        {
            for (auto dir = avatelier::desktop::executableDirectory(); !dir.empty(); dir = dir.parent_path())
            {
                auto candidate = dir / "data/pose/smplik/trial.onnx";
                if (std::filesystem::is_regular_file(candidate))
                {
                    model = candidate;
                    break;
                }
                if (dir == dir.parent_path())
                    break;
            }
        }
        if (!model.empty())
        {
            next->setPredictor(avatelier::loadSmplVulkan(model, next->controls()));
            gpu = true;
        }
        rig = std::move(next);
        solve(true);
    }
    void remember()
    {
        if (history.size() >= 64)
            history.erase(history.begin());
        history.push_back({pins, angles});
    }
    static P metres(Point p)
    {
        return P(p.x, p.y, p.z) * .001f;
    }
    static M rotation(const avatelier::RigidMotion &t)
    {
        auto column = [](Point p) { return glm::vec4(p.x, p.y, p.z, 0); };
        return M(column(t.x), column(t.y), column(t.z), glm::vec4(0, 0, 0, 1));
    }
    template <class Model, class Deform>
    void skin(StudioPose &pose, const Model &model, eve::graphics::Mesh *mesh, Deform deform)
    {
        const auto &bind = rig->controls();
        auto &m = pose.palette;
        const float h = pose.height;
        auto move = StudioPose::translate;
        auto joint = [&](int i) { return metres(result.skeleton.at(names[i]).world_mm) * h; };
        auto rot = [&](const char *key) { return rotation(result.frames.at(key)); };
        for (int i = 0; i < 15; i++)
            world[i] = joint(i);
        auto trunk = [&](const char *key) {
            auto &f = result.frames.at(key);
            return move(metres(f.translation) * h) * rotation(f);
        };
        m[0] = trunk("pelvis");
        m[1] = trunk("chest");
        m[2] = trunk("upper_chest");
        m[3] = trunk("lumbar");
        m[4] = trunk("head");
        bool f = pose.female;
        for (int side = 0; side < 2; side++)
        {
            float sign = side ? -1.f : 1.f;
            int a = 3 + side * 6, b = 5 + side * 3;
            auto rest = [&](float x, float y, float z, bool arm) {
                auto v = deform(std::array<float, 3>{sign * x, y, z}, arm ? 1.f : 0.f, arm ? 0.f : 1.f);
                return P(v[0], v[1], v[2]);
            };
            P shoulder = f ? rest(.169f, 1.398f, -.005f, true) : rest(.185f, 1.407f, .013f, true);
            P elbow = f ? rest(.333f, 1.197f, .009f, true) : rest(.350f, 1.208f, .031f, true);
            P wrist = f ? rest(.458f, 1.067f, .149f, true) : rest(.488f, 1.071f, .208f, true);
            P hip = rest(.098f, .884f, 0, false);
            P knee = rest(f ? .149f : .166f, .467f, .01f, false);
            P ankle = rest(f ? .185f : .201f, .131f, 0, false);
            // Fit template segments to the native joints, preserving twist
            // about the bone and leaving transverse dimensions unchanged.
            auto segment = [&](int i, P u, P v) {
                P src = v - u, dst = world[i + 1] - world[i];
                P axis = glm::normalize(src);
                M r = rot(names[i]);
                P turned = P(r * glm::vec4(axis, 0));
                auto swing = glm::mat4_cast(glm::quat(turned, glm::normalize(dst)));
                auto stretch =
                    glm::mat3(1.f) + glm::outerProduct(axis, axis) * (glm::length(dst) / glm::length(src) - 1.f);
                return move(world[i]) * swing * r * M(stretch) * move(-u);
            };
            world[a] =
                P(m[2] * glm::vec4(shoulder, 1)) + joint(a) - P(m[2] * glm::vec4(metres(bind.at(names[a])) * h, 1));
            m[b] = segment(a, shoulder, elbow);
            m[b + 1] = segment(a + 1, elbow, wrist);
            M relative = rot(names[a + 2]) * glm::transpose(rot(names[a + 1]));
            m[b + 2] = move(world[a + 2]) * relative * move(-world[a + 2]) * m[b + 1];
            fingers(pose, model, deform, side, b, wrist);
            world[a + 3] = P(m[0] * glm::vec4(hip, 1));
            m[11 + side] = segment(a + 3, hip, knee);
            m[13 + side] = segment(a + 4, knee, ankle);
            m[15 + side] = move(world[a + 5]) * rot(names[a + 5]) * move(-ankle);
        }
        if (!mesh->setSkinPalette(glm::value_ptr(m[0]), 47))
            throw std::runtime_error("Studio IK palette upload failed");
    }
    // Perspective projection matching main.nut, in logical viewport pixels.
    P screen(int i, float turn, float height) const
    {
        float c = std::cos(turn), s = std::sin(turn);
        if (i >= 15)
        {
            auto v = handView(turn);
            auto delta = digits.at(i - 15) - v.eye;
            float depth = -glm::dot(delta, v.normal);
            return {680 + 1644.6f * glm::dot(delta, v.right) / depth,
                    410 - 1644.6f * glm::dot(delta, v.vertical) / depth, depth};
        }
        auto p = world.at(i)+contactShift.at(i);
        float dist = 4.97f * (.42f + .58f * height);
        float d = dist - p.x * s - p.z * c;
        return {680 + 1644.6f * (c * p.x - s * p.z - dist * .12f) / d, 410 - 1644.6f * (p.y - .931f * height) / d, d};
    }
    int pick(float x, float y, float turn, float height) const
    {
        float best = 16;
        int id = -1;
        int first = hand < 0 ? 0 : 15 + 15 * hand;
        for (int i = first; i < first + 15; i++)
        {
            auto p = screen(i, turn, height);
            float r = std::hypot(x - p.x, y - p.y);
            if (r < best)
            {
                best = r;
                id = i;
            }
        }
        return id;
    }
    void save(std::ostream &out) const
    {
        out << "IK1 " << active << " " << pins.size() << "\n" << std::setprecision(14);
        for (auto &[key, p] : pins)
            out << key << " " << p.x << " " << p.y << " " << p.z << "\n";
        out << "AX1 " << angles.size() << "\n";
        for (auto [id, v] : angles)
            out << id << " " << v << "\n";
    }
    bool read(std::istream &in)
    {
        std::string tag;
        Pins next;
        bool on = false;
        if (in >> tag)
        {
            int n;
            if (tag != "IK1" || !(in >> on >> n) || n < 0 || n > 15)
                return false;
            for (int i = 0; i < n; i++)
            {
                std::string key;
                Point p;
                if (!(in >> key >> p.x >> p.y >> p.z) ||
                    std::find(std::begin(names), std::end(names), key) == std::end(names) ||
                    !(std::hypot(p.x, p.y, p.z) < 5000))
                    return false;
                next[key] = p;
            }
        }
        Angles axes;
        if (on || !next.empty())
            init();
        if (in >> tag)
        {
            int count;
            if (tag != "AX1" || !(in >> count) || count < 0 || count > 135)
                return false;
            if (count)
                init();
            for (int i = 0; i < count; i++)
            {
                int id;
                double v;
                if (!(in >> id >> v))
                    return false;
                auto [lo, hi] = limits(id);
                if (lo == hi || !(v >= lo && v <= hi))
                    return false;
                axes[id] = v;
            }
        }
        angles = std::move(axes);
        hand = -1;
        active = on;
        selected = -1;
        history.clear();
        pins = std::move(next);
        if (rig)
            solve(true);
        return true;
    }
};
