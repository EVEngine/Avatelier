/** @file
 * @ingroup physiology
 * @brief Rig controls and pose constraints.
 */
#pragma once
#include "avatelier/pose/autopose.hpp"
#include "avatelier/body/body_pose.hpp"
#include <cmath>
namespace avatelier
{
// Pose pins are in native rig millimetres. Published joint positions use metres.
struct BodyRig
{
    using P = glm::vec3;
    using M = glm::mat4;
    using Pins = avatelier::PosePins;
    using Point = avatelier::PointMm;
    static constexpr const char *names[] = {"pelvis",  "chest",   "head",   "shoulder.L", "elbow.L",
                                            "wrist.L", "hip.L",   "knee.L", "ankle.L",    "shoulder.R",
                                            "elbow.R", "wrist.R", "hip.R",  "knee.R",     "ankle.R"};
    std::unique_ptr<avatelier::AutoPose> rig;
    Pins pins;
    using Angles = std::map<int, double>;
    Angles angles;

    std::array<P, 30> digits{};
    MotionResult result;
    std::array<P, 15> world{};
    bool active = false;
    static std::string channel(int i, int axis)
    {
        static const char *keys[9][3] = {{"pelvis.pitch", "pelvis.roll", "pelvis.yaw"},
                                         {"spine.pitch", "spine.roll", "spine.yaw"},
                                         {"neck.pitch", "neck.yaw", ""},
                                         {"lift", "reach", "twist"},
                                         {"elbow", "pronation", ""},
                                         {"wrist", "", ""},
                                         {"hip", "abduct", "turn"},
                                         {"knee", "", ""},
                                         {"ankle", "invert", ""}};
        if (i < 0 || i >= 15 || axis < 0 || axis > 2)
            return {};
        std::string key = keys[i >= 9 ? i - 6 : i][axis];
        if (!key.empty() && i >= 3)
            key += i >= 9 ? ".R" : ".L";
        return key;
    }
    std::pair<double, double> limits(int id) const
    {
        if (id < 0 || id >= 135)
            return {0, 0};
        int i = id / 3, a = id % 3;
        if (i < 15)
        {
            auto key = channel(i, a);
            if (key.empty() || !rig)
                return {0, 0};
            auto range = rig->axes().at(key);
            return {range.min, range.max};
        }
        bool thumb = (i - 15) % 15 < 3;
        int joint = (i - 15) % 3;
        if (a == 0)
            return {joint ? 0. : -15., thumb ? 65. : joint == 1 ? 105. : 80.};
        if (a == 1 && joint == 0)
            return thumb ? std::pair{-35., 40.} : std::pair{-22., 22.};
        return {0, 0};
    }
    double value(int id) const
    {
        if (angles.contains(id))
            return angles.at(id);
        auto k = channel(id / 3, id % 3);
        return result.pose.contains(k) ? result.pose.at(k) : 0.;
    }
    avatelier::Channels locks() const
    {
        avatelier::Channels locked;
        for (auto [id, v] : angles)
            if (id < 45)
                locked[channel(id / 3, id % 3)] = v;
        return locked;
    }

    std::array<P, 15> contactShift{};
    double pinError(int i) const
    {
        std::string key = names[i];
        if (!pins.contains(key))
            return -1.;
        auto frame = key.starts_with("elbow.") ? "shoulder" + key.substr(5) : key;
        auto p = result.frames.at(frame).apply(rig->controls().at(key)), q = pins.at(key);
        return std::hypot(p.x - q.x, p.y - q.y, p.z - q.z);
    }
    int worstPin() const
    {
        int id = -1;
        double error = -1;
        for (int i = 0; i < 15; i++)
            if (double d = pinError(i); d > error)
            {
                error = d;
                id = i;
            }
        return id;
    }
    bool contactPending = false, constrained = false;
    void solve(bool finish)
    {
        contactPending = true;
        constrained = false;
        result = rig->solveLocked(pins, locks(), finish ? 18 : 6, true, true);
    }
};
} // namespace avatelier
