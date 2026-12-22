/** @file
 * @ingroup physiology
 * @brief Tissue layer evaluation and temporal state.
 */
#pragma once
#include "avatelier/body/body_rig.hpp"
#include "avatelier/body/contact_world.hpp"
#include "avatelier/body/gravity_tissue.hpp"
#include <future>
#include <chrono>

namespace avatelier
{
inline float proxyThicknessMm(const ContactWorld::Node &node)
{
    return node.region ? 7.f : node.rest.z > 0 ? 30.f : 20.f;
}
// A packed rig has no native Character topology. Evaluate the existing
// fascia solver on the actual contact nodes, in the native rig scale.
struct ProxyMuscles
{
    TissueHistory history;
    std::vector<Vec3> combined;
    size_t contacts = 0;
    float peakMm = 0;
    void reset()
    {
        history = {};
        combined.clear();
        contacts = 0;
        peakMm = 0;
    }
    std::span<const Vec3> evaluate(const ContactWorld &world, const BodyPose &pose, const MotionRig &rig,
                                   const MotionResult &motion, std::span<const Vec3> gravity,
                                   const std::map<std::string, MuscleDrive> &drives)
    {
        if (!gravity.empty() && gravity.size() != world.nodes.size())
            throw std::invalid_argument("gravity topology");
        Character posed;
        posed.skeleton = motion.skeleton;
        using P = glm::vec3;
        for (size_t i = 0; i < world.nodes.size(); ++i)
        {
            const auto &node = world.nodes[i];
            auto m = world.transform(pose, node.vertex);
            P p = P(m * glm::vec4(node.rest, 1));
            if (!gravity.empty())
                p += world.vec(gravity[i]);
            posed.positions.push_back(world.array(p / pose.height));
            posed.normals.push_back(world.array(world.unit(glm::mat3(m) * node.n)));
            posed.fat_mm.push_back(proxyThicknessMm(node));
        }
        for (auto f : world.faces)
        {
            const auto &a = world.nodes[f[0]], &b = world.nodes[f[1]], &c = world.nodes[f[2]];
            if (glm::dot(glm::cross(b.rest - a.rest, c.rest - a.rest), a.n) < 0)
                std::swap(f[1], f[2]);
            posed.triangles.push_back({unsigned(f[0]), unsigned(f[1]), unsigned(f[2])});
        }
        auto solved = solve_body_muscles(posed, rig.geometry(motion, false), drives, true, &history);
        contacts = solved.fascia_contacts;
        peakMm = 0;
        combined.resize(world.nodes.size());
        for (size_t i = 0; i < combined.size(); ++i)
        {
            auto d = (world.vec(solved.layers.skin.positions[i]) - world.vec(posed.positions[i])) * pose.height;
            peakMm = std::max(peakMm, glm::length(d) * 1000.f);
            if (!gravity.empty())
                d += world.vec(gravity[i]);
            combined[i] = world.array(d);
        }
        return combined;
    }
    // Optional preview drive for rigs without an authored activation track.
    static std::map<std::string, MuscleDrive> flexion(const MotionResult &motion)
    {
        std::map<std::string, MuscleDrive> drives;
        for (std::string side : {".L", ".R"})
        {
            auto it = motion.pose.find("elbow" + side);
            if (it != motion.pose.end() && it->second > 5)
                drives["biceps_short" + side].activation = .35 * std::clamp((it->second - 5) / 105., 0., 1.);
        }
        return drives;
    }
};
// Fast proxy backend for packed rigs. Local command handling stays in the host.
struct ProxyGravity
{
    using P = avatelier::PointMm;
    std::unique_ptr<avatelier::GravityTissue> tissue;
    std::vector<avatelier::Vec3> offsets;
    P acceleration{0, -9810, 0};
    bool enabled = true, active = false;
    unsigned frames = 0;
    std::string error;
    void invalidate()
    {
        tissue.reset();
        offsets.clear();
        frames = 0;
        active = false;
        error.clear();
    }
    void toggle()
    {
        enabled = !enabled;
        invalidate();
    }
    static avatelier::RigidMotion rotation(const glm::mat4 &m)
    {
        auto col = [&](int i) {
            auto v = glm::normalize(glm::vec3(m[i]));
            return P{v.x, v.y, v.z};
        };
        return {col(0), col(1), col(2), {}};
    }
    void step(const ContactWorld &s, const BodyPose &pose, float dt)
    {
        active = false;
        if (!enabled || !pose.female || !error.empty())
            return;
        try
        {
            if (!tissue)
            {
                // Bind the actual morphed contact nodes, including shell parents.
                avatelier::Character bind;
                auto joint = [&](const char *name, double y) {
                    bind.skeleton.joints.push_back({name, -1, {}, {0, y * pose.height, 0}});
                };
                joint("pelvis", 930);
                joint("lumbar", 1090);
                joint("chest", 1300);
                joint("crown", 1750);
                for (auto &a : s.nodes)
                {
                    bind.positions.push_back({a.rest.x, a.rest.y, a.rest.z});
                    avatelier::SkinWeight w{};
                    if (a.region != 1 && a.region != 2)
                        w.weights[0] = 1;
                    bind.skin.push_back(w);
                    bind.fat_mm.push_back(proxyThicknessMm(a) * pose.height);
                }
                offsets.resize(s.nodes.size());
                tissue = std::make_unique<avatelier::GravityTissue>(bind);
            }
            tissue->offsets(offsets, rotation(pose.palette[1]), rotation(pose.palette[0]), dt, acceleration);
            active = true;
            ++frames;
        }
        catch (const std::exception &e)
        {
            error = e.what();
        }
    }
};

// A single driver owns both histories; a topology change resets both.
struct LayerStack : ProxyGravity
{
    ProxyMuscles muscles;
    Channels evaluatedPose;
    std::future<ProxyMuscles> pendingSolve;
    size_t revision = 1, submitted = 0;
    std::string previewError;
    float stable = 0, blend = 0;
    std::vector<Vec3> blended;
    void discard()
    {
        ++revision;
        previewError.clear();
        stable = blend = 0;
        muscles.reset();
        evaluatedPose.clear();
        blended.clear();
    }
    void invalidate()
    {
        ProxyGravity::invalidate();
        discard();
    }
    void toggle()
    {
        enabled = !enabled;
        invalidate();
    }
    std::span<const Vec3> advance(const ContactWorld &world, const BodyPose &pose, const BodyRig &controls, float dt,
                                  bool detailed, bool background = false)
    {
        ProxyGravity::step(world, pose, dt);
        auto field = active ? std::span<const Vec3>(offsets) : std::span<const Vec3>{};
        if (detailed && controls.active && controls.rig)
        {
            if (background)
            {
                if (evaluatedPose != controls.result.pose || controls.contactPending)
                {
                    discard();
                    evaluatedPose = controls.result.pose;
                }
                stable += dt;
                if (pendingSolve.valid() && pendingSolve.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
                {
                    try
                    {
                        auto solved = pendingSolve.get();
                        if (submitted == revision && solved.combined.size() == world.nodes.size())
                            muscles = std::move(solved);
                    }
                    catch (const std::exception &e)
                    {
                        if (submitted == revision)
                            previewError = e.what();
                    }
                }
                if (muscles.combined.empty())
                {
                    if (stable >= .15f && !pendingSolve.valid() && submitted != revision)
                    {
                        // Own all worker inputs. Gravity stays on the foreground clock.
                        ContactWorld snapshot;
                        snapshot.nodes = world.nodes;
                        snapshot.faces = world.faces;
                        submitted = revision;
                        pendingSolve = std::async(std::launch::async,
                            [snapshot = std::move(snapshot), pose, rig = controls.rig->motionRig(),
                             motion = controls.result] {
                                ProxyMuscles out;
                                out.evaluate(snapshot, pose, rig, motion, {}, ProxyMuscles::flexion(motion));
                                return out;
                            });
                    }
                    return field;
                }
                blend = std::min(1.f, blend + dt * 4);
                blended.resize(muscles.combined.size());
                for (size_t i = 0; i < blended.size(); ++i)
                    for (int k = 0; k < 3; ++k)
                        blended[i][k] = muscles.combined[i][k] * blend + (field.empty() ? 0.f : field[i][k]);
                return blended;
            }
            if (!active && !controls.contactPending && !muscles.combined.empty() &&
                evaluatedPose == controls.result.pose)
                return muscles.combined;
            auto result = muscles.evaluate(world, pose, controls.rig->motionRig(), controls.result, field,
                                           ProxyMuscles::flexion(controls.result));
            evaluatedPose = controls.result.pose;
            return result;
        }
        if (!muscles.combined.empty() || stable > 0)
            discard();
        return field;
    }
};

// Detailed backend for native rigs. Use the final skin delta ONCE. Fascia and
// skin slide are already included by body_layers and must not be added again.
class AnatomicalLayers
{
    GravityTissue gravity;
    TissueHistory history;
    std::vector<Vec3> offsets;
    Character bind;

  public:
    explicit AnatomicalLayers(const Character &character) : gravity(character), bind(character)
    {
    }
    void reset()
    {
        gravity.reset();
        history = {};
        offsets.clear();
    }
    BodyMuscles evaluate(const MotionRig &rig, const MotionResult &pose, const Channels &activation, double dt,
                         PointMm acceleration = {0, -9810, 0})
    {
        auto raw = rig.skin(bind, pose);
        auto result = gravity.muscles(rig, pose, activation, dt, &history, acceleration);
        auto &skin = result.layers.skin.positions;
        if (skin.size() != raw.positions.size())
            throw std::logic_error("anatomy topology mismatch");
        offsets.resize(skin.size());
        for (size_t i = 0; i < skin.size(); ++i)
            for (int k = 0; k < 3; ++k)
                offsets[i][k] = skin[i][k] - raw.positions[i][k];
        return result;
    }
    // Explicit proxy-to-native correspondence, never nearest-index guessing.
    std::vector<Vec3> project(const ContactWorld &world, std::span<const unsigned> map) const
    {
        if (map.size() != world.nodes.size())
            throw std::invalid_argument("anatomy node map");
        std::vector<Vec3> mapped;
        mapped.reserve(map.size());
        for (auto i : map)
            mapped.push_back(offsets.at(i));
        return mapped;
    }
};
} // namespace avatelier
