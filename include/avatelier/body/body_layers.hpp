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
/// Estimate tissue depth in mm from the node region and front/back bind position for the packed proxy.
/// @param node Contact sample with region and bind position in metres.
/// @return Approximate depth in mm for the gravity model.
inline float proxyThicknessMm(const ContactWorld::Node &node)
{
    return node.region ? 7.f : node.rest.z > 0 ? 30.f : 20.f;
}
/// Evaluate muscle and fascia displacements on packed contact nodes when native character vertex
/// indices are unavailable.
struct ProxyMuscles
{
    TissueHistory history;
    std::vector<Vec3> combined;
    size_t contacts = 0;
    float peakMm = 0;
    /// Drop cached muscle results and peak displacement before changing poses or contact topology.
    void reset()
    {
        history = {};
        combined.clear();
        contacts = 0;
        peakMm = 0;
    }
    /// Combine muscle drives with an optional gravity vector per node. The returned view borrows the
    /// combined buffer until reset or reevaluation.
    /// @param world Bound contact mesh.
    /// @param pose Current skinning palette.
    /// @param rig Rig matching the packed controls.
    /// @param motion Solved joint frames for this update.
    /// @param gravity Optional node displacements in metres.
    /// @param drives Named muscle activations.
    /// @return Borrowed node offsets in metres, including gravity when supplied.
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
    /// Derive short-head biceps preview activation independently per arm from elbow flexion above five
    /// degrees, capped at 0.35.
    /// @param motion Solved channels containing left and right elbow angles in degrees.
    /// @return Preview drives keyed by short-head biceps names.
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
/// Maintain a gravity solver bound to packed contact nodes and expose its latest displacement field and
/// error state.
/// The host remains responsible for handling external commands.
struct ProxyGravity
{
    using P = avatelier::PointMm;
    std::unique_ptr<avatelier::GravityTissue> tissue;
    std::vector<avatelier::Vec3> offsets;
    P acceleration{0, -9810, 0};
    bool enabled = true, active = false;
    unsigned frames = 0;
    std::string error;
    /// Release the bound gravity solver and cached results so the next eligible frame rebinds the
    /// current geometry.
    void invalidate()
    {
        tissue.reset();
        offsets.clear();
        frames = 0;
        active = false;
        error.clear();
    }
    /// Flip the gravity switch and discard dynamics from the previous setting.
    void toggle()
    {
        enabled = !enabled;
        invalidate();
    }
    /// Extract the three linear basis columns of a pose matrix as a rigid frame with zero translation.
    /// Supply an unscaled rotation.
    /// @param m Pose matrix with rotation in its first three columns.
    /// @return A rigid basis with no translation.
    static avatelier::RigidMotion rotation(const glm::mat4 &m)
    {
        auto col = [&](int i) {
            auto v = glm::normalize(glm::vec3(m[i]));
            return P{v.x, v.y, v.z};
        };
        return {col(0), col(1), col(2), {}};
    }
    /// Advance gravity by dt seconds for an enabled female pose. A failed update stores an error and
    /// suspends further steps until invalidation.
    /// @param s Contact mesh for the current body shape.
    /// @param pose Current pose and template selection.
    /// @param dt Elapsed seconds.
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

/// Coordinate per-frame gravity and optional detailed muscle previews, tracking revisions to reject
/// stale background results.
struct LayerStack : ProxyGravity
{
    ProxyMuscles muscles;
    Channels evaluatedPose;
    std::future<ProxyMuscles> pendingSolve;
    size_t revision = 1, submitted = 0;
    std::string previewError;
    float stable = 0, blend = 0;
    std::vector<Vec3> blended;
    /// Invalidate pending preview results and clear the muscle blend while preserving gravity history.
    void discard()
    {
        ++revision;
        previewError.clear();
        stable = blend = 0;
        muscles.reset();
        evaluatedPose.clear();
        blended.clear();
    }
    /// Invalidate both gravity and muscle caches after a change to the underlying node layout.
    void invalidate()
    {
        ProxyGravity::invalidate();
        discard();
    }
    /// Switch gravity and restart both histories so the preview cannot blend across incompatible
    /// settings.
    void toggle()
    {
        enabled = !enabled;
        invalidate();
    }
    /// Advance the layers by dt seconds. Consume the returned node offsets before the next update.
    /// While a preview is pending the foreground gravity field remains available.
    /// @param world Bound contact mesh.
    /// @param pose Skinning palette for the frame.
    /// @param controls Rig and accepted pose controls.
    /// @param dt Elapsed seconds.
    /// @param detailed Enable muscle evaluation when the rig is active.
    /// @param background Allow asynchronous preview after the pose settles.
    /// @return Current per-node field, valid until the next layer update.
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

/// Native character backend that computes one combined skin delta relative to ordinary skinning. Apply
/// this delta only once.
class AnatomicalLayers
{
    GravityTissue gravity;
    TissueHistory history;
    std::vector<Vec3> offsets;
    Character bind;

  public:
    /// Initialize gravity and the reference skin from a matching bind character. The backend stores its
    /// own copy.
    /// @param character Reference skin, weights and skeleton.
    explicit AnatomicalLayers(const Character &character) : gravity(character), bind(character)
    {
    }
    /// Clear gravity, tissue history and cached offsets at a discontinuity.
    void reset()
    {
        gravity.reset();
        history = {};
        offsets.clear();
    }
    /// Evaluate the posed layers for dt seconds under world acceleration in mm/s². Cache skin offsets
    /// in metres for project().
    /// @param rig Rig matching the reference character.
    /// @param pose Solved frames for the current time.
    /// @param activation Activation by muscle name.
    /// @param dt Elapsed seconds.
    /// @param acceleration World acceleration in mm/s².
    /// @return Posed muscle and skin layers with deformation diagnostics.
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
    /// Gather the last evaluated offsets by native vertex index. Supply one valid index per contact
    /// node in node order.
    /// @param world Destination contact topology.
    /// @param map Native vertex index for each destination node.
    /// @return An owned displacement array ordered like the contact nodes.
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
