/** @file
 * @ingroup physiology
 * @brief Frame scheduling, contact resolution and surface publication.
 */
#pragma once
#include "avatelier/body/contact_tissue.hpp"
namespace avatelier
{
/// Stateful per-character solver. Keep the same instance across consecutive frames.
struct BodyPhysics : ContactTissue
{
    /// Clear temporal state after a timeline discontinuity while retaining the topology.
    void cut()
    {
        history = false;
        unchanged = 0;
        layers.clear();
        sampledLayers.clear();
        priorLayers.clear();
        contacts.clear();
        for (auto &a : nodes)
            a.offset = a.slip = a.velocity = a.warm = P(0);
    }
    /// Advance tissue once, resolve contact and IK, and publish the accepted surface.
    /// The time step dt is in seconds and is clamped to [0.001, 0.05] after validation.
    /// @return True if a surface was published. False if advanceFrame did not accept a frame.
    /// @throws std::invalid_argument For negative or non-finite dt or mode outside 0 through 3.
    /// @param pose Skinning palette updated during IK.
    /// @param ik Mutable constraints and solved targets.
    /// @param skin Callback for refreshing the pose after IK.
    /// @param hands Allow finger conformance.
    /// @param dt Elapsed seconds before clamping.
    /// @param mode Contact mode from 0 through 3.
    /// @param prepareLayers Callback producing the tissue field for the clamped interval.
    /// @param debug Enable contact marking.
    /// @param mark Callback accepting a marked vertex index.
    template <class Rig, class Skin, class Layers, class Mark>
    bool step(BodyPose &pose, Rig &ik, Skin skin, bool hands, float dt, int mode, Layers prepareLayers, bool debug,
              Mark mark)
    {
        if (!std::isfinite(dt) || dt < 0 || mode < 0 || mode > 3)
            throw std::invalid_argument("invalid body frame");
        dt = std::clamp(dt, .001f, .05f);
        setLayers(prepareLayers(dt));
        if (!advanceFrame(pose, ik, skin, hands, dt, mode, !layers.empty()))
            return false;
        publish(pose, debug && mode && count, mark);
        return true;
    }
    std::array<P, 15> shownJoints{};
    static constexpr int groups[] = {0, 0, 0, 1, 1, 2, 0, 5, 5, 3, 3, 4, 0, 6, 6};
    /// Interpolate a displayed joint toward its IK goal using the accepted fraction of its limb's swept
    /// motion.
    /// @param ik Rig supplying target joint positions in metres.
    /// @param i Control index from 0 to 14.
    /// @return Projected joint position in metres.
    template <class Rig> glm::vec3 projectedJoint(const Rig &ik, int i) const
    {
        int c = chain(groups[i]);
        return glm::mix(glm::vec3(carry[c] * glm::vec4(shownJoints[i], 1)), ik.world[i], advance[c]);
    }
    float beforeIK = 0, afterIK = 0;
    /// Limit limb travel against contact, retry pinned IK where feasible and resolve the accepted
    /// contacts. The callback refreshes skinning after an IK trial.
    /// @param pose Mutable skinning pose.
    /// @param ik Rig whose pinned goals constrain the correction.
    /// @param updateIK Callback to refresh skinning after IK.
    /// @param hands Enable finger correction.
    /// @param dt Elapsed seconds.
    /// @param softness Compliance scale for contact.
    template <class Rig, class Skin>
    void solveContact(BodyPose &pose, Rig &ik, Skin updateIK, bool hands, float dt, float softness)
    {
        auto &s = *this;
        if (history)
            accepted = drive;
        auto start = s.accepted;
        auto hits = s.detect(pose, softness);
        beforeIK = afterIK = 0;
        if (ik.active && ik.contactPending)
        {
            ik.contactPending = false;
            auto targets = ik.pins;
            auto correction = [&](int i) { return projectedJoint(ik, i) + s.shift[groups[i]] - ik.world[i]; };
            // Project pinned limb controls only. Never write contact targets to history or saves.
            constexpr int joints[] = {4, 5, 7, 8, 10, 11, 13, 14};
            for (int i : joints)
            {
                auto key = Rig::names[i];
                if (!targets.contains(key))
                    continue;
                auto d = correction(i) * (1000.f / pose.height);
                beforeIK = std::max(beforeIK, glm::length(d));
                if (glm::length(d) < .5f)
                    continue;
                auto p = ik.result.skeleton.at(key).world_mm;
                targets[key] = {p.x + d.x, p.y + d.y, p.z + d.z};
            }
            afterIK = beforeIK;
            // Keep the local projection inside one broad-phase cell. Farther
            // jumps use the swept guard instead of retargeting across the body.
            if (beforeIK > .5f && beforeIK * pose.height <= 36.f)
            {
                auto handContacts = [&]() {
                    int mask = 0;
                    for (size_t i = 0; i < hits.size(); ++i)
                    {
                        if (hits[i].other < 0)
                            continue;
                        auto &a = s.nodes[i], &b = s.nodes[hits[i].other];
                        auto &arm = a.region ? a : b;
                        if ((!a.region || !b.region) && (arm.region == 1 || arm.region == 2) &&
                            std::abs(arm.rest.x) > .46f)
                            mask |= 1 << arm.region;
                    }
                    return mask;
                };
                int required = handContacts();
                auto original = ik.result;
                auto retry = [&]() {
                    updateIK();
                    s.accepted = start;
                    hits = s.detect(pose, softness);
                };
                ik.result = ik.rig->solveLocked(targets, ik.locks(), 18, true, true);
                retry();
                float remaining = 0;
                for (int i : joints)
                    if (targets.contains(Rig::names[i]))
                        remaining = std::max(remaining, glm::length(correction(i)) * 1000.f / pose.height);
                int worst = ik.worstPin();
                double error = worst < 0 ? 0 : ik.pinError(worst);
                // Reject a different IK branch that escapes contact by abandoning the pins.
                if ((handContacts() & required) == required && remaining < beforeIK &&
                    error <= original.target_error_mm + beforeIK + 2)
                {
                    ik.result.target_error_mm = error;
                    ik.constrained = true;
                    afterIK = remaining;
                }
                else
                {
                    ik.result = std::move(original);
                    retry();
                }
            }
        }
        drive = s.accepted;
        if (ik.active && hands)
            s.conform(pose, ik, softness, hits);
        s.resolve(dt, std::move(hits));
    }
    std::array<glm::mat4, 47> drive{};
    /// Solve the starting contacts and retain the accepted palette as the basis for subsequent motion.
    /// @param pose Initial palette.
    /// @param dt Elapsed seconds.
    /// @param softness Compliance scale for the first contact solve.
    void seed(const BodyPose &pose, float dt, float softness)
    {
        solve(pose, dt, softness);
        drive = accepted;
    }

    /// Process one candidate pose using the prepared tissue field. Return false when no surface update
    /// is needed. Call step() for the full publication sequence.
    /// @param pose Mutable palette for the candidate frame.
    /// @param ik Interactive rig holding pending contacts.
    /// @param updateIK Callback for regenerating the palette.
    /// @param hands Allow hand conformance.
    /// @param dt Clamped frame duration in seconds.
    /// @param skinMode Contact mode from 0 through 3.
    /// @param dynamic Keep updating while layers are moving.
    /// @return True if the caller should publish a new frame.
    template <class Rig, class Skin>
    bool advanceFrame(BodyPose &pose, Rig &ik, Skin updateIK, bool hands, float dt, int skinMode, bool dynamic)
    {
        if (skinMode)
        {
            if (!refresh(pose, dt) && !(ik.active && ik.contactPending) && !dynamic)
                return false;
            solveContact(pose, ik, updateIK, hands, dt, skinMode / 3.f);
        }
        else
        {
            std::copy_n(pose.palette, 47, accepted.begin());
            lift.assign(nodes.size(), glm::vec3(0));
            beforeIK = afterIK = 0;
            peak = 0;
            palms = phalanges = 0;
            displaced = returned = bulge = 0;
            shift.fill(glm::vec3(0));
            maxShift = rawDepth = residual = 0;
            swept = 0;
            count = 0;
            fraction = 1;
            armBody = armFold = legPair = handBody = 0;
            // Preserve the last feasible drive for the sweep on re-enable.
            // The displayed pose may already lie far inside another limb.
            unchanged = 0;
            contacts.clear();
            local.fill(P(0));
            for (auto &a : nodes)
            {
                a.offset = a.slip = a.velocity = a.warm = P(0);
            }
        }
        if (ik.active)
        {
            for (int i = 0; i < 15; i++)
            {
                if (skinMode)
                {
                    shownJoints[i] = projectedJoint(ik, i);
                }
                ik.contactShift[i] = skinMode ? shownJoints[i] - ik.world[i] + shift[groups[i]] : glm::vec3(0);
            }
        }

        return true;
    }
};
} // namespace avatelier
