/** @file
 * @ingroup physiology
 * @brief Local soft-tissue response around contact nodes.
 */
#pragma once
#include "avatelier/body/contact_world.hpp"
namespace avatelier
{
/// Persistent XPBD contact response indexed by stable body nodes. Only the active neighbourhood is
/// rebuilt each frame.
struct ContactTissue : ContactWorld
{
    /// Detect and resolve contacts for the supplied pose over dt seconds using the requested softness.
    /// @param pose Palette for the current step.
    /// @param dt Elapsed seconds.
    /// @param softness Contact compliance scale.
    void solve(const BodyPose &pose, float dt, float softness)
    {
        resolve(dt, detect(pose, softness));
    }
    /// Integrate the active two-layer patches from the accepted hit set and transfer their response to
    /// persistent node state.
    /// @param dt Elapsed seconds.
    /// @param hits Accepted per-node contact candidates.
    void resolve(float dt, std::vector<Hit> hits)
    {
        armBody = armFold = legPair = handBody = 0;
        std::vector<int> active(nodes.size(), -1), ids;
        std::vector<float> depth(nodes.size());
        std::vector<avatelier::TissuePair> pairs;
        std::vector<P> drag(nodes.size());
        auto add = [&](int i) {
            if (active[i] < 0)
            {
                active[i] = int(ids.size());
                ids.push_back(i);
            }
            return active[i];
        };
        for (int i = 0; i < int(nodes.size()); i++)
        {
            auto [j, axis, cost, crossed] = hits[i];
            if (j < 0)
                continue;
            auto &a = nodes[i];
            auto &b = nodes[j];

            float penetration = std::clamp(.002f - glm::dot(a.p - b.p, axis), 0.f, .024f);
            if (penetration <= 0)
                continue;
            if (a.region == b.region)
                ++armFold;
            if (a.region >= 3 && b.region >= 3)
                ++legPair;
            if (std::min(a.region, b.region) == 0 && std::max(a.region, b.region) <= 2)
            {
                ++armBody;
                if (std::abs((a.region ? a : b).rest.x) > .46f)
                    ++handBody;
            }
            float gap = glm::dot(a.p - b.p, axis) + penetration;
            pairs.push_back({add(i), add(j), {axis.x, axis.y, axis.z}, 100. * gap});
            depth[i] = std::max(depth[i], penetration);
            depth[j] = std::max(depth[j], penetration);
            if (history)
            {
                P r = (b.p - b.previous) - (a.p - a.previous);
                P slip = limit(r - axis * glm::dot(axis, r), .18f * penetration);
                drag[i] += slip;
                drag[j] -= slip;
            }
        }
        history = true;
        count = int(pairs.size());
        for (int ring = 0; ring < 2; ring++)
        {
            size_t end = ids.size();
            for (size_t k = 0; k < end; k++)
                for (int j : nodes[ids[k]].neighbors)
                    add(j);
        }
        std::vector<avatelier::TissuePoint> inner, outer;
        std::vector<Face> triangles;
        for (int i : ids)
        {
            auto &a = nodes[i];
            float pressure = 0;
            for (int j : a.neighbors)
                pressure += depth[j];
            pressure /= std::max(1.f, float(a.neighbors.size()));
            a.slip = limit(a.slip * std::exp(-12.f * dt) + drag[i], .003f);
            P p = a.p + a.slip + a.normal * (.24f * std::max(0.f, pressure - depth[i]));
            P q = p - a.normal * .012f;
            outer.push_back({100. * p.x, 100. * p.y, 100. * p.z});
            inner.push_back({100. * q.x, 100. * q.y, 100. * q.z});
        }
        if (count)
        {
            for (auto [i, j, k] : faces)
            {
                if (active[i] < 0 || active[j] < 0 || active[k] < 0)
                    continue;
                const auto &a = nodes[i], &b = nodes[j], &c = nodes[k];
                P face = glm::cross(b.p - a.p, c.p - a.p);
                if (std::abs(glm::dot(face, a.normal)) < .000025f || glm::dot(a.normal, b.normal) < .8f ||
                    glm::dot(a.normal, c.normal) < .8f)
                    continue;
                triangles.push_back({active[i], active[j], active[k]});
            }
            avatelier::SoftTissue tissue(inner, outer, triangles, {}, .08);
            for (size_t k = 0; k < ids.size(); ++k)
            {
                const auto &a = nodes[ids[k]];
                auto x = a.warm * 100.f, v = a.velocity * 100.f;
                tissue.restoreParticle(k, {x.x, x.y, x.z}, {v.x, v.y, v.z});
            }
            const int steps = std::max(1, int(std::ceil(dt * 90.f)));
            for (int pass = 0; pass < steps; ++pass)
                tissue.step(double(dt) / steps, {}, pairs);
            for (size_t k = 0; k < ids.size(); ++k)
            {
                auto &a = nodes[ids[k]];
                const auto q = tissue.positions()[k], v = tissue.velocities()[k], b = outer[k];
                a.warm = limit(P(q.x - b.x, q.y - b.y, q.z - b.z) * .01f, .016f);
                a.velocity = limit(P(v.x, v.y, v.z) * .01f, .25f);
            }
            outer = tissue.positions();
        }
        peak = 0;
        for (int i = 0; i < int(nodes.size()); i++)
        {
            auto &a = nodes[i];
            P target{};
            if (active[i] >= 0)
            {
                auto q = outer[active[i]];
                target = limit(P(q.x, q.y, q.z) * .01f - a.p, .016f);
            }
            else
                a.slip = a.warm = a.velocity = P(0);
            a.offset = depth[i] > .001f
                           ? target
                           : glm::mix(a.offset, target, 1 - std::exp(-(active[i] >= 0 ? 70.f : 24.f) * dt));
            peak = std::max(peak, glm::length(a.offset));
        }
        // Project the actual interpolation stencil. A separated proxy pair
        // can still overlap after averaging the offsets with its neighbours.
        for (int pass = 0; pass < 5; ++pass)
            for (int i : ids)
            {
                auto h = hits[i];
                if (h.other < 0)
                    continue;
                float total[2]{}, denom = 0;
                P r = nodes[i].p - nodes[h.other].p;
                for (int side = 0; side < 2; ++side)
                {
                    float d = 0;
                    P sum(0);
                    stencil(side ? h.other : i, [&](Node &a, float w) {
                        total[side] += w;
                        d += w * w;
                        sum += w * a.offset;
                    });
                    r += (side ? -1.f : 1.f) * sum / total[side];
                    denom += d / (total[side] * total[side]);
                }
                float correction = .0003f - glm::dot(r, h.axis);
                if (correction <= 0)
                    continue;
                for (int side = 0; side < 2; ++side)
                    stencil(side ? h.other : i, [&](Node &a, float w) {
                        a.offset = limit(
                            a.offset + h.axis * ((side ? -1.f : 1.f) * w * correction / (total[side] * denom)), .016f);
                        peak = std::max(peak, glm::length(a.offset));
                    });
            }
        for (int i = 0; i < int(nodes.size()); i++)
        {
            auto h = hits[i];
            if (h.other < 0)
                continue;
            auto &a = nodes[i];
            auto &b = nodes[h.other];

            residual = std::max(residual, -glm::dot(a.p + a.offset - b.p - b.offset, h.axis));
        }
        redistribute(depth);
        contacts = std::move(hits);
    }
    // First-order volume change integral over the front abdominal surface.
    // Keep the return field separate so it cannot feed back into XPBD.
    std::vector<P> lift;
    /// Estimate indentation volume from abdominal depths and distribute compensating bulge separately
    /// from the solver history.
    /// @param depth Indentation depth per node in metres.
    void redistribute(const std::vector<float> &depth)
    {
        displaced = returned = bulge = 0;
        lift.assign(nodes.size(), P(0));
        std::vector<int> patch;
        for (int i = 0; i < int(nodes.size()); ++i)
        {
            auto &a = nodes[i];
            if (!a.abdomen || depth[i] <= 0)
                continue;
            patch.push_back(i);
            displaced += a.area * std::max(0.f, -glm::dot(a.normal, a.offset));
        }
        if (displaced < 1.e-8f)
            return;
        float integral = 0, existing = 0;
        for (int i = 0; i < int(nodes.size()); ++i)
        {
            auto &a = nodes[i];
            if (!a.abdomen || depth[i] > 0)
                continue;
            float distance2 = .011f;
            for (int j : patch)
                distance2 = std::min(distance2, sq(nodes[j].p - a.p));
            if (distance2 >= .004225f)
                continue;
            displaced += a.area * std::max(0.f, -glm::dot(a.normal, a.offset));
            existing += a.area * std::max(0.f, glm::dot(a.normal, a.offset));
            if (std::any_of(a.neighbors.begin(), a.neighbors.end(), [&](int j) { return depth[j] > 0; }))
                continue;
            float d = std::sqrt(distance2);
            float weight = glm::smoothstep(.012f, .027f, d) * (1 - glm::smoothstep(.027f, .065f, d));
            lift[i] = a.normal * weight;
            integral += a.area * weight;
        }
        float scale = std::clamp((.88f * displaced - existing) / std::max(integral, 1.e-8f), 0.f, .005f);
        for (int i = 0; i < int(nodes.size()); ++i)
            if (sq(lift[i]) > 0)
            {
                auto &a = nodes[i];
                lift[i] *= std::min(scale, std::max(0.f, .016f - glm::length(a.offset)));
                returned += a.area * glm::length(lift[i]);
                bulge = std::max(bulge, glm::length(lift[i]));
                peak = std::max(peak, glm::length(a.offset + lift[i]));
            }
    }
    float gravityPeakMm = 0;
    /// Commit the accepted palette and any deformed positions and normals to the surface. The mark
    /// callback supplies optional debug visualization.
    /// @param pose Current pose for publication.
    /// @param debug Enable marking for visualization.
    /// @param mark Callback receiving affected vertex indices.
    template <class Mark> void publish(const BodyPose &pose, bool debug, Mark mark)
    {
        const auto *gravity = layers.empty() ? nullptr : &layers;
        ++generation;
        publishedPose = accepted;
        gravityPeakMm = 0;
        std::vector<float> gravityPeaks(blocks.size());
        meshResidual = 0;
        if (fraction >= 1 && peak < .00005f && maxShift < .00005f && !debug && !gravity)
        {
            deformed = false;
            return;
        }
        positions.resize(source.size());
        shading.resize(source.size());
        std::vector<unsigned char> affected(nodes.size());
        for (int i = 0; i < int(nodes.size()); i++)
            if ((gravity && sq(vec((*gravity)[i])) > 1.e-12f) || sq(nodes[i].offset) > 1.e-10f || sq(lift[i]) > 1.e-10f)
            {
                affected[i] = 1;
                for (int j : nodes[i].neighbors)
                    affected[j] = 1;
            }
        for (int block : blocks)
        {
            for (int i = block * 4096; i < std::min(int(source.size()), (block + 1) * 4096); ++i)
            {
                auto t = transform(pose, i, true);
                for (int k = 0; k < 4; k++)
                    t[3] += glm::vec4(displacement(pose.ids[i][k]) * pose.weights[i][k], 0);
                P bind = vec(source[i]), p = P(t * glm::vec4(bind, 1)), n = unit(glm::mat3(t) * vec(normals[i]));
                int id = i < int(owner.size()) ? owner[i] : -1;
                if (id >= 0 && affected[id])
                {
                    auto &a = nodes[id];
                    P delta{}, gradient{}, center{}, gravityDelta{};
                    float total = 0;
                    auto blend = [&](const Node &sample) {
                        P r = sample.rest - bind;
                        float w = kernel(r);
                        P dir = glm::mat3(t) * r * (4 * w / radiusSquared);
                        auto index = &sample - nodes.data();
                        P offset = sample.offset + lift[index];
                        if (gravity)
                        {
                            auto g = vec((*gravity)[index]);
                            offset += g;
                            gravityDelta += w * w * g;
                        }
                        gradient += dir * glm::dot(n, offset);
                        center += dir;
                        delta += w * w * offset;
                        total += w * w;
                    };
                    blend(a);
                    for (int j : a.neighbors)
                        blend(nodes[j]);
                    if (total > 1e-6f)
                    {
                        if (gravity)
                            gravityPeaks[block] = std::max(gravityPeaks[block], sq(gravityDelta / total));
                        delta /= total;
                        p += delta;
                        n = unit(n - (gradient - center * glm::dot(n, delta)) / total);
                        if (debug && sq(delta) > 1.e-8f)
                            mark(i);
                    }
                }
                positions[i] = array(p);
                shading[i] = array(n);
            }
        }
        for (size_t i = 0; i < contacts.size(); ++i)
        {
            const auto &h = contacts[i];
            if (h.other >= 0)
                meshResidual = std::max(
                    meshResidual,
                    -glm::dot(vec(positions[nodes[i].vertex]) - vec(positions[nodes[h.other].vertex]), h.axis));
        }
        for (float peakSquared : gravityPeaks)
            gravityPeakMm = std::max(gravityPeakMm, 1000.f * std::sqrt(peakSquared));
        deformed = true;
    }
};
} // namespace avatelier
