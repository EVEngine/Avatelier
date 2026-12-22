/** @file
 * @ingroup physiology
 * @brief Body contact queries and motion constraints.
 */
#pragma once
#include "avatelier/body/body_pose.hpp"
#include "avatelier/body/soft_tissue.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <stdexcept>
#include <unordered_map>

// Positions are in metres here. Only the local XPBD solve uses centimetres.
namespace avatelier
{
struct ContactWorld : BodySurface
{
    using P = glm::vec3;
    using V = std::array<float, 3>;
    using Face = avatelier::SoftTissue::Face;
    struct Node
    {
        int vertex, region;
        P rest, n, p{}, previous{}, normal{}, offset{}, slip{}, velocity{}, warm{};
        std::vector<int> near;
        int segment = -1;
        float area = 0;
        bool abdomen = false;
    };
    std::vector<Node> nodes;
    std::vector<V> layers, sampledLayers, priorLayers;
    static constexpr float radiusSquared = .035f * .035f;
    static float kernel(P r)
    {
        return std::max(0.f, 1 - sq(r) / radiusSquared);
    }
    template <class Visit> void stencil(int i, Visit visit)
    {
        visit(nodes[i], 1.f);
        for (int j : nodes[i].near)
        {
            float w = kernel(nodes[i].rest - nodes[j].rest);
            if (w > 0)
                visit(nodes[j], w * w);
        }
    }
    // Replace the whole tissue field once per frame, never during an IK retry.
    void setLayers(std::span<const V> field)
    {
        if (!field.empty() && field.size() != nodes.size())
            throw std::invalid_argument("layer topology");
        if (!layers.empty() && field.empty())
            unchanged = 0;
        priorLayers.swap(sampledLayers);
        layers.assign(field.begin(), field.end());
        sampledLayers.resize(field.size());
        for (int i = 0; i < int(field.size()); ++i)
        {
            P sum(0);
            float total = 0;
            stencil(i, [&](const Node &a, float w) {
                sum += vec(layers[&a - nodes.data()]) * w;
                total += w;
            });
            sampledLayers[i] = array(sum / total);
        }
    }
    std::vector<Face> faces;
    std::vector<unsigned> indices;
    std::vector<int> owner, blocks;
    std::array<glm::mat4, 47> saved{};
    std::array<glm::mat4, 47> accepted{};
    float fraction = 1;
    std::array<float, 5> advance{};
    std::array<glm::mat4, 5> carry{};
    static int chain(int g)
    {
        return g > 4 ? g - 2 : (g + 1) / 2;
    }
    float unchanged = 0;
    bool refresh(const BodyPose &pose, float dt)
    {
        for (int i = 0; i < 47; i++)
            if (pose.palette[i] != saved[i])
            {
                std::copy_n(pose.palette, 47, saved.begin());
                unchanged = 0;
                return true;
            }
        unchanged += dt;
        return unchanged < .45f;
    }
    std::vector<V> source, normals;
    bool history = false;
    int count = 0;
    float peak = 0;
    int armBody = 0, armFold = 0, legPair = 0, handBody = 0;
    static P vec(V a)
    {
        return {a[0], a[1], a[2]};
    }
    static V array(P a)
    {
        return {a.x, a.y, a.z};
    }
    static float sq(P p)
    {
        return glm::dot(p, p);
    }
    static P unit(P p)
    {
        return p / std::sqrt(std::max(1e-16f, sq(p)));
    }
    static P limit(P p, float maxLen)
    {
        return p * std::min(1.f, maxLen / std::sqrt(std::max(1e-16f, sq(p))));
    }
    static int key(glm::ivec3 c)
    {
        return c.x + 512 * c.y + 262144 * c.z;
    }
    template <class Geometry, class Model>
    void bind(const Geometry &g, const Model &model, const std::vector<unsigned> &shellSource, const BodyPose &pose)
    {
        indices = g.f;
        source = g.p;
        normals = g.n;
        owner.assign(model.body.p.size() + shellSource.size(), -1);
        blocks.resize((source.size() + 4095) / 4096);
        std::iota(blocks.begin(), blocks.end(), 0);
        std::unordered_map<uint64_t, int> grid;
        for (size_t i = 0; i < model.body.p.size(); i++)
        {
            P p = vec(source[i]);
            const auto &w = pose.weights[i];
            int joint = pose.ids[i][std::max_element(w.begin(), w.end()) - w.begin()];
            int seg = pose.interactive ? segment(joint) : -1;
            uint64_t id = uint32_t(key(glm::ivec3(glm::floor(p / (seg < 0 ? .014f : .008f)))));
            id |= uint64_t(seg + 1) << 32;
            auto a = vec(model.body.p[i]);
            if (a.y < .12f || a.y > 1.5f || model.regions[i][2])
                continue;
            int side = a.x < 0 ? 1 : 0;
            int region = model.regions[i][0] > .5f ? 1 + side : (a.y < .88f ? 3 + side : 0);
            auto [it, added] = grid.emplace(id, int(nodes.size()));
            if (added)
            {
                nodes.push_back({int(i), region, p, vec(normals[i])});
                nodes.back().segment = seg;
                nodes.back().abdomen = region == 0 && a.y > .89f && a.y < 1.28f && a.z > 0;
            }
            owner[i] = it->second;
        }
        for (size_t i = 0; i < shellSource.size(); i++)
            owner[model.body.p.size() + i] = owner[shellSource[i]];
        std::set<Face> unique;
        for (size_t i = 0; i < model.body.f.size(); i += 3)
        {
            Face f{owner[model.body.f[i]], owner[model.body.f[i + 1]], owner[model.body.f[i + 2]]};
            auto point = [&](int k) { return vec(source[model.body.f[i + k]]); };
            float area = glm::length(glm::cross(point(1) - point(0), point(2) - point(0))) / 6.f;
            for (int j : f)
                if (j >= 0)
                    nodes[j].area += area;
            std::sort(f.begin(), f.end());
            if (f[0] < 0 || f[0] == f[1] || f[1] == f[2] || !unique.insert(f).second)
                continue;
            faces.push_back(f);
            for (int a : f)
                for (int b : f)
                    if (a != b)
                        nodes[a].near.push_back(b);
        }
        for (auto &a : nodes)
        {
            auto &list = a.near;
            std::sort(list.begin(), list.end());
            list.erase(std::unique(list.begin(), list.end()), list.end());
        }
    }
    glm::mat4 transform(const BodyPose &pose, int i, bool display = false) const
    {
        return pose.skinMatrix(i, display ? accepted.data() : pose.palette);
    }
    // Gross motion follows the chain. Local compliance is solved separately.
    static int segment(int j)
    {
        return j >= 17 ? j - 17 : j == 7 ? 30 : j == 10 ? 31 : -1;
    }
    std::array<P, 32> local{};
    int palms = 0, phalanges = 0;
    float displaced = 0, returned = 0, bulge = 0;
    P displacement(int j) const
    {
        int seg = segment(j);
        return shift[group(j)] + (seg < 0 ? P(0) : local[seg]);
    }
    static int group(int joint)
    {
        if (joint < 5)
            return 0;
        if (joint <= 10)
            return joint == 5 ? 1 : joint == 8 ? 3 : joint < 8 ? 2 : 4;
        if (joint <= 16)
            return 5 + (joint - 11) % 2;
        return joint < 32 ? 2 : 4;
    }
    std::array<P, 7> shift{};
    float maxShift = 0, rawDepth = 0, residual = 0;
    int swept = 0;
    struct Hit
    {
        int other = -1;
        P axis{};
        float score = .015f * .015f;
        bool crossed = false;
    };
    // Rasterize a segment at half-cell spacing. Test candidate pairs in
    // continuous relative time, so contacts need not exist at either endpoint.
    std::vector<Hit> collect(const BodyPose &pose, bool retest)
    {
        constexpr float cell = .036f;
        struct Entry
        {
            int id, next;
        };
        std::vector<int> heads(32768, -1), seen(nodes.size(), -1);
        std::vector<Entry> entries;
        entries.reserve(nodes.size() * 2);
        auto bucket = [](glm::ivec3 v) { return (unsigned(key(v)) * 2654435761u) >> 17; };
        std::vector<Hit> hits(nodes.size());
        if (!retest)
        {
            swept = 0;
            rawDepth = 0;
            maxShift = 0;
            residual = 0;
            shift.fill(P(0));
        }
        for (int i = 0; i < int(nodes.size()); i++)
        {
            auto &a = nodes[i];
            auto t = transform(pose, a.vertex, retest);
            if (!retest && history)
                a.previous = P(transform(pose, a.vertex, true) * glm::vec4(a.rest, 1));
            if (!retest && history && !priorLayers.empty())
                a.previous += vec(priorLayers[i]);
            a.p = P(t * glm::vec4(a.rest, 1));
            if (!sampledLayers.empty())
                a.p += vec(sampledLayers[i]);
            a.normal = unit(glm::mat3(t) * a.n);
            if (!history)
                a.previous = a.p;
            auto &hit = hits[i];
            int steps = retest ? 1 : int(glm::length(a.p - a.previous) * 2 / cell) + 1;
            glm::ivec3 last(-999);
            for (int step = 0; step < steps; step++)
            {
                glm::ivec3 c(glm::floor((retest ? a.p : glm::mix(a.previous, a.p, (step + .5f) / steps)) / cell));
                if (c == last)
                    continue;
                last = c;
                for (int z = -1; z <= 1; z++)
                    for (int y = -1; y <= 1; y++)
                        for (int x = -1; x <= 1; x++)
                        {
                            for (int e = heads[bucket(c + glm::ivec3(x, y, z))]; e >= 0; e = entries[e].next)
                            {
                                int j = entries[e].id;
                                if (j == i || seen[j] == i)
                                    continue;
                                seen[j] = i;
                                const auto &b = nodes[j];
                                if (a.region == b.region && (a.region == 0 || a.region > 2))
                                    continue;
                                float exclusion = a.region >= 3 && b.region >= 3 ? .025f : .075f;
                                if (sq(a.rest - b.rest) < exclusion * exclusion || glm::dot(a.normal, b.normal) > -.48f)
                                    continue;
                                P n = unit(b.normal - a.normal);
                                P r = a.p - b.p, old = a.previous - b.previous;
                                float gap = glm::dot(r, n), start = glm::dot(old, n);
                                if (gap >= .002f)
                                    continue;
                                bool crossing = !retest && history && start >= -.014f && gap < start;
                                if (!crossing && sq(r) > cell * cell)
                                    continue;
                                float u = crossing ? std::clamp((start - .002f) / (start - gap), 0.f, 1.f) : 1.f;
                                P at = glm::mix(old, r, u);
                                // A shallow starting indentation may be driven deeper.
                                float cost = sq(at - n * glm::dot(at, n)) + .02f * std::min(.001f, gap * gap);
                                if (cost < hit.score)
                                    hit = {j, n, cost, crossing && sq(r) > cell * cell};
                            }
                        }
                auto bin = bucket(c);
                entries.push_back({i, heads[bin]});
                heads[bin] = int(entries.size()) - 1;
            }
        }
        return hits;
    }
    std::vector<Hit> contacts;
    float meshResidual = 0;
    // Only the remaining inward excursion of abdominal tissue can absorb
    // more hand travel. Read the last committed XPBD state even on IK retries.
    static float reserve(const Node &a, const Node &b, float softness)
    {
        const Node &skin = a.abdomen ? a : b;
        const Node &hand = a.abdomen ? b : a;
        if (!skin.abdomen || hand.region < 1 || hand.region > 2 || std::abs(hand.rest.x) <= .46f)
            return 0;
        float compression = std::max(0.f, -glm::dot(skin.warm, skin.normal));
        return softness * std::clamp(.016f - compression, 0.f, .007f);
    }
    std::vector<Hit> detect(const BodyPose &pose, float softness)
    {
        // Follow the moving parent even when a distal chain is blocked.
        advance.fill(1);
        carry.fill(glm::mat4(1));
        if (history)
        {
            carry[1] = carry[2] = pose.palette[2] * glm::inverse(accepted[2]);
            carry[3] = carry[4] = pose.palette[0] * glm::inverse(accepted[0]);
            for (int k = 0; k < 47; k++)
            {
                int c = chain(group(k));
                accepted[k] = c ? carry[c] * accepted[k] : pose.palette[k];
            }
        }
        auto hits = collect(pose, false);
        // Clip the displayed step at the first excessive compression. The
        // requested pose and IK goals remain unchanged for the next update.
        fraction = 1;
        for (int i = 0; i < int(nodes.size()); i++)
        {
            auto [j, n, cost, crossed] = hits[i];
            if (j < 0)
                continue;
            const auto &a = nodes[i];
            const auto &b = nodes[j];
            float gap = glm::dot(a.p - b.p, n), start = glm::dot(a.previous - b.previous, n);
            rawDepth = std::max(rawDepth, -gap);
            swept += crossed;
            const float travel = .009f + .004f * softness + reserve(a, b, softness);
            if (history && gap < -travel && start >= -travel - .0001f && gap < start - .0001f)
                for (int c : {a.region, b.region})
                    if (c)
                        advance[c] = std::min(advance[c], std::max(0.f, (start + travel) / (start - gap)));
        }
        fraction = *std::min_element(advance.begin(), advance.end());
        for (int k = 0; k < 47; k++)
        {
            float f = advance[chain(group(k))];
            accepted[k] = f >= 1 ? pose.palette[k] : accepted[k] * (1 - f) + pose.palette[k] * f;
        }
        if (fraction < 1)
            hits = collect(pose, true);
        return separate(pose, softness, std::move(hits));
    }
    std::vector<Hit> separate(const BodyPose &pose, float softness, std::vector<Hit> hits)
    {
        shift.fill(P(0));
        maxShift = 0;
        // Resolve the portion beyond the skin's compliance at limb scale.
        // Solve in the same weighted coordinates that drive the display mesh.
        for (int pass = 0; pass < 5; pass++)
        {
            for (int i = 0; i < int(nodes.size()); i++)
            {
                auto [j, n, cost, crossed] = hits[i];
                if (j < 0)
                    continue;
                auto &a = nodes[i];
                auto &b = nodes[j];
                float gap = glm::dot(a.p - b.p, n);

                const float allowance = .011f * softness + reserve(a, b, softness);
                if (gap >= -allowance)
                    continue;
                float w[7]{};
                for (int k = 0; k < 4; k++)
                {
                    w[group(pose.ids[a.vertex][k])] += pose.weights[a.vertex][k];
                    w[group(pose.ids[b.vertex][k])] -= pose.weights[b.vertex][k];
                }
                float denom = 0;
                for (int g = 1; g < 7; g++)
                {
                    gap += w[g] * glm::dot(shift[g], n);
                    denom += w[g] * w[g];
                }
                if (gap >= -allowance || denom < .15f)
                    continue;
                for (int g = 1; g < 7; g++)
                    if (w[g] != 0)
                        shift[g] = limit(shift[g] + n * ((-allowance - gap) * w[g] / denom), .014f);
            }
        }
        for (auto v : shift)
            maxShift = std::max(maxShift, glm::length(v));
        local.fill(P(0));
        std::array<float, 32> loads{};
        for (int i = 0; i < int(nodes.size()); ++i)
        {
            auto h = hits[i];
            if (h.other < 0)
                continue;
            auto &a = nodes[i], &b = nodes[h.other];
            if (a.region && b.region)
                continue;
            int seg = (a.region ? a : b).segment;
            if (seg < 0)
                continue;
            float depth = std::max(0.f, .002f - glm::dot(a.p - b.p, h.axis));
            local[seg] += (a.region ? 1.f : -1.f) * h.axis * depth * depth;
            loads[seg] += depth;
        }
        palms = phalanges = 0;
        for (int i = 0; i < 32; i++)
            if (loads[i] > 0)
            {
                (i >= 30 ? palms : phalanges)++;
                local[i] = limit(local[i] * ((i >= 30 ? .12f : .37f) / loads[i]), i >= 30 ? .0015f : .004f);
            }
        for (int i = 0; i < 30; i++)
        {
            P parent = local[i % 3 ? i - 1 : 30 + i / 15];
            local[i] = parent + limit(local[i] - parent, .002f);
        }
        for (auto &a : nodes)
            for (int k = 0; k < 4; k++)
                a.p += displacement(pose.ids[a.vertex][k]) * pose.weights[a.vertex][k];
        return hits;
    }
    // Fit free fingers to the abdominal tangent planes after the wrist IK pass.
    // Only the display palette changes. Re-test the bent fingers before XPBD.
    template <class Rig> void conform(const BodyPose &pose, const Rig &rig, float softness, std::vector<Hit> &hits)
    {
        if (!palms)
            return;
        std::vector<int> surface;
        std::array<bool, 2> pressing{};
        std::array<std::vector<int>, 30> pads;
        for (int i = 0; i < int(nodes.size()); ++i)
        {
            auto &a = nodes[i];
            if (a.abdomen)
                surface.push_back(i);
            if (a.segment >= 0 && a.segment < 30)
                pads[a.segment].push_back(i);
            int j = hits[i].other;
            if (j < 0)
                continue;
            auto &b = nodes[j];
            int seg = a.abdomen ? b.segment : b.abdomen ? a.segment : -1;
            if (seg >= 30)
                pressing[seg - 30] = true;
        }
        bool changed = false;
        std::array<glm::mat4, 2> palm{glm::mat4(1), glm::mat4(1)};
        for (int side = 0; side < 2; side++)
        {
            int wrist = 5 + 6 * side;
            if (!pressing[side] || advance[1 + side] < .999f || rig.angles.contains(3 * wrist))
                continue;
            P p = rig.world[wrist], u = rig.digits[side * 15 + 6] - p;
            P n(0);
            for (int i : surface)
            {
                P r = nodes[i].p - (p + u);
                n += nodes[i].normal * std::max(0.f, 1 - sq(r) / .0144f);
            }
            P axis = unit(glm::cross(u, -n));
            if (sq(axis) < .99f)
                continue;
            float angle = .275f;
            for (auto &a : nodes)
                if (a.segment == 30 + side)
                {
                    float lever = glm::dot(glm::cross(axis, a.p - p), -unit(n));
                    if (lever < .01f)
                        continue;
                    float best = .045f * .045f;
                    for (int j : surface)
                    {
                        auto &s = nodes[j];
                        float d = sq(a.p - s.p);
                        if (d >= best)
                            continue;
                        best = d;
                        float gap = glm::dot(a.p - s.p, s.normal);
                        angle = std::min(angle, std::max(0.f, gap + .011f) / lever);
                    }
                }
            palm[side] = BodyPose::translate(p) * glm::rotate(glm::mat4(1), angle, axis) * BodyPose::translate(-p);
            accepted[7 + side * 3] = palm[side] * accepted[7 + side * 3];
            changed |= angle > 0;
        }
        for (int base = 0; base < 30; base += 3)
        {
            int side = base / 15;
            if (!pressing[side] || advance[1 + side] < .999f)
                continue;
            glm::mat4 bend = palm[side];
            P delta = shift[2 + 2 * side];
            for (int k = base; k < base + 3; k++)
            {
                int id = (15 + k) * 3;
                if (base % 15 != 0 && !rig.angles.contains(id) && !rig.angles.contains(id + 1) && !pads[k].empty())
                {
                    P pivot = P(bend * glm::vec4(rig.digits[k], 1)) + delta;
                    P center(0);
                    for (int i : pads[k])
                        center += P(bend * glm::vec4(nodes[i].p - delta, 1)) + delta;
                    center /= float(pads[k].size());
                    float best = .105f * .105f;
                    int nearest = -1;
                    for (int i : surface)
                        if (float d = sq(nodes[i].p - center); d < best)
                        {
                            best = d;
                            nearest = i;
                        }
                    if (nearest >= 0)
                    {
                        auto &skin = nodes[nearest];
                        P n = skin.normal;
                        float gap = 1;
                        for (int i : pads[k])
                        {
                            P p = P(bend * glm::vec4(nodes[i].p - delta, 1)) + delta;
                            gap = std::min(gap, glm::dot(n, p - skin.p));
                        }
                        P axis = glm::cross(center - pivot, -n);
                        float arm = glm::length(axis);
                        if (arm > .003f && gap > .0005f)
                        {
                            float angle = std::min(k == base ? .39f : .21f, (gap + .001f) / (arm * 1.5f));
                            P p = pivot - delta;
                            bend = BodyPose::translate(p) * glm::rotate(glm::mat4(1), angle, axis / arm) *
                                   BodyPose::translate(-p) * bend;
                            changed = true;
                        }
                    }
                }
                accepted[17 + k] = bend * accepted[17 + k];
            }
        }
        if (changed)
            hits = separate(pose, softness, collect(pose, true));
    }
};
} // namespace avatelier
