/** @file
 * @ingroup physiology
 * @brief Skinning inputs and published body surfaces.
 */
#pragma once
#include <array>
#include <cstdint>
#include <glm/gtc/matrix_transform.hpp>
#include <stdexcept>
#include <vector>
namespace avatelier
{
// Template rig adapter. Positions in metres. Indices 17..46 are the two hands.
struct BodyPose
{
    using M = glm::mat4;
    using P = glm::vec3;
    using J = std::array<uint16_t, 4>;
    using W = std::array<float, 4>;
    std::vector<J> ids;
    std::vector<W> weights;
    float height = 1, reach = 1, width = 1, clearance = 0;
    bool female = false;
    M palette[47];
    bool interactive = false;
    BodyPose()
    {
        for (auto &m : palette)
            m = M(1);
    }
    static M translate(P p)
    {
        return glm::translate(M(1), p);
    }
    M skinMatrix(size_t i, const M *matrices) const
    {
        const auto &w = weights[i];
        const auto &j = ids[i];
        auto t = matrices[j[0]] * w[0];
        for (int k = 1; k < 4; ++k)
            if (w[k] > 0)
                t += matrices[j[k]] * w[k];
        return t;
    }
};
struct BodySurface
{
    using V = std::array<float, 3>;
    std::vector<V> positions, shading;
    // When false, retained buffers are scratch only. Use the input skinning.
    bool deformed = false;
    uint64_t generation = 0;
    std::array<glm::mat4, 47> publishedPose{};
    struct Sample
    {
        glm::vec3 position, normal;
    };
    Sample sample(const BodyPose &bind, size_t i, glm::vec3 p, glm::vec3 n) const
    {
        if (deformed)
            return {point(i), normal(i)};
        auto t = bind.skinMatrix(i, generation ? publishedPose.data() : bind.palette);
        n = glm::mat3(t) * n;
        return {glm::vec3(t * glm::vec4(p, 1)), glm::dot(n, n) > 1.e-12f ? glm::normalize(n) : glm::vec3(0, 1, 0)};
    }
    glm::vec3 point(size_t i) const
    {
        if (!deformed)
            throw std::logic_error("no deformed surface");
        auto v = positions.at(i);
        return {v[0], v[1], v[2]};
    }
    glm::vec3 normal(size_t i) const
    {
        if (!deformed)
            throw std::logic_error("no deformed surface");
        auto v = shading.at(i);
        return {v[0], v[1], v[2]};
    }
};
} // namespace avatelier
