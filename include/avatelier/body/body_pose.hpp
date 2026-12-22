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
/// Skinning input in metres. Vertex joint IDs and weights address a 47-matrix palette whose last 30
/// entries drive the fingers.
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
    /// Initialize every joint transform to identity. Populate per-vertex indices and weights before
    /// sampling.
    BodyPose()
    {
        for (auto &m : palette)
            m = M(1);
    }
    /// Build a homogeneous translation matrix for a displacement in metres.
    /// @param p Translation in metres.
    /// @return Translation in the last column of a homogeneous transform.
    static M translate(P p)
    {
        return glm::translate(M(1), p);
    }
    /// Blend the four palette entries for vertex i using its skin weights. Both vertex arrays and the
    /// supplied palette must cover every referenced index.
    /// @param i Vertex index into weights and joint IDs.
    /// @param matrices Palette indexed by the vertex joint IDs.
    /// @return Linear blend matrix for the selected vertex.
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
/// Snapshot of the most recently published body surface. Use sample() to handle both deformed and
/// palette-only frames.
struct BodySurface
{
    using V = std::array<float, 3>;
    std::vector<V> positions, shading;
    // When false, retained buffers are scratch only. Use the input skinning.
    bool deformed = false;
    uint64_t generation = 0;
    std::array<glm::mat4, 47> publishedPose{};
    /// A model-space vertex position in metres paired with its shading normal.
    struct Sample
    {
        glm::vec3 position, normal;
    };
    /// Read deformed vertex i when available, otherwise skin bind position p and normal n with the
    /// published palette or the initial bind palette.
    /// @param bind Matching bind weights and initial transforms.
    /// @param i Vertex index in the bound mesh.
    /// @param p Bind position in metres.
    /// @param n Bind shading normal.
    /// @return Position in metres and shading normal for one vertex.
    Sample sample(const BodyPose &bind, size_t i, glm::vec3 p, glm::vec3 n) const
    {
        if (deformed)
            return {point(i), normal(i)};
        auto t = bind.skinMatrix(i, generation ? publishedPose.data() : bind.palette);
        n = glm::mat3(t) * n;
        return {glm::vec3(t * glm::vec4(p, 1)), glm::dot(n, n) > 1.e-12f ? glm::normalize(n) : glm::vec3(0, 1, 0)};
    }
    /// Read a deformed position in metres by vertex index. Throws std::logic_error when only skinning
    /// is available.
    /// @param i Vertex index in the published positions.
    /// @return Published XYZ coordinates in metres.
    glm::vec3 point(size_t i) const
    {
        if (!deformed)
            throw std::logic_error("no deformed surface");
        auto v = positions.at(i);
        return {v[0], v[1], v[2]};
    }
    /// Read the deformed shading normal by vertex index. Throws std::logic_error when only skinning is
    /// available.
    /// @param i Vertex index in the published normals.
    /// @return Published shading direction.
    glm::vec3 normal(size_t i) const
    {
        if (!deformed)
            throw std::logic_error("no deformed surface");
        auto v = shading.at(i);
        return {v[0], v[1], v[2]};
    }
};
} // namespace avatelier
