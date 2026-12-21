#pragma once
#include "avatelier/body/body_physics.hpp"
namespace eve
{
// GPU resource management only. All surface consumers read the same publication.
struct StudioContact : avatelier::BodyPhysics
{
    using UV = std::array<float, 2>;
    std::vector<UV> tex, uv;
    template <class G, class Model>
    void bind(const G &g, const Model &m, const std::vector<UV> &texture, const std::vector<unsigned> &shell,
              const StudioPose &pose)
    {
        tex = texture;
        BodyPhysics::bind(g, m, shell, pose);
    }
    // Keep a dynamic stream across rig and wardrobe rebuilds. An initial
    // triangle avoids the static full-mesh upload and its conversion to dynamic.
    void prepare(graphics::Graphics *gfx, graphics::Mesh *&mesh)
    {
        positions.resize(source.size());
        shading.resize(source.size());
        uv = tex;
        if (!mesh)
        {
            const unsigned tri[] = {0, 1, 2};
            mesh = gfx->newMeshFromArrays(source.front().data(), normals.front().data(), tex.front().data(), 3, tri, 3);
        }
        if (!mesh || !gfx->updateMeshVertices(mesh, source.front().data(), normals.front().data(), tex.front().data(),
                                              int(source.size()), indices.data(), int(indices.size())))
            throw std::runtime_error("Cannot prepare skin contact stream");
    }

    void upload(graphics::Graphics *gfx, graphics::Mesh *mesh)
    {
        if (!deformed)
            return;
        if (!gfx->updateMeshVertices(mesh, positions.front().data(), shading.front().data(), uv.front().data(),
                                     int(positions.size()), nullptr, 0))
            throw std::runtime_error("Cannot update contact mesh");
    }
};
} // namespace eve
