#pragma once
#include "solver.hpp"
#include <array>
#include <filesystem>

namespace avatelier {
struct StudioDrape {
    using V=std::array<float,3>;
    using UV=std::array<float,2>;
    struct Impl;
    std::vector<UV> uv;
    std::vector<uint32_t> indices, sources;
    std::vector<V> body,normals;
    std::vector<uint8_t> panel;
    SurfaceMesh surface;
    int frame=0;
    std::unique_ptr<Impl> impl;
    // CPU preparation has no access to the render device or its queue.
    StudioDrape(const std::filesystem::path& assets,int style,float shoulder,
                const std::vector<V>& rest,const std::vector<uint32_t>& faces);
    // A worker owns the descriptor/command pools until publication.
    // Only the render thread submits commands to the shared graphics queue.
    void compile(RenderDevice device);
    void activate();
    bool ready()const;
    StudioDrape(RenderDevice device,const std::filesystem::path& assets,int style,float shoulder,
                const std::vector<V>& rest,const std::vector<uint32_t>& faces);
    ~StudioDrape();
    VkBuffer buffer()const;
    void step();
    void read(std::vector<V>& positions);
};
}
