#pragma once
#include <cstdint>
#include <memory>
#include <vector>
#include <vulkan/vulkan_core.h>

namespace avatelier
{
struct SurfaceMesh
{
    std::vector<float> xyz, normals;
    std::vector<uint32_t> indices;
};
struct RenderDevice
{
    VkPhysicalDevice gpu;
    VkDevice device;
    VkQueue queue;
    uint32_t family;
    bool highQuality = false;
    bool shirt = false, audit = false, walk = false;
};
class LiveCloth
{
    struct Impl;

  public:
    SurfaceMesh figure, dress;
    LiveCloth(const char *weights, const char *pattern, const RenderDevice *render = nullptr);
    void finish();
    VkBuffer vertexBuffer() const;
    VkBuffer bodyBuffer() const;
    bool elastic = true;
    float lastSkinMm = 0, travel=0;
    ~LiveCloth();
    void step(int action, int frame, bool reset);

  private:
    std::unique_ptr<Impl> impl;
};
} // namespace avatelier
