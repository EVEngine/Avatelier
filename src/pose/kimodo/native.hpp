#pragma once
#include <filesystem>
#include <memory>
#include <string>
#include <vector>
#include <vulkan/vulkan.h>
namespace km
{
struct Device
{
    VkPhysicalDevice physical;
    VkDevice logical;
    VkQueue queue;
    unsigned family;
    // Zero for logical devices without enabled KHR 16x16x16 F16/F32 matrices.
    unsigned matrixSubgroup = 0;
};
struct Joint
{
    float p[3], rot[9];
};
struct Motion
{
    std::vector<Joint> joints; // frame-major SOMA 30 at 30 Hz
    void save(const std::filesystem::path &stem) const;
};
// The caller owns the device and serializes use of its queue. Destroy before Graphics.
class Session
{
    struct Impl;
    std::unique_ptr<Impl> impl;

  public:
    Session(Device, const std::filesystem::path &folder, const std::filesystem::path &text);
    ~Session();
    Motion sample(const std::string &prompt, int frames, int steps, unsigned seed);
    Motion sample(const std::string &prompt, int frames, int steps, const std::vector<float> &noise);
    size_t residentBytes() const;
};
} // namespace km
