#pragma once
#include "brush.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

namespace eve {
// Periodic height fields in atlas texels. Derive tangent normals from the
// same yarn geometry used for occlusion, independently of the paint layer.
struct Textile {
  using Bytes = std::vector<uint8_t>;
  static constexpr int tile = 240;
  int style = 0;
  Bytes yarn, normal, color;
  static float ridge(float t) {
    float x = 2.f * std::abs(t - std::floor(t) - .5f);
    return std::sqrt(std::max(0.f, 1 - x * x));
  }
  static float height(int mode, int x, int y) {
    constexpr float tau = 6.2831853f;
    switch (mode) {
    case 1: {
      // Two arcing strands form each V of a stockinette stitch.
      float u = (x + .5f) / 16.f, v = (y + .5f) / 12.f;
      float side = std::abs(u - std::floor(u) - .5f) * 2;
      float loop = v + .68f * side + .06f * std::sin(tau * v);
      return ridge(loop) * (.42f + .58f * ridge(side)) +
             .045f * std::sin(tau * (loop * 3 + side));
    }
    case 2: {
      bool warp = ((x / 3 + y / 3) & 1) == 0;
      float a = ridge((x + .5f) / 3), b = ridge((y + .5f) / 3);
      return warp ? a * (.55f + .45f * b) : b * (.55f + .45f * a);
    }
    case 3: {
      float diagonal = ridge((x + y + .5f) / 8);
      return diagonal * (.55f + .45f * ridge((x + .5f) / 4));
    }
    case 4:
      return std::pow(ridge((x + .5f) / 10), 2.5f);
    default:
      return 0;
    }
  }
  void generate(int mode, int size) {
    style = mode;
    normal.resize(size * size * 4);
    yarn.resize(tile * tile * 3);
    color.resize(size * size * 4);
    const glm::vec3 base[] = {{255, 255, 255},
                              {210, 168, 124},
                              {157, 191, 216},
                              {75, 112, 164},
                              {161, 101, 78}};
    const float contrast[] = {0, .54f, .37f, .55f, .38f};
    const float depth[] = {0, 2.6f, .95f, 1.65f, 1.8f};
    std::vector<float> h(tile * tile);
    Bytes normals(tile * tile * 4);
    for (int y = 0; y < tile; y++)
      for (int x = 0; x < tile; x++)
        h[y * tile + x] = height(mode, x, y);
    auto at = [&](int x, int y) {
      return h[((y + tile) % tile) * tile + (x + tile) % tile];
    };
    for (int y = 0; y < tile; y++)
      for (int x = 0; x < tile; x++) {
        int i = y * tile + x;
        float dx = at(x + 1, y) - at(x - 1, y),
              dy = at(x, y + 1) - at(x, y - 1);
        auto n =
            glm::normalize(glm::vec3(-dx * depth[mode], -dy * depth[mode], 1));
        float grain = BrushDynamics::noise(x, y) - .5f;
        float shade =
            1 - contrast[mode] * (1 - h[i]) + (mode ? grain * .09f : 0);
        for (int k = 0; k < 3; k++) {
          float thread = mode == 3 && (x + y) % 8 < 2 ? 52.f : 0.f;
          yarn[i * 3 + k] =
              uint8_t(std::clamp(base[mode][k] * shade + thread, 0.f, 255.f));
          normals[i * 4 + k] = uint8_t(128 + 127 * n[k]);
        }
        normals[i * 4 + 3] = 255;
      }
    for (int y = 0; y < size; y++)
      for (int x = 0; x < size; x++)
        std::copy_n(&normals[((y % tile) * tile + x % tile) * 4], 4,
                    &normal[(y * size + x) * 4]);
  }
  const Bytes &compose(const Bytes &ink, int size) {
    if (!style)
      return ink;
    for (int y = 0; y < size; y++)
      for (int x = 0; x < size; x++) {
        int i = (y * size + x) * 4, j = ((y % tile) * tile + x % tile) * 3;
        for (int k = 0; k < 3; k++)
          color[i + k] = (ink[i + k] * yarn[j + k] + 127) / 255;
        color[i + 3] = ink[i + 3];
      }
    return color;
  }
};
} // namespace eve
