#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

namespace eve {
struct BitmapTip {
  int w = 0, h = 0;
  std::vector<float> alpha;
  float sample(float u, float v) const {
    float scale = .5f * std::max(w, h);
    float x = u * scale + (w - 1) * .5f, y = v * scale + (h - 1) * .5f;
    if (x < 0 || y < 0 || x >= w - 1 || y >= h - 1)
      return 0;
    int ix = int(x), iy = int(y), i = iy * w + ix;
    float a = glm::mix(alpha[i], alpha[i + 1], x - ix);
    float b = glm::mix(alpha[i + w], alpha[i + w + 1], x - ix);
    return glm::mix(a, b, y - iy);
  }
};
struct BrushDynamics {
  std::array<BitmapTip, 4> tips;
  bool bitmap() const { return tip >= 7 && tip < 11; }
  int tip = 0, speed = 0, fade = 0, scatter = 0, jitter = 0, rotation = 0;
  float distance = 0, angle = 0, velocity = 0;
  uint32_t seed = 0;
  uint64_t ticks = 0;
  static float noise(uint32_t x, uint32_t y) {
    uint32_t h = x * 0x9e3779b9u + y * 0x85ebca6bu;
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    h ^= h >> 16;
    return (h >> 8) / 16777216.f;
  }
  void begin(uint64_t now) {
    distance = angle = velocity = 0;
    ticks = now;
  }
  void move(glm::vec2 delta, float len, uint64_t now) {
    if (len > 0) {
      angle = std::atan2(delta.y, delta.x);
      float rate = len / std::max(1.f, float(now - ticks));
      velocity += .45f * (std::min(rate / 1.8f, 1.f) - velocity);
    }
    ticks = now;
  }
  struct Stamp {
    glm::vec2 center;
    float radius, c, s;
    uint32_t id;
  };
  Stamp stamp(glm::vec2 p, float radius, float travel) {
    ++seed;
    float a = angle + rotation * .0314159265f * (2 * noise(seed, 1) - 1);
    float k = 1 - speed * .0085f * velocity;
    if (fade)
      k *= std::max(.04f, 1 - travel / (fade * 10.f));
    k *= 1 - jitter * .009f * noise(seed, 2);
    float theta = noise(seed, 3) * 6.2831853f;
    p += glm::vec2(std::cos(theta), std::sin(theta)) *
         (radius * scatter * .02f * std::sqrt(noise(seed, 4)));
    return {p, std::max(.5f, radius * k), std::cos(a), std::sin(a), seed};
  }
  float texture(const Stamp &d, int x, int y, glm::vec2 offset) const {
    float u = (offset.x * d.c + offset.y * d.s) / d.radius;
    float v = (offset.y * d.c - offset.x * d.s) / d.radius;
    if (bitmap())
      return tips[tip - 7].sample(u, v);
    switch (tip) {
    case 1: { // Chalk: grain anchored to the paper, even on a second pass.
      float grain = noise(x, y);
      return grain < .24f ? 0.f : grain * .55f;
    }
    case 2: { // Dry bristle bundles aligned with the stroke.
      float hair = noise(uint32_t((v + 1) * d.radius * .75f), 97);
      return hair < .38f ? 0.f : hair * std::max(0.f, 1 - 2 * std::abs(u));
    }
    case 3:
      return noise(x + d.id * 139u, y) < .045f ? 1.f : 0.f;
    case 4: { // Interlaced warp and weft.
      bool warp = ((x / 5 + y / 5) & 1) == 0;
      int thread = (warp ? x : y) % 5;
      return thread == 0 ? 0.f : thread == 1 ? .16f : .75f;
    }
    case 5:
      return std::clamp(
          (.18f - std::hypot(std::max(0.f, std::abs(u) - .58f), v)) * d.radius,
          0.f, 1.f);
    case 6:
      return noise(x / 4, y / 4) > .48f ? noise(x, y) * .7f : 0.f;
    default:
      return 1.f;
    }
  }
};
} // namespace eve
