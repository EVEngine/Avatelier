#pragma once
#include <array>
#include <glm/gtc/matrix_transform.hpp>
#include <map>
#include <vector>

namespace eve {
// Two rotations about the lumbar and lower thoracic joints, in metres.
// Both the character palette and garment use these same transforms.
struct TrunkMotion {
  using V = glm::vec3;
  using M = glm::mat4;
  M abdomen, chest;
  TrunkMotion(float side, float forward, float scale = 1.f) {
    auto joint = [&](float y) {
      V p(0, y * scale, 0);
      M m = glm::translate(M(1), p);
      m = glm::rotate(m, side * .5f, V(0, 0, 1));
      m = glm::rotate(m, forward * .5f, V(1, 0, 0));
      return glm::translate(m, -p);
    };
    abdomen = joint(1.04f);
    chest = abdomen * joint(1.17f);
  }
  V deform(V p) const {
    float a = glm::smoothstep(.95f, 1.13f, p.y),
          b = glm::smoothstep(1.09f, 1.25f, p.y);
    auto q = glm::vec4(p, 1);
    return glm::mix(p, glm::mix(V(abdomen * q), V(chest * q), b), a);
  }
};

struct WaistFolds {
  using V = glm::vec3;
  V center{};
  float extent = 0;
  std::vector<V> rest, pos, norm, sums;
  std::vector<glm::vec2> uv;
  std::vector<size_t> weld;
  template <class Corners> void init(const Corners &corners) {
    std::map<std::array<float, 3>, size_t> ids;
    for (const auto &c : corners) {
      rest.push_back(c.p);
      uv.push_back(c.uv);
      weld.push_back(ids.emplace(std::array{c.p.x, c.p.y, c.p.z}, ids.size())
                         .first->second);
    }
    pos.resize(rest.size());
    norm.resize(rest.size());
    sums.resize(ids.size());
  }
  template <class Corners>
  bool update(graphics::Graphics *gfx, graphics::Mesh *mesh, Corners &corners,
              const TrunkMotion &motion, int style, bool neutral) {
    if (extent <= 0)
      return false;
    if (rest.empty())
      init(corners);
    const float wavelength[] = {.092f, .126f, .081f, .112f, .102f};
    const float response[] = {.82f, .65f, .93f, .78f, .75f};
    const float period = wavelength[style];
    for (size_t i = 0; i < rest.size(); i++) {
      V p = rest[i] * extent + center;
      V q = motion.deform(p);
      // Gauge vertical shortening around each point. Tension gives zero slack.
      V dy(0, .022f, 0);
      float strain =
          glm::distance(motion.deform(p + dy), motion.deform(p - dy)) / .044f -
          1;
      float slack = std::clamp(-strain - .012f, 0.f, .48f);
      V radial(p.x, 0, p.z);
      if (slack > 0 && glm::length(radial) > .01f) {
        float phase =
            6.2831853f * ((p.y - 1) / period +
                          .12f * std::sin(22 * p.x + 13 * p.z) + .55f * p.z);
        // Arc-length excess of a sinusoid is approximately (pi*A/lambda)^2.
        float amplitude =
            response[style] * period * std::sqrt(slack) / 3.14159265f;
        V out = glm::normalize(radial);
        out = glm::normalize(motion.deform(p + .005f * out) - q);
        q += out * amplitude *
             (.44f + .74f * std::sin(phase) + .13f * std::sin(phase * 2));
      }
      pos[i] = neutral ? rest[i] : (q - center) / extent;
    }
    std::fill(sums.begin(), sums.end(), V(0));
    for (size_t i = 0; i < pos.size(); i += 3) {
      V n = glm::cross(pos[i + 1] - pos[i], pos[i + 2] - pos[i]);
      for (size_t j = i; j < i + 3; j++)
        sums[weld[j]] += n;
    }
    for (size_t i = 0; i < pos.size(); i++) {
      V n = sums[weld[i]];
      norm[i] = glm::length(n) < 1e-9f ? corners[i].n : glm::normalize(n);
    }
    if (!gfx->updateMeshVertices(mesh, &pos[0].x, &norm[0].x, &uv[0].x,
                                 int(pos.size()), nullptr, 0))
      return false;
    for (size_t i = 0; i < pos.size(); i++)
      corners[i].p = pos[i];
    return true;
  }
};
} // namespace eve
