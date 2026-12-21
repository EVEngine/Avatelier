#pragma once
#include "fitted.hpp"
#include <array>
#include <glm/gtc/constants.hpp>

namespace eve {
// Tailored panels and trims follow the fitted shirt. The skirt is constructed
// in hip space; a damped angular offset gives the hem a delayed response.
struct Outfit {
  using V = glm::vec3;
  using UV = glm::vec2;
  using I = uint32_t;
  static constexpr float pi = glm::pi<float>();
  enum Color {
    Navy,
    Ivory,
    Red,
    Gold,
    Camel,
    Leather,
    Pine,
    Mint,
    Dark,
    Black
  };
  graphics::Texture *palette = nullptr;
  graphics::Mesh *mesh = nullptr;
  std::vector<V> p, n;
  std::vector<UV> uv;
  std::vector<I> indices;
  int kind = 0;
  float swing = 0, velocity = 0;
  // Reference coordinates for sampling the central front of the moving cloth.
  static constexpr int W = 39, H = 52;
  std::array<I, W * H> anchors{};
  void bind(const FittedCloth &cloth, const StudioPose &pose) {
    std::array<float, W * H> best;
    best.fill(100.f);
    for (I i = 0; i < cloth.nodes.size(); ++i) {
      V r = cloth.nodes[i].rest / pose.height;
      if (r.z < .02f || std::abs(r.x) > .172f)
        continue;
      int a = int(r.x * 125 + 19), b = int((r.y - .976f) * 100);
      for (int j = std::max(0, b - 7); j <= std::min(H - 1, b + 7); j++)
        for (int k = std::max(0, a - 7); k <= std::min(W - 1, a + 7); k++) {
          float dx = r.x - (k - 19) * .008f, dy = r.y - (.976f + .01f * j);
          float score = dx * dx + dy * dy - .0002f * r.z;
          if (score < best[j * W + k]) {
            best[j * W + k] = score;
            anchors[j * W + k] = i;
          }
        }
    }
  }
  template <class F> void patch(int nx, int ny, int color, F surface) {
    const I start = I(p.size());
    for (int j = 0; j <= ny; j++)
      for (int i = 0; i <= nx; i++) {
        float u = float(i) / nx, v = float(j) / ny;
        p.push_back(surface(u, v));
        uv.push_back({(color + .5f) / 10, .5f});
        if (i && j) {
          I a = start + (j - 1) * (nx + 1) + i - 1, b = a + 1, c = b + nx + 1,
            d = c - 1;
          indices.insert(indices.end(), {a, b, c, a, c, d});
        }
      }
  }
  void bead(V center, V size, int color) {
    patch(12, 8, color, [&](float u, float v) {
      float a = 2 * pi * u, b = pi * (v - .5f);
      return center + size * V(std::sin(a) * std::cos(b), std::sin(b),
                               std::cos(a) * std::cos(b));
    });
  }
  void update(graphics::Graphics *gfx, const FittedCloth &cloth,
              const StudioPose &pose, int design, float dt) {
    if (!design) {
      kind = 0;
      return;
    }
    bool changed = kind != design;
    if (changed) {
      bind(cloth, pose);
      swing = velocity = 0;
      kind = design;
    }
    if (!palette) {
      constexpr uint8_t rgb[10][3] = {
          {24, 43, 83},  {247, 233, 202}, {183, 32, 42}, {225, 161, 58},
          {121, 66, 24}, {82, 41, 22},    {13, 88, 81},  {111, 197, 165},
          {12, 53, 51},  {33, 27, 29}};
      uint8_t pixels[40];
      for (int i = 0; i < 40; i++)
        pixels[i] = i % 4 == 3 ? 255 : rgb[i / 4][i % 4];
      palette = gfx->newTexture(10, 1, pixels);
      if (!palette)
        throw std::runtime_error("Outfit palette");
    }
    p.clear();
    uv.clear();
    indices.clear();
    float scale = pose.height;
    TrunkMotion motion(pose.sideBend, pose.forwardBend, scale);
    auto front = [&](float x, float y, float offset) {
      float a = std::clamp(x * 125 + 19, 0.f, W - 1.001f),
            b = std::clamp((y - .976f) * 100, 0.f, H - 1.001f);
      int i = int(a), j = int(b);
      auto sample = [&](int k, int l) {
        I id = anchors[l * W + k];
        auto r = cloth.nodes[id].rest;
        V delta((k - 19) * .008f * scale - r.x,
                (.976f + l * .01f) * scale - r.y, 0);
        return cloth.pos[id] + motion.deform(r + delta) - motion.deform(r);
      };
      V q = glm::mix(glm::mix(sample(i, j), sample(i + 1, j), a - i),
                     glm::mix(sample(i, j + 1), sample(i + 1, j + 1), a - i),
                     b - j);
      return q + V(motion.chest[2]) * offset * scale;
    };
    auto panel = [&](float x, float y, float width, float height, float z,
                     int color) {
      patch(12, 12, color, [&](float u, float v) {
        return front(x + (u - .5f) * width, y + v * height, z);
      });
    };
    auto band = [&](float y, float high, float rx, float rz, int color) {
      patch(96, 6, color, [&](float u, float v) {
        float a = u * pi * 2;
        return motion.deform(
            V(rx * std::sin(a), y + v * high, .021f + rz * std::cos(a)) *
            scale);
      });
    };
    if (design <= 2) {
      bool pleats = design == 1;
      float top = pleats ? 1.048f : 1.034f, len = pleats ? .495f : .514f;
      dt = std::clamp(dt, .001f, .033f);
      velocity += dt * (32 * (pose.forwardBend * .09f - swing) - 7 * velocity);
      swing += dt * velocity;
      auto skirt = [&](float u, float v) {
        float t = 1 - v;
        float a = (u - .5f) * (2 * pi - (pleats ? 0.f : .17f * t * t)) + pi;
        float fold =
            pleats ? .019f *
                         (2 * std::abs(24 * u - std::floor(24 * u) - .5f) - .5f)
                   : .005f * std::cos(10 * a);
        float flare = glm::smoothstep(0.f, .41f, t);
        float extra = (pleats ? .084f : .027f) * t + fold * (.18f + .82f * t);
        float x = (.169f + .046f * flare + extra) * std::sin(a);
        float z = .019f + (.144f + .022f * flare + extra) * std::cos(a) +
                  swing * t * t;
        return motion.deform(
            V(x, top - len * t + .004f * t * std::cos(6 * a), z) * scale);
      };
      patch(192, 26, pleats ? Navy : Camel, skirt);
      if (!pleats) {
        // Dark facing behind the front vent, with slant pockets and piping.
        patch(12, 20, Leather, [&](float u, float v) {
          V q = skirt(.0f, v);
          return V((u - .5f) * .064f * scale, q.y, q.z - .011f * scale);
        });
        for (float sign : {-1.f, 1.f}) {
          patch(4, 24, Leather, [&](float u, float v) {
            float t = .008f * u + .071f - .024f * v;
            V q = skirt(sign > 0 ? t : 1 - t, .64f + .21f * v);
            return q + V(q.x, 0, q.z) * .019f;
          });
          patch(2, 26, Leather, [&](float u, float v) {
            V q = skirt(sign > 0 ? .003f * u : 1 - .003f * u, v);
            return q + V(q.x, 0, q.z) * .01f;
          });
        }
      }
      if (pleats) {
        for (float t : {.035f, .064f})
          patch(192, 1, Ivory, [&](float u, float v) {
            V q = skirt(u, t + .009f * v);
            return q + V(q.x, 0, q.z) * .008f;
          });
      }
      band(top - .025f, .045f, .175f, .151f, pleats ? Navy : Leather);
      bead(motion.deform(V(0, top, .177f) * scale),
           V(.032f, .019f, .006f) * scale, Gold);
      if (!pleats)
        bead(motion.deform(V(0, top, .183f) * scale),
             V(.024f, .012f, .005f) * scale, Leather);
    }
    if (design == 1) {
      auto bib = [&](float u, float v) {
        float x = (.5f - u) * .273f;
        return motion.deform(V(x, 1.27f + .176f * v,
                               -.128f + .018f * v * v - .006f * u * (1 - u)) *
                             scale);
      };
      patch(22, 20, Navy, bib);
      for (float edge : {.05f, .1f}) {
        patch(20, 2, Ivory, [&](float u, float v) {
          return bib(edge + u * (1 - 2 * edge), edge + .018f * v) -
                 V(motion.chest[2]) * .002f;
        });
        for (float side : {edge, 1 - edge})
          patch(2, 18, Ivory, [&](float u, float v) {
            return bib(side + .012f * u, edge + v * (1 - edge)) -
                   V(motion.chest[2]) * .002f;
          });
      }
      for (float sign : {-1.f, 1.f}) {
        auto collar = [&](float u, float v) {
          return front(sign * (.004f + v * .082f + u * (.012f + v * .048f)),
                       1.292f + .151f * v, .012f);
        };
        patch(10, 22, Navy, [&](float u, float v) {
          return collar(sign > 0 ? u : 1 - u, v);
        });
        for (float x : {.62f, .82f})
          patch(2, 24, Ivory, [&](float u, float v) {
            return collar(x + .06f * (sign > 0 ? u : 1 - u), v) +
                   V(motion.chest[2]) * .002f;
          });
        patch(5, 14, Red, [&](float u, float v) {
          float t = 1 - v;
          return front(sign * (.012f + .025f * t) + (u - .5f) * .028f,
                       1.303f - t * .105f + .014f * std::abs(u - .5f), .024f);
        });
        bead(front(sign * .029f, 1.304f, .028f), V(.036f, .024f, .016f) * scale,
             Red);
      }
      bead(front(0, 1.304f, .042f), V(.017f, .018f, .013f) * scale, Gold);
    } else if (design == 2) {
      panel(.034f, 1.065f, .006f, .197f, .011f, Leather);
      for (float sign : {-1.f, 1.f}) {
        patch(12, 26, Leather, [&](float u, float v) {
          float w = (.007f + .066f * v) * (v > .74f && v < .82f ? .61f : 1.f);
          return front(sign * (v * .064f + w * (sign > 0 ? u : 1 - u)),
                       1.215f + .223f * v, .016f + .007f * std::sin(pi * u));
        });
        for (int j = 0; j < 3; j++)
          bead(front(sign * .056f, 1.104f + .059f * j, .017f),
               V(.011f, .011f, .006f) * scale, Gold);
        panel(sign * .095f, 1.263f, .062f, .019f, .012f, Leather);
      }
    } else {
      // Rolled hood rim and a gathered sack on the back.
      patch(96, 20, Pine, [&](float u, float v) {
        float a = u * 2 * pi, b = v * 2 * pi;
        float front = std::max(0.f, std::cos(a));
        float fold = .003f * std::cos(5 * a + 2 * b);
        return motion.deform(
            scale * V((.111f + .02f * std::cos(b) + fold) * std::sin(a),
                      1.498f + .025f * std::pow(std::sin(a), 4.f) +
                          .023f * std::sin(b) - .069f * front * front * front,
                      (.121f + .018f * std::cos(b) + fold) * std::cos(a)));
      });
      auto hood = [&](float u, float v) {
        float a = 2 * pi * u;
        float width = .151f * std::sqrt(v) * (.94f + .18f * std::sin(pi * v));
        float crease = .006f * std::cos(7 * a + 5 * v) * std::sin(pi * v);
        return motion.deform(
            scale *
            V(width * std::sin(a), 1.192f + .297f * v + .02f * v * std::cos(a),
              -.149f + .025f * v + .041f * std::sqrt(v) * std::cos(a) + crease -
                  .034f * std::max(0.f, std::cos(a)) * std::sin(pi * v)));
      };
      patch(72, 34, Pine, hood);
      patch(72, 4, Dark, [&](float u, float v) {
        auto q = hood(u, 1 - .13f * v);
        return q + V(motion.chest[2]) * .008f;
      });
      patch(3, 22, Dark, [&](float u, float v) {
        return hood(.497f + .006f * (1 - u), .04f + .94f * v) -
               V(motion.chest[2]) * .002f;
      });
      patch(28, 18, Pine, [&](float u, float v) {
        return front((u - .5f) * (.254f - .087f * v), 1.018f + .144f * v,
                     .014f + .016f * std::sin(pi * v) * std::sin(pi * u));
      });
      for (float sign : {-1.f, 1.f}) {
        patch(3, 16, Mint, [&](float u, float v) {
          return front(sign * (.127f - .0435f * v) + .009f * (u - .5f),
                       1.018f + .144f * v, .018f);
        });
        patch(3, 22, Ivory, [&](float u, float v) {
          return front(sign * (.036f + .008f * std::sin(5 * v)) +
                           .006f * (u - .5f),
                       1.27f + .168f * v, .023f);
        });
        bead(front(sign * .036f, 1.27f, .023f), V(.005f, .014f, .005f) * scale,
             Gold);
      }
      band(.948f, .042f, .186f, .164f, Dark);
    }
    n.assign(p.size(), V(0));
    for (size_t i = 0; i < indices.size(); i += 3) {
      I a = indices[i], b = indices[i + 1], c = indices[i + 2];
      V q = glm::cross(p[b] - p[a], p[c] - p[a]);
      for (I id : {a, b, c})
        n[id] += q;
    }
    for (auto &q : n)
      q = glm::length(q) > 1e-10f ? glm::normalize(q) : V(0, 0, 1);
    if (changed) {
      if (mesh && gfx->releaseMesh(mesh))
        delete mesh;
      mesh = gfx->newMeshFromArrays(&p[0].x, &n[0].x, &uv[0].x, int(p.size()),
                                    indices.data(), int(indices.size()));
      if (!mesh)
        throw std::runtime_error("Outfit upload");
    } else if (!gfx->updateMeshVertices(mesh, &p[0].x, &n[0].x, &uv[0].x,
                                        int(p.size()), nullptr, 0))
      throw std::runtime_error("Outfit update");
  }
};
} // namespace eve
