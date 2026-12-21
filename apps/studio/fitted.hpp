#pragma once
#include "pose.hpp"
#include <fstream>
#include <glm/gtx/intersect.hpp>
#include <vector>

namespace eve {
// A fitted garment has a persistent correspondence to the skin. Integrate
// normal displacement in that moving frame; tangential motion is skinned.
struct FittedCloth {
  using V = glm::vec3;
  using UV = glm::vec2;
  using I = uint32_t;
  struct Particle {
    I source;
    V rest, normal;
    float gap = 0, velocity = 0, compression = 0;
  };
  struct Link {
    I a, b;
    float length;
  };
  std::vector<Particle> nodes;
  std::vector<Link> links;
  std::vector<I> faces, renderFaces, duplicates;
  std::vector<V> renderPos, renderNorm;
  void syncRender() {
    renderPos = pos;
    renderNorm = norm;
    for (I i : duplicates) {
      renderPos.push_back(pos[i]);
      renderNorm.push_back(norm[i]);
    }
  }
  bool pick(graphics::Camera3D *cam, float x, float y, UV &result) const {
    cam->screenToRay(x, y, 1360, 820);
    V eye(cam->getScreenRayOriginX(), cam->getScreenRayOriginY(),
          cam->getScreenRayOriginZ());
    V dir(cam->getScreenRayDirX(), cam->getScreenRayDirY(),
          cam->getScreenRayDirZ());
    float best = 100;
    for (size_t i = 0; i < renderFaces.size(); i += 3) {
      I a = renderFaces[i], b = renderFaces[i + 1], c = renderFaces[i + 2];
      UV bary;
      float t;
      if (glm::intersectRayTriangle(eye, dir, renderPos[a], renderPos[b],
                                    renderPos[c], bary, t) &&
          t > 0 && t < best) {
        best = t;
        result = uv[a] + bary.x * (uv[b] - uv[a]) + bary.y * (uv[c] - uv[a]);
      }
    }
    return best < 100;
  }
  std::vector<V> skin, out, pos, norm;
  std::vector<UV> uv;
  std::vector<float> weight, target;
  graphics::Mesh *mesh = nullptr;
  float ease = .012f;
  static V point(const std::array<float, 3> &p) { return {p[0], p[1], p[2]}; }
  template <class Model, class Geometry>
  void bind(graphics::Graphics *gfx, const Model &model, const Geometry &body,
            int looseness) {
    nodes.clear();
    faces.clear();
    links.clear();
    uv.clear();
    ease = .010f + .00014f * looseness;
    std::vector<I> ids(model.body.p.size(), UINT32_MAX);
    for (I i = 0; i < ids.size(); i++) {
      auto p = point(model.body.p[i]);
      float x = std::abs(p.x), y = p.y, z = p.z;
      float neck = 1.487f - .052f * std::exp(-p.x * p.x / .006f) *
                                glm::smoothstep(-.035f, .085f, z);
      float along =
          (x - .350f) * .60f + (1.208f - y) * .72f + (z - .031f) * .34f;
      if (y < .951f || y > neck || (x > .29f && along > .143f))
        continue;
      ids[i] = I(nodes.size());
      nodes.push_back({i, point(body.p[i]), point(body.n[i]), ease});
      // Project the front and back panels in the neutral pose. Sleeve
      // extensions sample the outer margin of the original two-panel atlas.
      float front = z > .016f ? 1.f : 0.f;
      float u =
          std::copysign(x < .18f ? x * .93f : .1674f + (x - .18f) * .22f, p.x);
      uv.push_back({.25f + front * .5f + u, .742f - (y - .95f) * .9f});
    }
    const auto &f = model.body.f;
    for (size_t j = 0; j < f.size(); j += 3) {
      I a = ids[f[j]], b = ids[f[j + 1]], c = ids[f[j + 2]];
      if (a == UINT32_MAX || b == UINT32_MAX || c == UINT32_MAX)
        continue;
      faces.insert(faces.end(), {a, b, c});
      for (int k = 0; k < 3; k++) {
        I x = ids[f[j + k]], y = ids[f[j + (k + 1) % 3]];
        if (x < y)
          links.push_back(
              {x, y,
               std::max(.00005f, glm::distance(nodes[x].rest, nodes[y].rest))});
      }
    }
    size_t n = nodes.size();
    skin.resize(n);
    out.resize(n);
    pos.resize(n);
    norm.resize(n);
    target.resize(n);
    weight.resize(n);
    for (size_t i = 0; i < n; i++) {
      pos[i] = nodes[i].rest;
      norm[i] = nodes[i].normal;
    }
    // Split only the render vertices where the atlas changes panels.
    // Simulation particles stay welded across the seam.
    renderFaces = faces;
    duplicates.clear();
    for (size_t j = 0; j < faces.size(); j += 3) {
      int front = 0;
      for (int k = 0; k < 3; k++)
        front += uv[faces[j + k]].x > .5f;
      for (int k = 0; k < 3; k++) {
        I i = faces[j + k];
        UV st = uv[i];
        if ((st.x > .5f) == (front >= 2))
          continue;
        st.x += front >= 2 ? .5f : -.5f;
        renderFaces[j + k] = I(uv.size());
        uv.push_back(st);
        duplicates.push_back(i);
      }
    }
    syncRender();
    if (mesh && gfx->releaseMesh(mesh))
      delete mesh;
    mesh = gfx->newMeshFromArrays(&renderPos[0].x, &renderNorm[0].x, &uv[0].x,
                                  int(uv.size()), renderFaces.data(),
                                  int(renderFaces.size()));
    if (!mesh)
      throw std::runtime_error("Cannot create fitted shirt");
  }
  // At high arm elevations the shoulder and upper arm become neighbours
  // in world space even though they are far apart in the rest topology.
  // Build a superior contact envelope from posed skin samples in shoulder
  // coordinates. Project only the outer shoulder, never the armpit.
  void shoulderContact(const StudioPose &pose) {
    constexpr int W = 128, H = 80;
    constexpr float pitch = .004f;
    std::array<float, W * H> roof{};
    TrunkMotion trunk(pose.sideBend, pose.forwardBend, pose.height);
    auto inverse = glm::inverse(trunk.chest);
    auto local = [&](V p) {
      return V(inverse * glm::vec4(p, 1)) / pose.height;
    };
    auto cell = [](V p) {
      return glm::ivec2(int(std::abs(p.x) / pitch), int(p.z / pitch) + H / 2);
    };
    for (auto p : skin) {
      V q = local(p);
      if (q.y < 1.34f || q.y > 1.65f)
        continue;
      auto index = cell(q);
      int x = index.x, y = index.y;
      if (x >= W || y < 0 || y >= H)
        continue;
      roof[y * W + x] = std::max(roof[y * W + x], q.y);
    }
    for (size_t i = 0; i < nodes.size(); i++) {
      V r = nodes[i].rest / pose.height;
      if (r.y < 1.385f || std::abs(r.x) < .085f || std::abs(r.x) > .31f)
        continue;
      V q = local(pos[i]);
      auto index = cell(q);
      int x = index.x, y = index.y;
      if (x < 3 || x >= W - 3 || y < 3 || y >= H - 3)
        continue;
      float floor = 0;
      for (int dz = -3; dz <= 3; dz++)
        for (int dx = -3; dx <= 3; dx++)
          floor = std::max(floor, roof[(y + dz) * W + x + dx] -
                                      .00085f * float(dx * dx + dz * dz));
      float weight = glm::smoothstep(1.385f, 1.418f, r.y) *
                     glm::smoothstep(.085f, .135f, std::abs(r.x));
      if (floor + .006f > q.y) {
        float correction = weight * (floor + .006f - q.y);
        pos[i] += V(trunk.chest[1]) * pose.height * correction;
      }
    }
  }
  void step(graphics::Graphics *gfx, const StudioPose &pose, int fabric,
            float dt,const avatelier::BodySurface& surface) {
    size_t n = nodes.size();
    std::fill(weight.begin(), weight.end(), 0.f);
    for (size_t i = 0; i < n; i++) {
      auto &p = nodes[i];
      auto sample=surface.sample(pose,p.source,p.rest,p.normal);
      skin[i]=sample.position;
      out[i]=sample.normal;
      p.compression = 0;
    }
    // Neighbour lengths drive buckling, independently of the animation name.
    for (auto e : links) {
      float strain = std::clamp(
          1 - glm::distance(skin[e.a], skin[e.b]) / e.length, -.5f, .5f);
      for (I i : {e.a, e.b}) {
        nodes[i].compression += strain;
        weight[i]++;
      }
    }
    const float period[] = {.071f, .092f, .054f, .083f, .078f};
    float wavelength = period[fabric];
    for (size_t i = 0; i < n; i++) {
      auto &p = nodes[i];
      V r = p.rest / pose.height;
      float arm = glm::smoothstep(.16f, .23f, std::abs(r.x));
      float sleeve =
          (std::abs(r.x) - .35f) * .65f + (1.208f - r.y) * .76f + .18f * r.z;
      float axis =
          glm::mix(r.y + .016f * std::sin(20 * r.x + 9 * r.z), sleeve, arm);
      float slack =
          std::clamp(p.compression / std::max(1.f, weight[i]), -.25f, .25f);
      float phase = 6.2831853f * axis / wavelength;
      float fold = std::sqrt(std::max(0.f, slack - .003f)) * wavelength * .47f;
      target[i] =
          ease + std::min(0.f, slack) * .017f + fold * (.47f + std::sin(phase));
    }
    dt = std::clamp(dt, 1.f / 240, 1.f / 30);
    for (int iter = 0; iter < 3; iter++) {
      float h = dt / 3;
      for (size_t i = 0; i < n; i++) {
        auto &p = nodes[i];
        p.velocity += h * ((target[i] - p.gap) * 1300.f - 29 * p.velocity -
                           2.1f * out[i].y);
        p.gap += h * p.velocity;
      }
      for (auto e : links) {
        auto &a = nodes[e.a], &b = nodes[e.b];
        float delta = (b.gap - a.gap) * .055f;
        a.gap += delta;
        b.gap -= delta;
      }
      for (size_t i = 0; i < n; i++) {
        auto &p = nodes[i];
        // Unilateral nonpenetration against the corresponding moving skin
        // plane.
        float limit = skin[i].y < .99f * pose.height ? .011f : .006f;
        if (p.gap < limit) {
          p.gap = limit;
          p.velocity = std::max(0.f, p.velocity);
        }
        pos[i] = skin[i] + out[i] * p.gap;
      }
    }
    shoulderContact(pose);
    std::fill(norm.begin(), norm.end(), V(0));
    for (size_t j = 0; j < faces.size(); j += 3) {
      I a = faces[j], b = faces[j + 1], c = faces[j + 2];
      V normal = glm::cross(pos[b] - pos[a], pos[c] - pos[a]);
      for (I i : {a, b, c})
        norm[i] += normal;
    }
    for (size_t i = 0; i < n; i++)
      norm[i] =
          glm::length(norm[i]) > 1e-10f ? glm::normalize(norm[i]) : out[i];
    syncRender();
    if (!gfx->updateMeshVertices(mesh, &renderPos[0].x, &renderNorm[0].x,
                                 &uv[0].x, int(uv.size()), nullptr, 0))
      throw std::runtime_error("Cloth update failed");
  }
  template <class Model>
  void dump(const std::filesystem::path &path, const Model &m,
            const StudioPose &pose, const std::vector<V> &body,const avatelier::BodySurface& surface,
            const std::vector<V> *extra = nullptr,
            const std::vector<I> *extraFaces = nullptr) {
    std::ofstream file(path, std::ios::binary);
    auto write = [&](const auto &v) {
      I size = I(v.size());
      file.write((char *)&size, 4);
      file.write((char *)v.data(), size * sizeof(v[0]));
    };
    auto posed = body;
    for (size_t i = 0; i < body.size(); i++)
      posed[i] = surface.sample(pose,i,body[i],V(0)).position;
    write(posed);
    write(m.body.f);
    if (extra && extraFaces) {
      auto all = pos;
      auto tris = faces;
      all.insert(all.end(), extra->begin(), extra->end());
      for (auto i : *extraFaces)
        tris.push_back(I(pos.size()) + i);
      write(all);
      write(tris);
    } else {
      write(pos);
      write(faces);
    }
  }
};
} // namespace eve
