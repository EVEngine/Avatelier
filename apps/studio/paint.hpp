#pragma once
#include "brush.hpp"
#include "filesystem/FileData.h"
#include "folds.hpp"
#include "graphics/RenderSystem3D.h"
#include "graphics/Texture.h"
#include "image/ImageData.h"
#include "textile.hpp"
#include <chrono>
#include <cstring>
#include <glm/glm.hpp>
#include <glm/gtx/intersect.hpp>
#include <memory>

namespace eve {
struct GarmentPaint {
  static constexpr int N = 1024;
  using Bytes = std::vector<uint8_t>;
  using UV = glm::vec2;
  using XYZ = glm::vec3;
  struct Corner {
    XYZ p, n;
    UV uv;
  };
  static_assert(sizeof(Corner) == 32);
  std::vector<Corner> corners;
  graphics::Graphics *gfx = nullptr;
  graphics::Texture *texture = nullptr, *overlay = nullptr, *wire = nullptr;
  graphics::Mesh *mesh = nullptr;
  std::filesystem::path path;
  Bytes pixels, coverage, mask;
  int panel = 0;
  std::vector<Bytes> past, future;
  int diameter = 42, hardness = 85, opacity = 100, flow = 100, spacing = 15;
  BrushDynamics dynamics;
  WaistFolds folds;
  Textile fabric;
  graphics::Texture *surface = nullptr, *normalMap = nullptr;
  bool setFabric(int mode) {
    if (mode < 0 || mode > 4)
      return false;
    fabric.generate(mode, N);
    const auto &color = fabric.compose(pixels, N);
    if (!gfx->updateTexture(normalMap, N, N, fabric.normal.data()) ||
        !gfx->updateTexture(surface, N, N, color.data()))
      return false;
    return true;
  }
  int rgb = 0xd73343;
  UV last{};
  float remaining = 0;
  bool active = false, dirty = false;
  // Pattern cells are emitted as ABC, ACD (see garment.cpp). Match both
  // position and UV so coincident seam vertices cannot hide a panel edge.
  bool isPanelQuad(size_t i) const {
    if (i + 6 > corners.size())
      return false;
    const auto *q = corners.data() + i;
    if (q[0].uv != q[3].uv || q[2].uv != q[4].uv || q[0].p != q[3].p ||
        q[2].p != q[4].p)
      return false;
    // The two diagonals must intersect inside the UV cell.
    auto side = [](UV a, UV b, UV p) {
      UV e = b - a, d = p - a;
      return e.x * d.y - e.y * d.x;
    };
    UV a = q[0].uv, b = q[1].uv, c = q[2].uv, d = q[5].uv;
    return side(a, c, b) * side(a, c, d) < 0 &&
           side(b, d, a) * side(b, d, c) < 0;
  }
  // Keep UV guides in a separate display texture. Shared edges use max
  // coverage so they stay as faint as edges drawn only once.
  void drawEdge(Bytes &shade, UV a, UV b) const {
    a *= N - 1;
    b *= N - 1;
    float length = glm::length(b - a);
    if (!std::isfinite(length) || length > 2 * N)
      return;
    int steps = std::max(1, int(std::ceil(length * 2)));
    for (int i = 0; i <= steps; i++) {
      UV q = glm::mix(a, b, float(i) / steps);
      if (q.x < 0 || q.y < 0 || q.x >= N || q.y >= N)
        continue;
      for (int y = std::max(0, int(q.y) - 1);
           y <= std::min(N - 1, int(q.y) + 1); ++y)
        for (int x = std::max(0, int(q.x) - 1);
             x <= std::min(N - 1, int(q.x) + 1); ++x) {
          int j = y * N + x;
          if (!mask[j])
            continue;
          float coverage =
              std::clamp(1.3f - glm::length(q - UV(x, y)), 0.f, 1.f);
          shade[4 * j + 3] = std::max(shade[4 * j + 3], uint8_t(48 * coverage));
        }
    }
  }
  bool tipsLoaded = false;
  bool loadTips(const std::filesystem::path &dir) {
    const char *names[] = {"3_rake.png", "3_paint-sketch-rough.png",
                           "3_texture.png", "3_splat.png"};
    try {
      for (size_t i = 0; i < dynamics.tips.size(); i++) {
        std::ifstream in(dir / names[i], std::ios::binary | std::ios::ate);
        auto size = in.tellg();
        if (size <= 0 || size > 4000000)
          return false;
        filesystem::FileData data(names[i], size);
        in.seekg(0);
        if (!in.read((char *)data.getData(), size))
          return false;
        image::ImageData img(&data);
        auto &t = dynamics.tips[i];
        t.w = img.getWidth();
        t.h = img.getHeight();
        if (t.w < 2 || t.h < 2 || t.w > 2048 || t.h > 2048)
          return false;
        t.alpha.resize(t.w * t.h);
        for (int y = 0; y < t.h; y++)
          for (int x = 0; x < t.w; x++) {
            auto c = img.getPixel(x, y);
            t.alpha[y * t.w + x] = c.a * (1 - c.r);
          }
      }
    } catch (const std::exception &) {
      return false;
    }
    return true;
  }
  bool open(graphics::Graphics *g, const std::filesystem::path &root,
            bool test) {
    if (mesh)
      return true;
    std::ifstream in(root / "garment.bin", std::ios::binary);
    char magic[4];
    uint32_t count;
    if (!in.read(magic, 4) || std::memcmp(magic, "UV02", 4) ||
        !in.read((char *)&count, 4) || !count || count % 3 || count > 3000000)
      return false;
    corners.resize(count);
    mask.resize(N * N);
    if (!in.read((char *)corners.data(), sizeof(Corner) * count) ||
        !in.read((char *)mask.data(), mask.size()))
      return false;
    float transform[4];
    if (in.read(magic, 4) && !std::memcmp(magic, "REST", 4) &&
        in.read((char *)transform, sizeof(transform))) {
      folds.center = XYZ(transform[0], transform[1], transform[2]);
      folds.extent = transform[3];
    }
    return upload(g, root, test, nullptr);
  }
  // Pure CPU preparation for a new board. A pending board owns its
  // mask and both images until the render thread creates the textures.
  Bytes pendingOverlay, pendingWire;
  void prepareImages(){
    fabric.generate(0,N);
    pixels.assign(N * N * 4, 255);
    coverage.resize(N * N);
    Bytes shade(N * N * 4);
    for (int i = 0; i < N * N; i++) {
      shade[i * 4] = 29;
      shade[i * 4 + 1] = 39;
      shade[i * 4 + 2] = 49;
      shade[i * 4 + 3] = mask[i] ? 0 : 255;
    }
    pendingOverlay=shade;
    const auto uv=[&](size_t i){return corners[i].uv;};
    for (size_t i = 0; i < corners.size();) {
      if (isPanelQuad(i)) {
        drawEdge(shade, uv(i), uv(i + 1));
        drawEdge(shade, uv(i + 1), uv(i + 2));
        drawEdge(shade, uv(i + 2), uv(i + 5));
        drawEdge(shade, uv(i + 5), uv(i));
        i += 6;
      } else {
        for (int k = 0; k < 3; ++k)
          drawEdge(shade, uv(i + k), uv(i + (k + 1) % 3));
        i += 3;
      }
    }
    pendingWire=std::move(shade);
  }
  bool upload(graphics::Graphics *g,const std::filesystem::path &root,bool test,graphics::Mesh *ready){
    uint32_t count=uint32_t(corners.size());
    std::vector<XYZ> p, n;
    std::vector<UV> uv;
    std::vector<uint32_t> indices;
    if(!ready)for (auto &c : corners) {
      indices.push_back(uint32_t(p.size()));
      p.push_back(c.p);
      n.push_back(c.n);
      uv.push_back(c.uv);
    }
    tipsLoaded = loadTips(root / "brushes");
    gfx = g;
    path = root / (test ? "test-garment.png" : "garment.png");
    if(pendingWire.empty())prepareImages();
    texture = g->newTexture(N, N, pixels.data());
    normalMap = g->newTexture(N, N, fabric.normal.data());
    surface = g->newTexture(N, N, pixels.data());
    if (!normalMap || !surface)
      return false;
    overlay = g->newTexture(N, N, pendingOverlay.data());
    wire = g->newTexture(N, N, pendingWire.data());
    Bytes{}.swap(pendingOverlay);
    Bytes{}.swap(pendingWire);
    if (!texture || !overlay || !wire)
      return false;
    if(ready){mesh=ready;return true;}
    mesh = g->newMeshFromArrays(&p[0].x, &n[0].x, &uv[0].x, count,
                                indices.data(), count);
    return mesh && (folds.extent <= 0 ||
                    folds.update(g, mesh, corners, TrunkMotion(0, 0), 0, true));
  }
  bool writePng(const std::filesystem::path &target, const Bytes &rgba) {
    image::ImageData img(N, N);
    std::memcpy(img.getData(), rgba.data(), rgba.size());
    auto fmt = image::ImageData::FormatHandler::ENCODED_PNG;
    std::unique_ptr<filesystem::FileData> data(
        img.encode(fmt, "garment.png", false));
    if (!data)
      return false;
    std::ofstream out(target, std::ios::binary);
    out.write((char *)data->getData(), data->getSize());
    out.close();
    return bool(out);
  }
  bool exportFabric(float roughness) {
    try {
      auto prefix = path.stem().string();
      Bytes rough(N * N * 4,
                  uint8_t(std::round(std::clamp(roughness, 0.f, 1.f) * 255)));
      for (int i = 3; i < N * N * 4; i += 4)
        rough[i] = 255;
      return writePng(path.parent_path() / (prefix + "-basecolor.png"),
                      fabric.compose(pixels, N)) &&
             writePng(path.parent_path() / (prefix + "-normal.png"),
                      fabric.normal) &&
             writePng(path.parent_path() / (prefix + "-roughness.png"), rough);
    } catch (...) {
      return false;
    }
  }
  bool file(bool save) {
    try {
      if (save)
        return writePng(path, pixels);
      std::ifstream in(path, std::ios::binary | std::ios::ate);
      auto size = in.tellg();
      if (size <= 0 || size > 32000000)
        return false;
      filesystem::FileData data("garment.png", size);
      in.seekg(0);
      if (!in.read((char *)data.getData(), size))
        return false;
      image::ImageData img(&data);
      if (img.getWidth() != N || img.getHeight() != N ||
          img.getSize() != pixels.size())
        return false;
      remember();
      std::memcpy(pixels.data(), img.getData(), pixels.size());
      dirty = true;
      return true;
    } catch (...) {
      return false;
    }
  }
  void remember() {
    if (past.size() == 16)
      past.erase(past.begin());
    past.push_back(pixels);
    future.clear();
  }
  void history(bool redo) {
    auto &from = redo ? future : past, &to = redo ? past : future;
    if (from.empty())
      return;
    to.push_back(std::move(pixels));
    pixels = std::move(from.back());
    from.pop_back();
    dirty = true;
    active = false;
  }
  bool pick(graphics::Camera3D *cam, float x, float y, UV &point) {
    if (x >= 700) {
      point = UV(x - 700, y - 105) / 630.f;
      return point.x >= 0 && point.y >= 0 && point.x < 1 && point.y < 1;
    }
    cam->screenToRay(x, y, 1360, 820);
    XYZ eye(cam->getScreenRayOriginX(), cam->getScreenRayOriginY(),
            cam->getScreenRayOriginZ());
    XYZ dir(cam->getScreenRayDirX(), cam->getScreenRayDirY(),
            cam->getScreenRayDirZ());
    float best = 1e6f;
    for (size_t i = 0; i < corners.size(); i += 3) {
      auto &a = corners[i], &b = corners[i + 1], &c = corners[i + 2];
      UV bary;
      float t;
      if (glm::intersectRayTriangle(eye, dir, a.p, b.p, c.p, bary, t) &&
          t > 0 && t < best) {
        best = t;
        point = a.uv + (b.uv - a.uv) * bary.x + (c.uv - a.uv) * bary.y;
      }
    }
    return best < 1e6f;
  }
  // Accumulate flow per dab, then composite once against the pre-stroke image.
  void dab(UV p, float travel) {
    if (dynamics.fade && travel >= dynamics.fade * 10.f)
      return;
    auto stamp = dynamics.stamp(p, diameter * .5f, travel);
    p = stamp.center;
    float r = stamp.radius, soft = std::max(.5f, r * (1 - hardness * .01f));
    float bound = dynamics.bitmap() ? r * 1.415f : r;
    for (int y = std::max(0, int(p.y - bound));
         y <= std::min(N - 1, int(p.y + bound)); y++)
      for (int x = std::max(0, int(p.x - bound));
           x <= std::min(N - 1, int(p.x + bound)); x++) {
        float edge =
            dynamics.bitmap() && hardness == 100
                ? 1.f
                : std::clamp((r - glm::length(UV(x + .5f, y + .5f) - p)) / soft,
                             0.f, 1.f);
        if (edge <= 0)
          continue;
        int i = y * N + x;
        if (mask[i] != panel)
          continue;
        float amount = dynamics.texture(stamp, x, y, UV(x + .5f, y + .5f) - p);
        if (amount <= 0)
          continue;
        auto &v = coverage[i];
        v = uint8_t(std::round(v + (255 - v) * edge * edge * (3 - 2 * edge) *
                                       flow * .01f * amount));
        float alpha = v * (opacity / 25500.f);
        for (int k = 0; k < 3; k++) {
          int j = i * 4 + k;
          pixels[j] =
              uint8_t(std::round(past.back()[j] * (1 - alpha) +
                                 ((rgb >> (16 - 8 * k)) & 255) * alpha));
        }
        dirty = true;
      }
  }
  void stroke(graphics::Camera3D *cam, int x, int y, bool start) {
    if (start) {
      remember();
      std::fill(coverage.begin(), coverage.end(), 0);
      active = false;
    }
    UV p;
    if (past.empty() || !pick(cam, float(x), float(y), p)) {
      active = false;
      return;
    }
    p *= N;
    float step = std::max(1.f, diameter * spacing * .01f);
    float len = glm::distance(p, last);
    int hit = mask[std::clamp(int(p.y), 0, N - 1) * N +
                   std::clamp(int(p.x), 0, N - 1)];
    if (!hit) {
      active = false;
      return;
    }
    if (hit != panel)
      active = false;
    panel = hit;
    auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
                   .count();
    if (!active || (x < 700 && len > 110)) {
      dynamics.begin(now);
      dab(p, 0);
      remaining = step;
    } else if (len > 0) {
      dynamics.move(p - last, len, now);
      while (remaining <= len) {
        dab(glm::mix(last, p, remaining / len), dynamics.distance + remaining);
        remaining += step;
      }
      dynamics.distance += len;
      remaining -= len;
    }
    last = p;
    active = true;
  }
  void flush() {
    if (dirty && gfx->updateTexture(texture, N, N, pixels.data()) &&
        (!fabric.style ||
         gfx->updateTexture(surface, N, N, fabric.compose(pixels, N).data())))
      dirty = false;
  }
};
} // namespace eve
