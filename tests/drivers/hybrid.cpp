#include "avatelier/body/hybrid_skin.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numbers>
#include <stdexcept>
using namespace avatelier;
namespace {
void check(bool ok) {
  if (!ok)
    throw std::runtime_error("hybrid verification failed");
}
void verify() {
  BodyRecipe recipe{};
  recipe.scapula_joints=true;
  auto bind = build_character(recipe);
  std::vector<float> mask(bind.positions.size());
  for (double angle : {0., 76., 150.}) {
    auto pal = shoulder_palette(
        bind.skeleton, shoulder_pose(bind.skeleton, Side::left, angle),
        shoulder_pose(bind.skeleton, Side::right, angle));
    const auto native = pose_shoulders(bind, angle, angle);
    std::fill(mask.begin(), mask.end(), 0.f);
    auto a = hybrid_skin(bind, pal, mask);
    std::fill(mask.begin(), mask.end(), 1.f);
    auto b = hybrid_skin(bind, pal, mask);
    for (size_t i = 0; i < mask.size(); i++)
      mask[i] = float(i % 5) / 4;
    for (size_t i = 0; i < pal.size(); i += 2)
      for (auto &q : pal[i].rotation)
        q = -q;
    auto m = hybrid_skin(bind, pal, mask);
    for (size_t i = 0; i < mask.size(); i++)
      for (int j = 0; j < 3; j++) {
        check(std::abs(a.positions[i][j] - native.positions[i][j]) < 1e-6);
        check(std::abs(m.positions[i][j] - std::lerp(a.positions[i][j],
                                                     b.positions[i][j],
                                                     mask[i])) < 1e-6);
      }
  }
}
template <class T> void save(std::ofstream &out, const std::vector<T> &v) {
  out.write(reinterpret_cast<const char *>(v.data()),
            std::streamsize(v.size() * sizeof(T)));
}
template <class T> T read(std::ifstream &in) {
  T t{};
  in.read(reinterpret_cast<char *>(&t), sizeof(t));
  return t;
}
void export_frames(const char *input, const char *output) {
  std::ifstream in(input, std::ios::binary);
  in.exceptions(std::ios::badbit | std::ios::failbit);
  std::ofstream out(output, std::ios::binary);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  Skeleton original;
  auto bones = read<uint32_t>(in);
  check(bones > 0 && bones < 1000);
  for (uint32_t i = 0; i < bones; i++) {
    auto size = read<uint16_t>(in);
    std::string name(size, ' ');
    in.read(name.data(), size);
    auto parent = read<int32_t>(in);
    auto p = read<PointMm>(in);
    check(parent >= -1 && parent < int(i));
    auto a = parent < 0 ? PointMm{} : original.joints.at(parent).world_mm;
    original.joints.push_back(
        {name, parent, {p.x - a.x, p.y - a.y, p.z - a.z}, p});
  }
  for (bool knee : {false, true}) {
    const auto angle = read<double>(in);
    const auto pivot = original.at(knee ? "knee.L" : "shoulder.L").world_mm;
    auto count = read<uint32_t>(in);
    check(count > 0 && count <= 1000000);
    Character patch;
    patch.skeleton = original;
    std::vector<float> mask;
    int blade = 0, collar = 0;
    for (uint32_t i = 0; i < count; i++) {
      auto p = read<Vec3>(in);
      float w = read<float>(in);
      SkinWeight sw;
      sw.joints = read<decltype(sw.joints)>(in);
      sw.weights = read<decltype(sw.weights)>(in);
      if (knee)
        sw = SkinWeight{{0, 1, 0, 0}, {1 - w, w, 0, 0}};
      patch.skin.push_back(sw);
      patch.positions.push_back(p);
      patch.normals.push_back(read<Vec3>(in));
      mask.push_back(joint_dq_fraction(p, pivot, knee));
    }
    if (!knee)
      bind_scapulae(patch);
    auto &rig = patch.skeleton;
    for (auto &sw : patch.skin)
      for (int j = 0; j < 4; j++)
        if (sw.weights[j] > 0) {
          auto &name = rig.joints.at(sw.joints[j]).name;
          blade += name == "scapula.L";
          collar += name == "clavicle.L";
        }
    if (!knee) {
      std::cout << "blade " << blade << " collar " << collar << '\n';
      check(blade && collar);
    }
    save(out, mask);
    for (int step = 0; step <= 12; step++) {
      const double radians = angle * step / 12;
      std::vector<SkinTransform> pal;
      if (knee) {
        pal.resize(2);
        double c = cos(radians), s = sin(radians);
        pal[1] = {{sin(radians / 2), 0, 0, cos(radians / 2)},
                  {0, float(((1 - c) * pivot.y + s * pivot.z) * .001),
                   float(((1 - c) * pivot.z - s * pivot.y) * .001)}};
      } else {
        auto l =
            shoulder_pose(rig, Side::left, radians * 180 / std::numbers::pi);
        pal = shoulder_palette(rig, l, shoulder_pose(rig, Side::right, 0));
      }
      auto lbs = hybrid_skin(patch, pal, std::vector<float>(count, 0));
      auto dq = hybrid_skin(patch, pal, std::vector<float>(count, 1));
      auto mix = hybrid_skin(patch, pal, mask);
      for (size_t i = 0; i < count; i++)
        for (int j = 0; j < 3; j++)
          check(std::abs(mix.positions[i][j] - std::lerp(lbs.positions[i][j],
                                                         dq.positions[i][j],
                                                         mask[i])) < 1e-6);
      save(out, lbs.positions);
      save(out, dq.positions);
    }
  }
}
} // namespace
int main(int argc, char **argv) try {
  if (argc == 1)
    verify();
  else if (argc == 3)
    export_frames(argv[1], argv[2]);
  else
    return 2;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
