#include "avatelier/body/hybrid_skin.hpp"
#include "field_math.hpp"
#include <stdexcept>

namespace avatelier {
using namespace field;
namespace {
struct Q {
  P v{};
  double w{};
  Q operator*(double k) const { return {v * k, w * k}; }
  Q operator+(Q b) const { return {v + b.v, w + b.w}; }
  Q operator*(Q b) const {
    return {v * b.w + b.v * w + cross(v, b.v), w * b.w - dot(v, b.v)};
  }
  double inner(Q b) const { return w * b.w + dot(v, b.v); }
  Q conj() const { return {v * (-1), w}; }
  P rotate(P p) const { return (*this * Q{p, 0} * conj()).v; }
};
P point(Vec3 v) { return {v[0], v[1], v[2]}; }
Vec3 vector3(P v) { return {float(v.x), float(v.y), float(v.z)}; }
struct Bone {
  Q r, d;
  P t;
};
} // namespace
Character hybrid_skin(const Character &bind,
                      std::span<const SkinTransform> palette,
                      std::span<const float> fraction) {
  if (bind.skin.size() != bind.positions.size() ||
      bind.normals.size() != bind.positions.size() ||
      fraction.size() != bind.positions.size())
    throw std::invalid_argument("inconsistent hybrid vertex streams");
  std::vector<Bone> bones;
  for (auto &b : palette) {
    auto [x, y, z, w] = b.rotation;
    Q r{{x, y, z}, w};
    auto t = point(b.translation);
    if (!(std::abs(r.inner(r) - 1) < 1e-5) || !std::isfinite(dot(t, t)))
      throw std::invalid_argument("non-rigid skin transform");
    r = r * (1 / std::sqrt(r.inner(r)));
    bones.push_back({r, (Q{t, 0} * r) * .5, t});
  }
  Character out = bind;
  for (size_t i = 0; i < bind.skin.size(); ++i) {
    const auto &sw = bind.skin[i];
    const double mix = fraction[i];
    if (!(mix >= 0 && mix <= 1))
      throw std::invalid_argument("invalid DQS fraction");
    const auto best = std::max_element(sw.weights.begin(), sw.weights.end()) -
                      sw.weights.begin();
    Q ref = bones.at(sw.joints[best]).r, real{}, dual{};
    P p = point(bind.positions[i]), n = point(bind.normals[i]), l{}, ln{};
    double sum = 0;
    for (int j = 0; j < 4; ++j) {
      double w = sw.weights[j];
      if (!w)
        continue;
      if (!(w > 0 && w <= 1))
        throw std::invalid_argument("invalid skin weight");
      const auto &b = bones.at(sw.joints[j]);
      sum += w;
      l = l + (b.r.rotate(p) + b.t) * w;
      ln = ln + b.r.rotate(n) * w;
      // Both halves must change sign together for antipodal rotations.
      const double signedWeight = ref.inner(b.r) < 0 ? -w : w;
      real = real + b.r * signedWeight;
      dual = dual + b.d * signedWeight;
    }
    if (!(sum > 0))
      throw std::invalid_argument("empty skin weight");
    const double inv = 1 / std::sqrt(real.inner(real));
    real = real * inv;
    dual = dual * inv;
    // Orthogonalization only changes the scalar part of dual * conj(real).
    P dq = real.rotate(p) + (dual * real.conj()).v * 2;
    out.positions[i] = vector3(l * ((1 - mix) / sum) + dq * mix);
    P normal = ln * ((1 - mix) / sum) + real.rotate(n) * mix;
    out.normals[i] =
        vector3(len(normal) > 1e-10 ? unit(normal) : real.rotate(n));
  }
  return out;
}
float joint_dq_fraction(Vec3 v, PointMm pivot, bool knee) {
  auto fade = [](double x) {
    x = std::clamp(x, 0., 1.);
    return x * x * (3 - 2 * x);
  };
  const double dy = v[1] * 1000. - pivot.y, dz = v[2] * 1000. - pivot.z;
  if (knee)
    return float(.935 * fade((115 - std::abs(dy)) / 65) * fade((55 - dz) / 85));
  return float(.92 * fade((dy + 54) / 65) *
               fade((150 - std::abs(v[0] * 1000. - pivot.x)) / 85));
}
} // namespace avatelier
