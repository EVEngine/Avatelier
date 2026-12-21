#pragma once
#include "folds.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

// GPU palette for the matched 175 cm neutral templates. Coordinates are metres.
#include "avatelier/body/body_pose.hpp"
struct StudioPose : avatelier::BodyPose {
  float elbow=0;
  float sideBend=0,forwardBend=0;
  int preset = 0, breathing = 1;

  static float fade(float x) {
    x = std::clamp(x, 0.f, 1.f);
    return x * x * (3 - 2 * x);
  }
  void begin(const std::array<int, 31> &v) {
    ids.clear();
    weights.clear();
    height = v[1] / 175.f;
    female = v[0] != 0;
    reach = 1 + v[7] * .0015f;
    width = 1 + v[3] * .0018f;
    clearance = std::max(0.f, .18f * (1 - width) + .00030f * v[2] +
                                  .00018f * std::max(v[4], v[6]));
  }
  void bind(float x, float y, float arm) {
    const int side = x < 0 ? 1 : 0;
    float u = std::abs(x);
    if(interactive && y<.965f && u<.31f){
      float leg=fade((.96f-y)/.145f);
      float shin=fade((.54f-y)/.145f),foot=fade((.17f-y)/.08f);
      ids.push_back({0,uint16_t(11+side),uint16_t(13+side),uint16_t(15+side)});
      weights.push_back({1-leg,leg*(1-shin),shin*(1-foot),foot});
      return;
    }
    if (y < .955f && u < .31f) {
      float leg = fade((.94f - y) / .72f);
      ids.push_back({0, uint16_t(11 + side), 0, 0});
      weights.push_back({1 - leg, leg, 0, 0});
      return;
    }
    if (arm > .0001f && u > .105f) {
      arm = fade((arm - .04f) / .92f);
      float fore = fade(
          ((u - (female ? .333f : .35f)) * .69f + (1.204f - y) * .71f + .065f) /
          .13f);
      float wrist = fade(((u - (female ? .458f : .488f)) * .63f +
                          (1.069f - y) * .77f + .035f) /
                         .07f);
      uint16_t base = uint16_t(5 + side * 3);
      ids.push_back({uint16_t(y > 1.36f ? 2 : 1), base, uint16_t(base + 1),
                     uint16_t(base + 2)});
      weights.push_back({1 - arm, arm * (1 - fore), arm * fore * (1 - wrist),
                         arm * fore * wrist});
      return;
    }
    float upper = fade((y - 1.29f) / .16f), head = fade((y - 1.44f) / .10f);
    float abdomen = fade((y - .95f) / .18f), chest = fade((y - 1.09f) / .16f);
    if (y >= 1.29f) {
      ids.push_back({1, 2, 4, 0});
      weights.push_back({1 - upper, upper * (1 - head), upper * head, 0});
    } else {
      ids.push_back({0, 3, 1, 0});
      weights.push_back(
          {1 - abdomen, abdomen * (1 - chest), abdomen * chest, 0});
    }
  }
  static M translate(P p) { return glm::translate(M(1), p); }
  static M frame(float angle, float pitch) {
    return glm::rotate(M(1), angle, P(0, 0, 1)) *
           glm::rotate(M(1), -pitch, P(1, 0, 0));
  }
  void calculate(float open, float level, float belly) {
    auto &m=palette;
    for (auto &a : m)
      a = M(1);
    auto lift = P(0, .0038f, .001f) * level * height;
    m[1] = translate(P(0, .0025f, .002f) * level * height) *
           glm::scale(M(1), P(1 + .018f * level, 1, 1 + .034f * level));
    m[2] = translate(lift);
    m[3] = translate(P(0, .0006f, .0015f) * belly * height) *
           glm::scale(M(1), P(1 + .009f * belly, 1, 1 + .025f * belly));
    m[4] = translate(lift * .34f);
    for (int i = 0; i < 2; i++) {
      float sign = i ? -1.f : 1.f;
      P s = female ? P(.169f, 1.398f, -.005f) : P(.185f, 1.407f, .013f);
      P e = female ? P(.333f, 1.197f, .009f) : P(.350f, 1.208f, .031f);
      P w = female ? P(.458f, 1.067f, .149f) : P(.488f, 1.071f, .208f);
      P h = female ? P(.527f, .937f, .272f) : P(.564f, .941f, .351f);
      P origin = s;
      s.x *= width;
      P joint = s * height;
      joint.x *= sign;
      P target = joint + lift;
      const int b = 5 + i * 3;
      for (int j = 0; j < 3; j++) {
        P d = (j == 0 ? e - origin : j == 1 ? w - e : h - w);
        float angle = std::atan2(d.x, -d.y),
              pitch = std::atan2(d.z, std::hypot(d.x, d.y));
        float rest[] = {.156f + clearance * 2, .069f + clearance, -.064f};
        float bend[] = {-.084f, .20f, .10f};
        float t = open < 1 ? open : open - 1;
        float a = open < 1 ? std::lerp(rest[j], angle, t)
                           : std::lerp(angle, 1.571f, t);
        float p =
            open < 1 ? std::lerp(bend[j], pitch, t) : std::lerp(pitch, 0.f, t);
        if(j>0)p+=elbow;
        M rot = frame(sign * a, p) * glm::transpose(frame(sign * angle, pitch));
        m[b + j] = translate(target) * rot * translate(-joint);
        d.x *= sign;
        joint += d * reach * height;
        target = P(m[b + j] * glm::vec4(joint, 1));
      }
      m[11 + i] = translate(P(-sign * (female ? .041f : .069f) *
                                  (1 - std::min(1.f, open)) * height,
                              0, 0));
    }
    if(sideBend!=0||forwardBend!=0){
      eve::TrunkMotion motion(sideBend,forwardBend,height);
      for(int i=1;i<=10;i++)m[i]=(i==3?motion.abdomen:motion.chest)*m[i];
    }
  }
  void apply(eve::graphics::Mesh *mesh, float open, float level, float belly) {
    if(!mesh)return;
    calculate(open,level,belly);
    auto &m=palette;
    if (!mesh->setSkinPalette(glm::value_ptr(m[0]), 13))
      throw std::runtime_error("Pose palette upload failed");
  }
};
