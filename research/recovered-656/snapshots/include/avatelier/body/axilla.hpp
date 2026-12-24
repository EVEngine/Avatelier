#pragma once
#include <algorithm>

namespace avatelier::axilla {
// Bind-space distance and drop from the humeral head in upper-arm lengths.
// Leave the shoulder cap, elbow and distant chest on the rigid carrier.
inline double mask(double drop, double distance) {
  auto smooth = [](double x) {
    x = std::clamp(x, 0., 1.);
    return x * x * (3 - 2 * x);
  };
  return smooth((drop - .05) / .25) * smooth((.22 - .3 * distance) / .07);
}

// Move the inner fold from the DQS arc towards the weighted chord. At
// moderate elevation the chord still spans the armpit, so continue past
// it. Overhead, retain part of the arc to avoid collapsing the deltoid.
inline double correction(double cosine) {
  double halfSquared = std::clamp(.5 * (1 + cosine), 0., 1.);
  return .8 + 3.4 * halfSquared * halfSquared * halfSquared;
}
}
