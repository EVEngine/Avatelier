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

// During elevation the lower scapula moves laterally under the rear fold.
// Reserve posterior depth there instead of re-expanding the lateral arc.
inline double posterior(double inward, double drop, double depth, double cosine) {
  auto square = [](double x) { return x * x; };
  double r2 = square((inward - .18) / .26) + square((drop - .44) / .31)
              + square((depth + .19) / .26);
  return .095 * square(std::max(0., 1 - r2)) * std::clamp((1 - cosine) * .55, 0., 1.);

}

// Move the inner fold from the DQS arc towards the weighted chord. At
// moderate elevation the chord still spans the armpit, so continue past
// it. Overhead, retain part of the arc to avoid collapsing the deltoid.
inline double correction(double cosine, double opening) {
  double halfSquared = std::clamp(.5 * (1 + cosine), 0., 1.);
  // Only abducting arms open this fold. Ignore pure reach and axial twist.
  double t = std::clamp(opening / .4, 0., 1.);
  return t * t * (3 - 2 * t) * (.8 + 3.4 * halfSquared * halfSquared * halfSquared);
}
}
