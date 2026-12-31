#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
namespace racing {
struct Policy {
  bool initialized = false;
  float x0 = 0, y0 = 0;
  Action operator()(const Observation &s) {
    // Hold the starting horizontal position and target altitude.
    if (!initialized) {
      initialized = true;
      x0 = s[0];
      y0 = s[1];
    }
    float ax = .085f * (x0 - s[0]) - .14f * s[3];
    float ay = .085f * (y0 - s[1]) - .14f * s[4];
    float roll = std::clamp(ay * std::cos(s[8]) - ax * std::sin(s[8]), -.18f, .18f);
    float pitch = std::clamp(-ax * std::cos(s[8]) - ay * std::sin(s[8]), -.18f, .18f);
    float lift = std::clamp(.10f * s[2] + .16f * s[5], -.15f, .3f);
    float p = .20f * (roll - s[6]) - .032f * s[9], q = .35f * (pitch - s[7]) - .055f * s[10];
    float r = -.025f * s[11];
    Action u{-.58539f + lift - p - q - r, -.67836f + lift - p + q + r, -.57791f + lift + p - q + r,
             -.67144f + lift + p + q - r};
    for (auto &v : u)
      v = std::clamp(v, -1.f, 1.f);
    return u;
  }
};
} // namespace racing
