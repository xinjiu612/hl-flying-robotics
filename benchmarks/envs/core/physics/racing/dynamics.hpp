#pragma once
// Adapted from TU Delft QuadRace, MIT. See accompanying LICENSE.
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
namespace racing {
using V = Eigen::Vector3f;
using Q = Eigen::Quaternionf;
using Motors = std::array<float, 4>;
constexpr float dt = 0.01f, pi = 3.14159265358979323846f;
struct State {
  V x = V::Zero(), v = V::Zero();
  Q q = Q::Identity();
  V rates = V::Zero();
  Motors motors{-1, -1, -1, -1};
};
struct Parameters {
  float mass = 1, thrust = 1, lag = 1, drag = 1;
  V wind = V::Zero();
};
inline State advance(const State &s, const Motors &u, const Parameters &cfg) {
  State n = s;
  float w[4], d[4], sum = 0, sq = 0;
  for (int i = 0; i < 4; i++) {
    float a = (std::clamp(u[i], -1.f, 1.f) + 1) * .5f;
    w[i] = 1500.f * (s.motors[i] + 1);
    float target = 341.75f + 2758.25f * std::sqrt(.5f * a * a + .5f * a);
    d[i] = (target - w[i]) / (.03f * cfg.lag);
    n.motors[i] += dt * (d[i] / 1500.f);
    sum += w[i];
    sq += w[i] * w[i];
  }
  auto rot = s.q.normalized();
  V b = rot.conjugate() * (s.v - cfg.wind);
  float den = .012144375f * sum;
  float az = std::atan2(b.z(), den), horiz = std::atan2(b.x() * b.x() + b.y() * b.y(), den * den);
  V f(-b.x() * (5.37e-5f * sum + .0041f * std::abs(b.x())) * cfg.drag,
      -b.y() * (5.37e-5f * sum + .0151f * std::abs(b.y())) * cfg.drag,
      -1.55e-6f * (1 + 3.12514f * az + 7.225f * horiz) * sq * cfg.thrust);
  n.x += dt * s.v;
  n.v += dt * (rot * f / cfg.mass + V(0, 0, 9.81f));
  float p = s.rates.x(), q = s.rates.y(), r = s.rates.z();
  n.q.coeffs() += .005f * (s.q * Q(0, p, q, r)).coeffs();
  n.q.normalize();
  float a = w[0] * w[0], b2 = w[1] * w[1], c = w[2] * w[2], e = w[3] * w[3];
  n.rates += dt * V(-4.99e-5f * a - 3.78e-5f * b2 + 4.82e-5f * c + 3.83e-5f * e - .89f * q * r,
                    -2.05e-5f * a + 2.46e-5f * b2 - 2.02e-5f * c + 2.57e-5f * e + .96f * p * r,
                    .00338f * (-w[0] + w[1] + w[2] - w[3]) +
                        .000324f * (-d[0] + d[1] + d[2] - d[3]) - .34f * p * q);
  return n;
}
} // namespace racing
