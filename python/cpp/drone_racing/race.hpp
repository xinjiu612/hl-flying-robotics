#pragma once
#include "interface.hpp"
#include "physics/racing/dynamics.hpp"
#include "json.hpp"
#include <vector>
namespace racing {
inline float wrap(float v) {
  float a = std::fmod(v + pi, 2 * pi);
  return (a < 0 ? a + 2 * pi : a) - pi;
}
struct Gate {
  V x;
  float yaw, c, h;
  Gate(V center, float angle) : x(center), yaw(angle), c(std::cos(angle)), h(std::sin(angle)) {}
  V local(V v) const { return {c * v.x() + h * v.y(), -h * v.x() + c * v.y(), v.z()}; }
};
struct Course {
  std::vector<Gate> gates;
  float rotation = 0;
  State start;
  Parameters params;
  int steps = 3500, laps = 3;
};
inline Course load(const Json &j) {
  Course c;
  c.rotation = j["rotation"].num();
  for (const auto &g : j["gates"].arr())
    c.gates.emplace_back(g.vec().cast<float>(), g.arr().at(3).num());
  c.start.x = j["position"].vec().cast<float>();
  c.start.v = j["velocity"].vec().cast<float>();
  double a = j["yaw"].num() / 2;
  c.start.q = Q(std::cos(a), 0, 0, std::sin(a));
  c.params = {float(j["mass"].num()), float(j["thrust"].num()), float(j["lag"].num()),
              float(j["drag"].num()), j["wind"].vec().cast<float>()};
  c.steps = j["steps"].num();
  c.laps = j["laps"].num();
  if (c.gates.size() < 2 || c.steps < 1 || c.laps < 1 || c.params.mass <= 0 || c.params.lag <= 0)
    throw std::runtime_error("Invalid course");
  return c;
}
inline Observation observe(const State &s, const Course &c, size_t i) {
  const auto &g = c.gates.at(i), &next = c.gates[(i + 1) % c.gates.size()];
  V p = g.local(s.x - g.x), v = g.local(s.v), f = g.local(next.x - g.x);
  float w = s.q.w(), x = s.q.x(), y = s.q.y(), z = s.q.z();
  float roll = std::atan2(2 * (w * x + y * z), 1 - 2 * x * x - 2 * y * y);
  float pitch = std::asin(std::clamp(2 * (w * y - z * x), -1.f, 1.f));
  float yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * y * y - 2 * z * z);
  float a = std::fmod(next.yaw - g.yaw, 2 * pi);
  if (a < 0)
    a += 2 * pi;
  if (a > pi)
    a -= 2 * pi;
  return {p.x(),
          p.y(),
          p.z(),
          v.x(),
          v.y(),
          v.z(),
          wrap(roll),
          wrap(pitch),
          wrap(yaw - g.yaw),
          s.rates.x(),
          s.rates.y(),
          s.rates.z(),
          s.motors[0],
          s.motors[1],
          s.motors[2],
          s.motors[3],
          f.x(),
          f.y(),
          f.z(),
          a};
}
struct Verdict {
  bool pass;
  const char *failure;
  float error, margin;
};
inline Verdict judge(const Course &c, size_t i, const State &s, const State &n) {
  const auto &g = c.gates.at(i);
  V diff = n.x - g.x;
  bool plane = g.local(s.x - g.x).x() < 0 && g.local(diff).x() > 0;
  constexpr double radius = .325;
  float m = diff.cwiseAbs().maxCoeff();
  bool hit = plane && m > radius;
  // Upstream deliberately reproduced here: all frames use target-relative z.
  float z = std::abs(diff.z());
  for (const auto &box : c.gates) {
    V d = box.local(n.x - box.x);
    float y = std::abs(d.y());
    hit |= std::abs(d.x()) < .25f && (y > radius || z > radius) && y < 1.35f && z < 1.35f;
  }
  V b = Gate(V::Zero(), c.rotation).local(n.x);
  bool bounds = b.x() < 1 || b.x() > 95 || b.y() < -27 || b.y() > 1 || n.x.z() < -10 ||
                n.rates.cwiseAbs().maxCoeff() > 1700 * pi / 180;
  bool ground = n.x.z() > 0 && n.v.norm() > 2;
  return {plane && m < radius,
          hit      ? "gate"
          : ground ? "ground"
          : bounds ? "bounds"
                   : nullptr,
          diff.norm(), float(radius - std::max(std::abs(g.local(diff).y()), z))};
}
} // namespace racing
