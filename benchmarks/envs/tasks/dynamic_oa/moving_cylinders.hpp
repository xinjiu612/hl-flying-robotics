#pragma once
#include "sensors/dda.hpp"
#include "sensors/depth.hpp"
#include <algorithm>
#include <random>

namespace dynamic_oa {
using namespace sim;
using XY = Eigen::Vector2d;

inline double chordDistance(XY a, XY b) {
  XY d = b - a;
  double n = d.squaredNorm();
  return (a + d * (n ? std::clamp(-a.dot(d) / n, 0., 1.) : 0.)).norm();
}

struct Patrol {
  XY a, dir; // b = a + length * dir. Phase is distance along the round trip.
  double length, phase, speed, radius;
  XY center(double t) const {
    double x = std::fmod(phase + speed * t, 2 * length);
    return a + dir * std::min(x, 2 * length - x);
  }
  // Relative XY is affine on either side of a turn. The shortest generated
  // leg is much longer than a 2 ms step, but also handle longer test chords.
  double swept(const V &p, const V &q, double t, double end) const {
    XY x = p.head<2>() - center(t);
    double best = x.norm();
    double turn = t + (length - std::fmod(phase + speed * t, length)) / speed;
    for (; turn < end; turn += length / speed) {
      XY y = (p + (q - p) * ((turn - t) / (end - t))).head<2>() - center(turn);
      best = std::min(best, chordDistance(x, y));
      x = y;
    }
    return std::min(best, chordDistance(x, q.head<2>() - center(end))) - radius;
  }
};
using Traffic = std::vector<Patrol>;

// Reject a patrol if its swept disk would intersect terrain at ANY altitude.
// Project occupied voxels once, then test a conservative circumscribed disk.
class Footprint {
  XY origin, extent;
  int nx;
  std::vector<unsigned char> occupied;
public:
  explicit Footprint(const World &w) : origin(w.origin().head<2>()), extent(w.size.head<2>()),
                                      nx(w.layers[0].x) {
    const auto &g = w.layers[0];
    occupied.resize(nx * g.y);
    if (w.count)
      for (size_t k = 0; k < g.bits.size(); k += occupied.size())
        for (size_t j = 0; j < occupied.size(); ++j)
          occupied[j] |= g.bits[k + j];
  }
  bool free(XY a, XY b, double r) const {
    XY lo = a.cwiseMin(b) - origin - XY::Constant(r);
    XY hi = a.cwiseMax(b) - origin + XY::Constant(r);
    if (lo.minCoeff() <= 0 || (extent - hi).minCoeff() <= 0) return false;
    for (int y = int(10 * lo.y()); y <= int(10 * hi.y()); ++y)
      for (int x = int(10 * lo.x()); x <= int(10 * hi.x()); ++x) {
        if (!occupied[y * nx + x]) continue;
        XY c = origin + .1 * XY(x + .5, y + .5);
        if (chordDistance(a - c, b - c) <= r + .05 * std::sqrt(2.)) return false;
      }
    return true;
  }
};

inline Traffic generate(const World &w, const Json &s) {
  const auto &cfg = s["dynamic_obstacles"];
  double speed = cfg["speed_m_s"].num(), r = cfg["radius_m"].num(), count = cfg["count"].num();
  Json::require(speed >= 1.5 && speed <= 4 && r == .4 && count >= 0 &&
                count <= 30 && count == std::floor(count));
  std::mt19937 rng(unsigned(cfg["seed"].num()));
  auto draw = [&](double a, double b) { return a + (b - a) * (rng() / 4294967296.); };
  XY start = s["start"].vec().head<2>(), goal = s["goal"].vec().head<2>();
  XY axis = (goal - start).normalized(), side(-axis.y(), axis.x());
  Footprint terrain(w);
  Traffic result;
  for (int attempt = 0; int(result.size()) < int(count); ++attempt) {
    if (attempt == 50000) throw std::runtime_error("Unable to place patrols for " + s["id"].str());
    // Prefer crossing the route. Widen the sampling corridor in dense clutter.
    double width = std::min(8., 1.65 + attempt * .002);
    double f = draw(.08, .92), offset = draw(-width, width);
    XY mid = start + f * (goal - start) + offset * side;
    double theta = draw(0, M_PI), len = attempt < 500 ? draw(4, 8) : draw(1.5, 5);
    XY dir = std::cos(theta) * axis + std::sin(theta) * side;
    Patrol m{mid - .5 * len * dir, dir, len, draw(0, 2 * len), speed, r};
    XY b = m.a + len * dir, p = m.center(0);
    if (chordDistance(m.a - start, b - start) <= 1.25 ||
        chordDistance(m.a - goal, b - goal) <= 1.25 ||
        !terrain.free(m.a, b, r + .02)) continue;
    if (std::any_of(result.begin(), result.end(), [&](const Patrol &other) {
          return (other.center(0) - p).norm() < r + other.radius + .05;
        })) continue;
    result.push_back(m);
  }
  return result;
}

// Sensor is inside the arena and outside every disk. Rays leaving through
// floor or ceiling cannot re-enter. FLU rays are deliberately unnormalized.
struct Cylinder {
  XY c;
  double r, k;
  Cylinder(XY relative, double radius) : c(relative), r(radius), k(c.squaredNorm()-r*r) {}
  double hit(const V &d, double z, double height) const {
    double a = d.head<2>().squaredNorm(), b = d.head<2>().dot(c);
    if (a == 0 || b <= 0) return INFINITY;
    double disc = b*b - a*k;
    if (disc < -1e-14 * a * c.squaredNorm()) return INFINITY;
    double t = k / (b + std::sqrt(std::max(0., disc)));
    double h = z + t * d.z();
    return t > 0 && h >= 0 && h <= height ? t : INFINITY;
  }
};
inline const std::vector<V> &beams() {
  // Match sim::LiDAR's private, world-level direction table exactly.
  static const auto table = [] {
    std::vector<V> rays;
    constexpr double deg = M_PI / 180;
    for (int az = 0; az < 360; az += 2)
      for (int line = -14; line <= 14; ++line) {
        double el = line * 2.5 * deg;
        V d(cos(el) * cos(az * deg), cos(el) * sin(az * deg), sin(el));
        for (double &x : d)
          if (std::abs(x) < 1e-14)
            x = 0;
        rays.push_back(d);
      }
    return rays;
  }();
  return table;
}

inline void lidar(const World &w, const Traffic &traffic, V p, double t, double range,
                  std::vector<V> &hits, bool voxelCenters = false) {
  hits.clear();
  hits.reserve(beams().size());
  std::vector<Cylinder> near;
  for (const auto &m : traffic) {
    XY c = m.center(t) - p.head<2>();
    if (c.norm() <= range + m.radius) near.emplace_back(c, m.radius);
  }
  V grid = w.toGrid(p);
  for (const auto &d : beams()) {
    int voxel = -1;
    double best = ray(w, grid, d, range + 2e-11, &voxel);
    bool cylinder = false;
    for (const auto &m : near) {
      double h = m.hit(d, p.z(), w.size.z());
      if (h <= best && h <= range) {
        best = h;
        cylinder = true;
      }
    }
    if (cylinder || voxel >= 0)
      hits.push_back(voxelCenters && !cylinder ? w.center(voxel) : V(p + best*d));
  }
}

inline void depth(Frame &img, const Traffic &traffic, V p, const Eigen::Matrix3d &R,
                  double t, double height) {
  // On each row the two vertical tangent planes give linear inequalities
  // in u. Clip conservatively, then solve the exact quadratic per candidate.
  const V step = -R.col(1) / 80.;
  for (const auto &m : traffic) {
    Cylinder cyl(m.center(t) - p.head<2>(), m.radius);
    XY normal(-cyl.c.y(), cyl.c.x());
    XY left = cyl.r * cyl.c + std::sqrt(cyl.k) * normal;
    XY right = cyl.r * cyl.c - std::sqrt(cyl.k) * normal;
    for (int v = 0; v < 90; ++v) {
      V base = R.col(0) + ((45 - v) / 80.) * R.col(2) + R.col(1);
      double lo = 0, hi = 159;
      for (const auto &n : {left, right}) {
        double f = n.dot(base.head<2>()) + 1e-11, slope = n.dot(step.head<2>());
        if (slope > 0) lo = std::max(lo, -f / slope);
        else if (slope < 0) hi = std::min(hi, -f / slope);
        else if (f < 0) hi = -1;
      }
      if (lo > hi) continue;
      for (int u = int(std::ceil(lo)); u <= int(hi); ++u) {
        double h = cyl.hit(base + u * step, p.z(), height);
        float &pixel = img[160 * v + u];
        if (h < pixel) pixel = float(h);
      }
    }
  }
}
} // namespace dynamic_oa
