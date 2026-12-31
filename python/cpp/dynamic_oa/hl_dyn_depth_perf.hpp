#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace dynamic_oa {
class DepthPolicy final : public IDynamicDepthPolicy {
  using Obs = DynamicDepthObservation;
  using XY = Eigen::Vector2d;
  using Vec = Eigen::Vector3d;

  // A track stores a predicted center at the current tick, even while hidden.
  // Terrain records instead denote persistent surface samples with zero speed.
  struct Hit {
    XY position, velocity;
    int seen;
    bool cylinder;
  };
  std::vector<Hit> hits;
  XY launch, aim;
  double yaw, startZ, bestRange;
  int progressTick;
  bool wideScan;

  static double unit(double x) { return std::clamp(x, 0., 1.); }

  void track(const XY &center, int tick) {
    Hit *match = nullptr;
    double nearest = .21;
    for (auto &h : hits) {
      if (!h.cylinder) continue;
      const double error = (h.position - center).norm();
      if (error < nearest) {
        nearest = error;
        match = &h;
      }
    }
    if (!match) {
      hits.push_back({center, XY::Zero(), tick, true});
    } else if (match->seen < tick) {
      // Only the first agreeing triple per frame updates this track.
      double elapsed = .02 * (tick - match->seen);
      match->velocity += .85 * (center - match->position) / elapsed;
      match->position = center;
      match->seen = tick;
    }
  }

  void sense(const Obs &o, const XY &p) {
    const int n = o.step;
    for (auto &h : hits) h.position += .02 * h.velocity;
    hits.erase(std::remove_if(hits.begin(), hits.end(), [n](const Hit &h) {
      return n - h.seen > (h.cylinder ? 90 : 80);
    }), hits.end());

    // Sample the world horizon even during a turn. The three XY hits need
    // not have equal heights, since a cylinder is vertical through the arena.
    const auto R = o.quat.toRotationMatrix();
    XY scan[160];
    for (int i = 0; i < 160; ++i) {
      const Vec ray = R * Vec(1, 1 - i / 80., 0);
      const int row = std::clamp(int(45.5 + 80 * ray.z() / std::max(.2, R(2, 2))), 0, 89);
      const Vec hit = (ray + (45 - row) / 80. * R.col(2)) * o.depth_data[row * 160 + i];
      scan[i] = p + hit.head<2>();
    }
    for (int i = 1; i < 159; ++i) {
      if ((scan[i] - p).squaredNorm() > 121) continue;
      const XY chord = scan[i + 1] - scan[i - 1];
      const double len2 = chord.squaredNorm();
      if (len2 <= 0 || len2 >= .64) continue;
      // Pick the far center of the known-radius circle through the outer
      // returns. Its distance from the middle hit tests the curvature.
      const XY center = .5 * (scan[i - 1] + scan[i + 1])
                      + XY(-chord.y(), chord.x()) * std::sqrt(.16 / len2 - .25);
      if (std::abs((scan[i] - center).norm() - .4) < .00003) track(center, n);
    }

    // A wider vertical band catches thin or overhanging terrain. Do not
    // paint a cylinder's outline into the persistent terrain samples.
    if (n % 3) return;
    for (int j = 0; j < 90; j += 5) {
      for (int i = 0; i < 160; i += 4) {
        const Vec d = R * Vec(1, 1 - i / 80., (45 - j) / 80.) * o.depth_data[160 * j + i];
        if (std::abs(d.z()) > .62 || d.squaredNorm() > 81) continue;
        const XY point = p + d.head<2>();
        bool add = true;
        for (auto &h : hits) {
          if ((h.position - point).squaredNorm() >= (h.cylinder ? .19 : .056)) continue;
          if (!h.cylinder) h.seen = n;
          add = false;
          break;
        }
        if (add) hits.push_back({point, XY::Zero(), n, false});
      }
    }
  }

  void survey(const Obs &o, const XY &p, const XY &left) {
    // Keep an imminent hazard in view. With short braking distance, or
    // a wall farther down a clear corridor, also inspect the other side.
    double distance = 9.;
    for (const auto &h : hits) {
      if (std::abs((h.position - p).dot(left)) < .65 * launch.norm())
        distance = std::min(distance, h.cylinder ? 0. : (h.position - p).norm());
    }
    const double stop = o.v_max * o.v_max / (2 * o.a_max);
    wideScan = stop < 2 || (distance > stop + 1 && distance < 9);
  }

  // If the existing velocity already intercepts the aperture, there is
  // no reason to brake to a hover. Require an unobstructed segment, with
  // moving centers allowed to reverse anywhere along their observed axes.
  bool canCoast(const Obs &o, const XY &p, const XY &v, const XY &g) const {
    const double speed = v.norm(), range = g.norm();
    if (range > 5.5 || speed < 2.5 || v.dot(g) <= 0) return false;
    const double eta = range / speed;
    if (eta > 1.2 || (g - eta * v).norm() > .20 ||
        std::abs(o.goal.z() - o.pos.z()) + .18 * std::abs(o.vel.z()) > .22) return false;
    for (const auto &h : hits) {
      const XY d = h.position - p;
      const double t = std::clamp(d.dot(v) / v.squaredNorm(), 0., eta);
      const double buffer = h.cylinder ? 1.12 + eta * h.velocity.norm() : .78;
      if ((d - t * v).squaredNorm() < buffer * buffer) return false;
    }
    return true;
  }

  XY chooseVelocity(const Obs &o, const XY &p, const XY &v, const XY &g,
                    const XY &target, double stall) const {
    if (o.step < (wideScan ? 53 : 34)) return XY::Zero();
    if (canCoast(o, p, v, g)) return g.normalized() * std::min(o.v_max, v.norm() + .23);
    const double speed = std::min(o.v_max, std::sqrt(6 * g.norm()));

    // The acceleration model starts after an attitude response delay.
    // Sample 36 bearings and three speed levels, including a slow escape
    // along walls. Maintain a distinct penalty for an early reversal.
    const double bearing = std::atan2(g.y(), g.x());
    const double range = target.norm();
    XY next = aim;
    double best = -1e9;
    for (int i = 0; i < 108; ++i) {
      const double theta = bearing + i * 6.2831853 / 36;
      const XY u = speed * (i < 36 ? 1 : i < 72 ? .55 : .23)
                 * XY(std::cos(theta), std::sin(theta));
      XY x = p + .09 * v, q = v + .075 * o.acc.head<2>();
      double loss = 0, risk = 0, score = -10;
      for (int j = 1; j <= 12; ++j) {
        XY dv = u - q;
        dv *= std::min(.63, .15 * o.a_max / (.001 + dv.norm()));
        x += .16 * (q + .5 * dv);
        q += dv;
        const double time = .09 + .16 * j;
        for (const auto &h : hits) {
          const XY w = x - h.position;
          if (wideScan && h.cylinder && j <= 6 && w.squaredNorm() < 25) {
            // Closest point of the reachable center segment in [-t,t].
            const double along = std::clamp(w.dot(h.velocity) /
                (.001 + h.velocity.squaredNorm()), -time, time);
            const double gap = (w - along * h.velocity).norm() - .65;
            risk = std::max(risk, (1.16 - time) * (4 * std::max(0., .7 - gap)
                                                 + 12 * std::max(0., .12 - gap)));
          }
          const double r2 = (w - time * h.velocity).squaredNorm();
          if (r2 >= 2.25) continue;
          const double gap = std::sqrt(r2) - (h.cylinder ? .65 : .37);
          const double soft = h.cylinder ? 1. : .65;
          const double hard = h.cylinder ? .29 : .2 - .05 * stall;
          loss = std::max(loss, (1.25 - .088 * j) * (4 * std::max(0., soft - gap)
                                                    + 85 * std::max(0., hard - gap)));
        }
        double left = (p + target - x).norm();
        score = std::max(score, -left - .17 * j + range);
        if (left < .39) break;
      }
      score -= .16 * (aim - u).norm() + loss + risk + .3 * (p + target - x).norm();
      score += .39 * std::min((x - p).norm(), range);
      if (score > best) {
        best = score;
        next = u;
      }
    }
    return next;
  }

public:
  std::string name() const override { return "dyn_depth"; }

  void reset(const Obs &o) override {
    hits.clear();
    aim.setZero();
    launch = (o.goal - o.pos).head<2>();
    if (launch.isZero()) launch.x() = 1;
    yaw = std::atan2(launch.y(), launch.x());
    startZ = o.pos.z();
    wideScan = false;
    bestRange = 1e9;
    progressTick = 0;
  }

  ControlSetpoint compute(const Obs &o) override {
    const XY p = o.pos.head<2>(), v = o.vel.head<2>(), g = (o.goal - o.pos).head<2>();
    const XY left(-launch.y(), launch.x());
    sense(o, p);
    if (o.step == 0) survey(o, p, left);

    // Bend the route away from sustained crossings on the direct line.
    // Decay the lateral preference with progress and elapsed travel time.
    const double remaining = unit(g.dot(launch) / launch.squaredNorm());
    const XY target = g + left * .69 * unit((remaining - .27) * 2.25)
                          * unit(2. - o.sim_time * o.v_max / launch.norm());
    const double range = g.norm();
    if (range < bestRange - .6) {
      bestRange = range;
      progressTick = o.step;
    }
    // A blocked rising finish can be caused by overhanging terrain.
    // Revisit the initial height and rejoin the goal height near capture.
    // All moving-cylinder penalties remain strictly horizontal.
    const double stall = range < 8 && o.goal.z() > startZ
                       ? unit((o.step - progressTick - 100) / 55.) : 0.;
    const double blend = std::max(unit(remaining * 1.65 - .45),
                                  stall * unit((range - 1.5) / 3.));
    aim = chooseVelocity(o, p, v, g, target, stall);

    XY look = v + .9 * aim + target.normalized();
    if (o.step < (wideScan ? 49 : 27)) look = (wideScan && o.step < 13 ? -1 : 1) * left;
    double turn = std::atan2(look.y(), look.x()) - yaw - .22 * wideScan * unit(2. - 4 * remaining);
    yaw += std::clamp(std::remainder(turn, 6.2831853), -.055, .055);

    const double vz = o.vel.z();
    Vec acc;
    acc << 4 * (aim - v), 5 * (o.goal.z() + (startZ - o.goal.z()) * blend - o.pos.z()) - 3.5 * vz;
    if (vz < 0 && o.pos.z() - o.robot_radius < .38 - vz * (.22 - vz / o.a_max)) {
      acc.z() = o.a_max;
      acc.head<2>() *= .45;
    }
    acc *= std::min(1., o.a_max / (.001 + acc.norm()));
    const Vec velocity = o.vel * std::min(1., o.v_max / (.001 + o.vel.norm()));
    return {o.pos, velocity, acc, yaw};
  }
};
} // namespace dynamic_oa
