#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace ego_native {

// Route in the episode's accumulated map. Only this object's state persists
// between calls. All world coordinates, including the flight commands, are SI.
class HLPolicy final : public IControlPolicy {
  using V = Eigen::Vector3d;
  using I = Eigen::Vector3i;
  std::vector<V> path;  // Goal first. The nearest graph step is at the back.
  V acc;
  double yaw, boost;
  bool tunnel;

  struct Scan {
    const GridMap &map;
    bool blocked(V p, double pad) const {
      if (map.isInflatedOccupied(p)) return true;
      for (int i = 0; i < 3; ++i)
        for (double s : {-pad, pad})
          if (map.isInflatedOccupied(p + s * V::Unit(i))) return true;
      return false;
    }
  };

  // If columns appear uninterrupted, prefer a detour over chasing the
  // moving upper edge of the LiDAR cone. A sill or lintel changes that prior.
  void checkHeight(const Observation &o, Scan scan) {
    if (tunnel) return;
    const V p = o.pos;
    for (double z : {-1., 1., 1.6, -1.6})
      if (p.z() + z > .5 && scan.map.isInflatedOccupied(p + z * V::UnitZ()))
        tunnel = true;
    if (tunnel || o.step % 10) return;
    const bool close = scan.blocked(p, .8);
    for (int i = -3; i <= 3; ++i) {
      for (int j = -3; j <= 3; ++j) {
        if (!close && i * i + j * j > 4) continue;
        const V q = p + V(.75 * i, .75 * j, 0);
        if (!scan.blocked(q, .39) && !scan.blocked(q + V(0, 0, .45), .24) &&
            scan.map.isInflatedOccupied(q + V(0, 0, 1.5)) &&
            scan.map.isInflatedOccupied(q + V(0, 0, 1.95))) {
          tunnel = true;
          return;
        }
      }
    }
  }

  // Weighted search on a 45 cm lattice. The map's six boundary layers
  // exclude the outer cells. Unknown space is a hypothesis for routing.
  void plan(const Observation &o, Scan scan) {
    const double climb = tunnel ? 1.4 : 2.;
    constexpr double h = .45;
    constexpr int width = 135, height = 35, count = width * width * height;
    const V origin(-30, -30, 0);
    auto id = [](I i) { return (i.x() * width + i.y()) * height + i.z(); };
    auto point = [&](int u) -> V {
      return origin + h * V(u / (width * height), u / height % width, u % height);
    };
    const int start = id(((o.pos - origin) / h).array().round().cast<int>());
    constexpr float unseen = 1e6f;
    std::vector<float> cost(count, unseen);
    std::vector<int> parent(count);
    std::priority_queue<std::pair<double, int>> open;
    open.push({0, start});
    cost[start] = 0;
    int end = start;
    double best = 1000;
    for (int n = 0; n < 26000 && !open.empty();) {
      int u = open.top().second;
      open.pop();
      if (cost[u] < 0) continue;
      double g = cost[u];
      cost[u] = -1;
      ++n;
      V a = point(u);
      double d = (a - o.goal).norm();
      if (d < best) {
        best = d;
        end = u;
      }
      if (d < .5) break;
      for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
          for (int z = -1; z <= 1; ++z) {
            int w = u + id(I(x, y, z));
            double f = g + std::sqrt(x*x + y*y + climb*climb*z*z);
            if (unsigned(w) >= cost.size() || cost[w] <= f) continue;
            V b = point(w);
            if (cost[w] == unseen &&
                (b.z() < .8 || (!tunnel && b.z() > std::max(o.pos.z() + .3, o.goal.z() + 2.6))
                 || scan.blocked(b, tunnel ? .20 : .22))) {
              cost[w] = -1;
              continue;
            }
            if (tunnel && u != start && scan.blocked((a + b) * .5, .12)) continue;
            cost[w] = f;
            parent[w] = u;
            V r = o.goal - b;
            r.z() *= climb;
            open.push({-f - 1.25 * r.norm() / h, w});
          }
    }
    path.clear();
    if (best < .5) path.push_back(o.goal);
    for (int i = end; i != start; i = parent[i]) path.push_back(point(i));
  }

  // Recheck shortcuts at full sensor rate. Smooth the vertical lookahead
  // through short, staircase-like graph segments next to tall surfaces.
  V lookahead(const Observation &o, Scan scan) {
    const V p = o.pos;
    V target = path.empty() ? p : path.back();
    for (V q : path) {
      V d = q - p;
      double l = d.norm();
      if (l > o.sensing_radius) continue;
      bool ok = true;
      for (double i = .15; i < l + .14; i += .14)
        if (scan.blocked(p + std::min(i / l, 1.) * d, tunnel ? .165 : .135)) {
          ok = false;
          break;
        }
      if (ok) {
        target = q;
        break;
      }
    }
    V dir = target - p;
    if (tunnel && std::abs(dir.z()) > .42 && std::abs(dir.z()) > .66 * dir.norm()) {
      double sign = dir.z() > 0 ? 1. : -1.;
      double available = 0;
      while (available < 3.6 && !scan.blocked(p + sign * (available + .18) * V::UnitZ(), .2))
        available += .18;
      if (available > std::abs(dir.z())) {
        double extra = (available - std::abs(dir.z())) * .65;
        boost = sign * std::max(sign * boost, extra);
      }
    }
    if (dir.z() * boost > 0) dir.z() += boost;
    boost *= .93;
    return dir;
  }

  // Predict the lag before attitude catches up. Score points using closing
  // speed, stopping distance along the normal, and lateral miss distance.
  void protect(const Observation &o, Scan scan, double a, V &cmd) const {
    const V v = o.vel;
    double speed = v.norm();
    V future = o.pos + .14 * v + .008 * acc;
    double danger = 0;
    V avoid = V::Zero();
    const double reach = .48 + .5 * speed * speed / a;
    V half = V::Constant(1.05) + v.cwiseAbs() * (.24 * speed / a);
    for (V point : scan.map.localGridPatch(future + v * (.24 * speed / a), half)) {
      V n = point - future;
      double dist = n.norm();
      if (dist > reach + .65 || dist < .01) continue;
      n /= dist;
      double approaching = v.dot(n);
      if (approaching < 0 || approaching * approaching < 1.5 * a * (dist - .64)) continue;
      double stop = approaching * approaching / (2 * a);
      double offset = (point - future).cross(v).norm() / std::max(speed, .2);
      double score = (.59 + stop - dist) * 4. - std::max(0., offset - .35) * 2;
      if (score > danger) {
        danger = score;
        avoid = -a * n;
      }
    }
    cmd += (avoid - cmd) * std::min(danger, 1.);
  }

public:
  std::string name() const override { return "hl_lidar"; }
  void reset(const Observation &o) override {
    boost = 0;
    tunnel = false;
    path.clear();
    acc.setZero();
    V d = o.goal - o.pos;
    yaw = std::atan2(d.y(), d.x());
  }

  ControlSetpoint compute(const Observation &o) override {
    const Scan scan{*o.map};
    checkHeight(o, scan);
    if (o.step % 22 == 0) plan(o, scan);
    const V p = o.pos, v = o.vel;
    double a = o.a_max * .76;
    V lead = p + v * (.17 + .48 * v.norm() / a);
    V dir = lookahead(o, scan);
    V axis = dir.normalized();
    V vel = axis * std::min(.96 * o.v_max, std::sqrt(.97 * a * dir.norm()));
    V cmd = 3.4 * (vel - v) - 3 * (lead - p - axis.dot(lead - p) * axis);
    protect(o, scan, a, cmd);

    // Brake if the current stopping segment is blocked. Preserve a lateral
    // escape component even during a steep descent along a wall.
    for (double f = .12; f < 1.2; f += .08)
      if (scan.blocked(p + f * (lead - p), .11)) {
        cmd = -v * 4 + vel;
        break;
      }
    for (int i = 0; i < 3; ++i)
      for (double s : {-1., 1.})
        if (scan.map.isInflatedOccupied(p + s * .235 * V::Unit(i)))
          cmd[i] -= s * std::max(0., 1 + v[i] * s * 8);
    acc += .165 * (cmd / std::max(1., cmd.norm() / a) - acc);
    // Zero the inner loop position and velocity errors at this sample.
    return {p, v, acc, yaw};
  }
};
}  // namespace ego_native

