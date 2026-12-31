#pragma once
#include "interface.hpp"
#include <algorithm>
#include <array>
#include <vector>
#include <memory>

struct ExplorationPolicy : sim::IExplorationPolicy {

  // FarSight • deterministic 50 Hz setpoints, 10 Hz receding-horizon planning.
  // World coordinates are shifted by box_min. The input lattice is 10 cm.
  // Only the 40/80 cm graph is dense. Even the 3500 x 3500 x 500 case
  // fits in 100 million graph bytes at the finer of those scales.
  using V = Eigen::Vector3d;
  using I = Eigen::Vector3i;
  using Obs = sim::ExplorationObservation;
  using Byte = unsigned char;
  using Tile = std::array<Byte, 4096>;
  std::vector<std::unique_ptr<Tile>> tiles;
  std::vector<Byte> grid;
  std::vector<I> stencil[8];
  I dims, size, pages;
  V origin, high, goal, aim, accel;
  double yaw, rate, step, vmax;
  int width, plane, stride;
  bool planned, deltas;
  std::string name() const override { return "FarSight-Perf"; }
  bool replanned() const { return planned; }

  // Lazy 16³ tiles at 20 cm. A one-tile halo accommodates inflation at edges.
  // The direct page table avoids a hash lookup on every corridor sample.
  // Tile bit 0 denotes the inflated shell and bit 2 the source of a hit.
  Byte &fine(I q) {
    q.array() += 16;
    uint64_t key =
        (q.x() >> 4) + uint64_t(pages.x()) * ((q.y() >> 4) + uint64_t(pages.y()) * (q.z() >> 4));
    auto &page = tiles[key];
    if (!page)
      page = std::make_unique<Tile>();
    return (*page)[(q.x() & 15) + 16 * (q.y() & 15) + 256 * (q.z() & 15)];
  }

  // Graph bytes encode observed (1), blocked (2), queued (4) and recently
  // approached frontier (8). Two blocked padding cells simplify root search.
  int index(I q) const { return q.x() + 2 + width * (q.y() + 2) + plane * (q.z() + 2); }
  I cell(int id) const { return I(id % width - 2, id / width % size.y() - 2, id / plane - 2); }
  V point(int id) const { return (cell(id).cast<double>().array() + .5) * step; }

  // Round to the nearest fine node. The eight subvoxel parities select
  // different metric inflation kernels. With the larger standoff, coalesce
  // repeated solid returns per fine node to bound work on dense surfaces.
  void mark(I q, bool solid) {
    int id = index(stride == 2 ? I(q / 4) : I(q / 8));
    grid[id] |= 1;
    if (!solid)
      return;
    I c = (q.array() + 1) / 2;
    if (stride == 4 && (fine(c) & 4))
      return;
    fine(c) |= 4;
    for (auto &d : stencil[(q.x() & 1) + 2 * (q.y() & 1) + 4 * (q.z() & 1)]) {
      I a = c + d;
      fine(a) |= 1;
      if ((a.array() >= 0).all() &&
          ((a.x() & (stride - 1)) == stride / 2 && (a.y() & (stride - 1)) == stride / 2 &&
           (a.z() & (stride - 1)) == stride / 2))
        grid[index(a / stride)] |= 2;
    }
  }

  // Decode x-fast IDs using unsigned division without forming the full product.
  // Prefer the authoritative delta stream, including scans with no new cells.
  // A rays-only stream instead carves the graph and inflates hit endpoints.
  void observe(const Obs &o) {
    if (o.delta && o.delta_count) {
      deltas = true;
      unsigned x = dims.x(), y = dims.y();
      for (unsigned i = 0; i < o.delta_count; i++) {
        auto d = o.delta[i];
        unsigned k = d.id / x;
        if (k / y < unsigned(dims.z()) && d.state != sim::Evidence::Unknown)
          mark(I(d.id % x, k % y, k / y), d.state == sim::Evidence::Occupied);
      }
    } else if (o.rays && !deltas) {
      for (unsigned i = 0; i < o.ray_count; i++) {
        auto &r = o.rays[i];
        double len = std::min(o.range_max, r.range_m);
        for (double t = 0; t <= len; t += step * .65) {
          V p = o.pos - origin + t * r.unit_world;
          if ((p.array() < 0).any() || (p.array() >= high.array()).any())
            break;
          grid[index((p / step).cast<int>())] |= 1;
        }
        V p = o.pos - origin + len * r.unit_world;
        if (r.hit && len == r.range_m && (p.array() >= 0).all() && (p.array() < high.array()).all())
          mark((p * 10).cast<int>(), true);
      }
    }
  }
  void reset(const Obs &o) override {
    origin = o.box_min;
    high = o.box_max - origin;
    dims = o.dims;
    vmax = o.v_max;
    stride = o.range_max > 10 ? 4 : 2;
    step = .2 * stride;
    size = (dims.array() + 2 * stride - 1) / (2 * stride) + 4;
    width = size.x();
    plane = width * size.y();
    grid.assign(size_t(plane) * size.z(), 2);
    for (int k = 2; k < size.z() - 2; k++)
      for (int j = 2; j < size.y() - 2; j++)
        for (int i = 2; i < width - 2; i++) {
          int id = i + width * j + plane * k;
          V p = point(id);
          if (p.cwiseMin(high - p).minCoeff() >= (stride == 2 ? .38 : .78))
            grid[id] = 0;
        }
    pages = dims.array() / 32 + 3;
    tiles.clear();
    tiles.resize(size_t(pages.x()) * pages.y() * pages.z());
    for (int i = 0; i < 8; i++) {
      stencil[i].clear();
      V off = V(i & 1, (i >> 1) & 1, i >> 2) * .1 - V::Constant(.05);
      for (int x = -4; x <= 4; x++)
        for (int y = -4; y <= 4; y++)
          for (int z = -4; z <= 4; z++) {
            I d(x, y, z);
            if ((.2 * d.cast<double>() + off).norm() < (stride == 2 ? .425 : .78))
              stencil[i].push_back(d);
          }
    }
    auto R = o.quat.toRotationMatrix();
    yaw = atan2(R(1, 0), R(0, 0));
    rate = 0;
    goal = aim = o.pos - origin;
    accel.setZero();
    planned = deltas = false;
    jerkMax = stride == 2 ? 4.2 : 4.;
    observe(o);
  }

  // Check a line against inflated obstacles plus the observed graph.
  // A return outside the box never certifies a traversable corridor.
  bool clear(V p, V q) {
    int n = int((q - p).norm() * 9) + 1;
    for (int i = 1; i <= n; i++) {
      V a = p + (q - p) * (double(i) / n);
      if (a.cwiseMin(high - a).minCoeff() < .33 || fine((a * 5).array().round().cast<int>()) & 1)
        return false;
      if (!(grid[index((a / step).cast<int>())] & 1))
        return false;
    }
    return true;
  }
  struct Node {
    int id, prev, depth;
  };
  std::vector<Node> queue;
  // Group frontier samples into spatially distinct stops, retaining the lowest
  // approach cost per stop. Estimate a short open tour from each first stop.
  struct Stop {
    int node;
    V p;
    double cost;
  };
  std::vector<Stop> stops;
  void offer(Stop s) {
    for (auto &t : stops) {
      if ((t.p - s.p).squaredNorm() < 36) {
        if (s.cost < t.cost)
          t = s;
        return;
      }
    }
    if (stops.size() < 16)
      stops.push_back(s);
  }
  int tour(int win) {
    double best = 1e30;
    for (unsigned first = 0; first < stops.size(); first++) {
      unsigned used = 1u << first;
      V p = stops[first].p;
      double cost = stops[first].cost;
      for (unsigned k = 1; k < std::min(5u, unsigned(stops.size())); k++) {
        double distance = 1e30;
        unsigned next = first;
        for (unsigned j = 0; j < stops.size(); j++)
          if (!(used & (1u << j))) {
            double d = (stops[j].p - p).squaredNorm();
            if (d < distance) {
              distance = d;
              next = j;
            }
          }
        used |= 1u << next;
        p = stops[next].p;
        cost += .12 * sqrt(distance) / k;
      }
      if (cost < best) {
        best = cost;
        win = stops[first].node;
      }
    }
    return win;
  }

  // Plan from the graph node nearest the predicted position that is visible
  // from the vehicle. Fall back to the closest free node if the shell moved.
  void route(V p, V v) {
    p = p.cwiseMax(.01).cwiseMin(high - V::Constant(.01));
    V b = p + (stride == 2 ? .67 : .86) * v + .2 * accel;
    b = b.cwiseMax(.01).cwiseMin(high - V::Constant(.01));
    int start = index((b / step).cast<int>());
    double best = 1e30;
    int root = start;
    for (int x = -2; x <= 2; x++)
      for (int y = -2; y <= 2; y++)
        for (int z = -2; z <= 2; z++) {
          int j = start + x + width * y + plane * z;
          if ((grid[j] & 3) != 1)
            continue;
          V w = point(j);
          double cost = (w - b).squaredNorm();
          if (cost < best && clear(p, w)) {
            best = cost;
            root = j;
          }
        }
    if (best == 1e30) {
      start = index((p / step).cast<int>());
      for (int x = -2; x <= 2; x++)
        for (int y = -2; y <= 2; y++)
          for (int z = -2; z <= 2; z++) {
            int j = start + x + width * y + plane * z;
            if ((grid[j] & 3) != 1)
              continue;
            V w = point(j);
            double cost = (w - p).squaredNorm();
            if (cost < best) {
              best = cost;
              root = j;
            }
          }
      if (best == 1e30) {
        aim = p;
        return;
      }
    }

    // Allow the diagonal of a pinched indoor doorway only when both axial
    // alternatives are blocked. Check its midpoint on the fine lattice.
    int dirs[26] = {1, -1, width, -width, plane, -plane};
    int count = 6, axis[26]{};
    if (stride == 2)
      for (int x = -1; x <= 1; x++)
        for (int y = -1; y <= 1; y++)
          for (int z = -1; z <= 1; z++)
            if (x * x + y * y + z * z == 2) {
              axis[count] = x ? x : y * width;
              dirs[count++] = x + width * y + plane * z;
            }
    queue.clear();
    queue.push_back({root, -1, 0});
    grid[root] |= 4;
    int win = 0, nearby = 0;
    double backup = 1e30;
    stops.clear();
    best = 1e30;
    double range = step * 18;
    V heading = (v + V(cos(yaw), sin(yaw), 0) * .4).normalized();

    // A distance-bounded breadth-first search ranks frontiers by new volume,
    // graph and Euclidean distance, turn cost, altitude and goal persistence.
    for (int i = 0; i < int(queue.size()); i++) {
      auto [id, prev, depth] = queue[i];
      if (depth * step > best + range * 1.7 || i > 120000)
        break;
      bool frontier = false;
      for (int k = 0; k < count; k++) {
        int j = id + dirs[k];
        if (k < 6 && !grid[j])
          frontier = true;
        if ((grid[j] & 7) == 1) {
          if (k >= 6 && ((grid[id + axis[k]] & 3) == 1 || (grid[j - axis[k]] & 3) == 1))
            continue;
          if (stride == 2 && (fine(((point(id) + point(j)) * 2.5).array().round().cast<int>()) & 1))
            continue;
          grid[j] |= 4;
          queue.push_back({j, i, depth + 1});
        }
      }
      if (!frontier)
        continue;
      if (stride == 4) {
        V w = point(id);
        double d = (w - p).norm();
        double score = depth * step + .8 * abs(w.z() - p.z()) - .7 * heading.dot(w - p);
        if (d > 2.5 && score < backup) {
          backup = score;
          nearby = i;
        }
      }
      if (grid[id] & 8)
        continue;
      V w = point(id), dif = w - b;
      double dist = dif.norm();
      if ((w - p).norm() < range * (stride == 2 ? .32 : .54)) {
        grid[id] |= 8;
        continue;
      }
      int gain = 0;
      for (int x = -1; x <= 1; x++)
        for (int y = -1; y <= 1; y++)
          for (int z = -1; z <= 1; z++)
            gain += !grid[id + x + width * y + plane * z];
      double cost = .54 * depth * step + .3 * dist - .069 * gain * range +
                    .32 * std::min(range, (w - goal).norm()) -
                    .65 * range * heading.dot(dif) / (dist + .2) +
                    (stride == 2 ? .35 : 1.45) * abs(dif.z());
      if (stride == 4 && cost < best + 6)
        offer({i, w, cost});
      if (cost < best) {
        best = cost;
        win = i;
      }
    }
    for (auto n : queue)
      grid[n.id] &= ~4;
    if (win)
      win = tour(win);
    else
      win = nearby;
    if (!win) {
      aim = p;
      return;
    }

    // Walk the predecessor chain backwards to find the longest safe shortcut.
    goal = point(queue[win].id);
    aim = point(root);
    for (int i = win; i > 0; i = queue[i].prev) {
      V w = point(queue[i].id);
      if ((w - p).norm() < range * 1.65 && clear(p, w) && clear(b, w) &&
          (v.norm() < .35 || rollout(p, v, accel, w))) {
        aim = w;
        break;
      }
    }
  }
  static V limit(V v, double max) {
    double n = v.norm();
    return n > max ? V(v * (max / n)) : v;
  }
  double jerkMax = 4;

  // Jerk feedback on a lead point p + 2τ v + τ² a. Include a short actuator
  // lag. The jerk bound smooths changes of waypoint without locking yaw.
  V feedback(V p, V v, V a, V g) {
    double tau = vmax > 3 ? .47 : .34;
    V diff = g - p - (2 * tau + .08) * v - (tau * tau + .16 * tau) * a;
    V target = limit(2. * diff, vmax * (stride == 2 ? .985 : .995));
    return limit((target - v - (2 * tau + .08) * a) / (tau * tau), jerkMax);
  }

  // Simulate a candidate for 1.65 s before accepting it at speed.
  bool rollout(V p, V v, V a, V g) {
    if (stride == 4) {
      p += .09 * v + .004 * a;
      v += .09 * a;
    }
    for (int i = 0; i < 22; i++) {
      V j = feedback(p, v, a, g);
      p += .075 * v + .0028 * a;
      v += .075 * a;
      a += .075 * j;
      if (p.cwiseMin(high - p).minCoeff() < .36 || (fine((p * 5).array().round().cast<int>()) & 1))
        return false;
    }
    return true;
  }

  // If new evidence invalidates both shortcuts, try a lattice of evasive
  // aim points with extra braking authority, then brake if none is clear.
  void steer(V p, V v) {
    V old = aim;
    jerkMax = stride == 2 ? 4.2 : 4.;
    route(p, v);
    if (stride == 2 || v.norm() < .35 || rollout(p, v, accel, aim))
      return;
    if (rollout(p, v, accel, old)) {
      aim = old;
      return;
    }
    jerkMax = 7.5;
    V bestAim = p - .2 * v;
    double cost = 1e30;
    for (int x = -1; x <= 1; x++)
      for (int y = -1; y <= 1; y++)
        for (int z = -1; z <= 1; z++) {
          V q = p + .83 * v + 2.4 * V(x, y, z);
          double c = (aim - q).squaredNorm();
          if (c < cost && clear(p, q) && rollout(p, v, accel, q)) {
            bestAim = q;
            cost = c;
          }
        }
    aim = bestAim;
  }
  sim::ControlSetpoint compute(const Obs &o) override {
    V p = o.pos - origin, v = o.vel;
    if (o.scan_updated || o.delta_count || o.ray_count)
      observe(o);
    planned = o.step % 5 == 0;
    if (planned)
      steer(p, v);
    V jerk = feedback(p, v, accel, aim);
    accel = limit(accel + .02 * jerk, o.a_max > 0 ? o.a_max : 4.);
    V look = aim - p;
    double err = look.head<2>().norm() > .5 ? remainder(atan2(look.y(), look.x()) - yaw, 2 * M_PI)
                                            : (stride == 4 ? .6 : 0);
    if (stride == 4) {
      double sweep = .24 + .052 * std::clamp(o.range_max - 18., 0., 12.);
      err += sweep * sin(o.sim_time * 1.18);
    }
    double max = std::min(1.65, o.yaw_rate_max > 0 ? o.yaw_rate_max : 2.);
    rate += std::clamp(std::clamp(2. * err, -max, max) - rate, -.08, .08);
    yaw += .02 * rate;

    // Split thrust between velocity feedback and acceleration feedforward
    // using the public SO(3) tracking gains and a quadratic drag estimate.
    V desired = limit(v + .16 * accel, vmax);
    V thrust = accel + .022 * v.norm() * v - (desired - v).cwiseProduct(V(3.47, 3.47, 4.08));
    return {o.pos, desired, limit(thrust, o.a_max > 0 ? o.a_max : 4.), yaw, rate, true};
  }
};
