#pragma once
#include "interface.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace dynamic_oa {

// A receding-horizon arc planner. Persistent state is local to one flight.
class LiDARPolicy final : public IDynamicLiDARPolicy {
  using Scan = DynamicLiDARObservation;
  using XY = Eigen::Vector2d;
  using Vec = Eigen::Vector3d;
  struct Track { XY center, velocity; };

  Vec command;
  XY axis, preferred, filtered;
  double yaw, turn, length;
  XY plan[11];
  std::vector<Track> history;
  std::vector<std::array<float, 200>> grid =
      std::vector<std::array<float, 200>>(200);

  // Compare separated azimuth samples near the horizon. A chord has two
  // possible centers. Counterclockwise scan order selects the far one.
  // Reject if the middle return misses the 40 cm circle by over 7 mm.
  std::vector<Track> track(const Scan &o) {
    std::vector<Track> visible;
    XY first(90, 90), middle = first;
    for (unsigned j = 0; j < o.scan_hit_count; ++j) {
      Vec hit = o.scan_hits[j];
      if (std::abs(hit.z() - o.pos.z()) > .04) continue;
      XY p = hit.head<2>(), chord = p - first;
      if ((p - middle).norm() <= .09) continue;
      double d2 = chord.squaredNorm();
      if (d2 > .029 && d2 < .63) {
        XY center = .5 * (p + first) +
                    std::sqrt(.16 / d2 - .25) * XY(chord.y(), -chord.x());
        if (std::abs((center - middle).norm() - .4) < .007 &&
            (visible.empty() || (center - visible.back().center).norm() > .15)) {
          XY velocity = XY::Zero();
          for (const auto &old : history)
            if ((center - old.center).norm() < .10)
              velocity = 33 * (center - old.center) + .34 * old.velocity;
          visible.push_back({center, velocity});
        }
      }
      first = middle;
      middle = p;
    }
    history = visible;
    for (auto &m : visible) m.center -= o.pos.head<2>();
    return visible;
  }

  // Relative XY, six cells per meter. Keep room for the inflation stencil.
  static int cell(double x) { return std::clamp(int(100.5 + 6 * x), 6, 193); }

public:
  std::string name() const override { return "arc"; }

  void reset(const Scan &o) override {
    axis = (o.goal - o.pos).head<2>().normalized();
    yaw = std::atan2(axis.y(), axis.x());
    length = (o.goal - o.pos).head<2>().norm();

    // Check both launch sectors. Commit to one broad bend at takeoff.
    double best = -1;
    for (int i = 0; i < 32; ++i) {
      double angle = (1.41 + .04 * (i / 2 - 7)) * (i % 2 ? 1 : -1);
      XY dir = Eigen::Rotation2Dd(angle) * axis;
      double score = 2.5 - 4 * std::abs(std::abs(angle) - 1.41);
      for (unsigned j = 0; j < o.scan_hit_count; j += 2) {
        Vec delta = o.scan_hits[j] - o.pos;
        XY p = delta.head<2>();
        double along = dir.dot(p);
        if (std::abs(delta.z()) < .75 && along > 0)
          score = std::min(score, std::abs(p.x() * dir.y() - p.y() * dir.x()) + .035 * along);
      }
      if (score > best) {
        best = score;
        turn = std::copysign(.99, angle);
      }
    }
    history.clear();
    command.setZero();
    preferred.setZero();
    filtered.setZero();
    for (auto &p : plan) p.setZero();
  }

  ControlSetpoint compute(const Scan &o) override {
    XY v = o.vel.head<2>(), goal = (o.goal - o.pos).head<2>();
    bool fast = o.v_max > 7, low = o.v_max < 5;
    double speed = v.norm(), cruise = o.v_max * .955;
    double lag = fast ? .135 : .11;
    double z = o.pos.z();
    auto height = [&](double distance) {
      return o.goal.z() - std::max(0., o.goal.z() - 1.5) *
             std::clamp((distance / cruise - 1.35) * .75, 0., 1.);
    };
    auto movers = track(o);

    // Keep all relevant returns in the grid, even unconfirmed columns.
    // Follow the expected ascent toward the goal through the point cloud.
    for (auto &row : grid) row.fill(0);
    for (unsigned j = 0; j < o.scan_hit_count; ++j) {
      Vec e = o.scan_hits[j] - o.pos;
      int x = cell(e.x()), y = cell(e.y());
      double predicted = height((goal - e.head<2>()).norm());
      double blend = std::min(1., e.head<2>().norm() / cruise);
      if (std::abs(o.scan_hits[j].z() - (z + blend * (predicted - z))) > .55 ||
          grid[x][y] >= 100) continue;
      for (int a = -6; a <= 6; ++a)
        for (int b = -6; b <= 6; ++b) {
          int q = a * a + b * b;
          float risk = float(q < 9 ? 100 - .7 * q : q < 15 ? 16 - q : (38 - q) * .009);
          grid[x + a][y + b] = std::max(grid[x + a][y + b], risk);
        }
    }

    // Rotate the goal bearing by the tangent-chord angle. In the lowest
    // speed tier, pull inward on long detours to preserve time for arrival.
    auto reference = [&](XY q) -> XY {
      double d = q.norm(), r = std::clamp(turn * d / length, -.967, .967);
      if (low)
        r *= std::clamp(1. - .3 * ((d + (q - length * axis).norm()) / length - 1.5), .3, 1.);
      return (std::sqrt(1 - r * r) * q + r * XY(-q.y(), q.x())) * (cruise / std::max(.2, d));
    };
    XY h = reference(goal) / cruise, normal(-h.y(), h.x());

    // At low speed, favor a visible way out of a pocket. Remember the
    // chosen direction so neighboring free sectors do not alternate.
    bool escape = !fast && speed < (low ? 1.75 : 2.65) && o.sim_time > 2.3;
    XY steer = h;
    double high = -1e8;
    for (int i = -30; i <= 30; ++i) {
      XY e = Eigen::Rotation2Dd(i * (escape ? .1 : .085)) * h;
      double t = 0;
      for (; t < 5.8; t += .22) {
        XY p = e * t;
        if (grid[cell(p.x())][cell(p.y())] > 1) break;
      }
      double score = t * (escape ? (low ? 2.3 : 3.) : 1.) + 1.7 * e.dot(h) +
                     2.3 * e.dot(preferred) + .28 * e.dot(v) + .65 * e.dot(goal.normalized());
      if (score > high) {
        high = score;
        steer = e;
      }
    }
    preferred += .06 * (steer - preferred);
    double mix = std::clamp(1.66 - speed * .36 - std::max(0., 2.5 - o.sim_time), 0., 1.) *
                 std::clamp((goal.norm() - 1.3) / 1.2, 0., 1.);
    if (escape)
      mix = std::clamp((goal.norm() - (low ? 2.4 : 1.6)) * (low ? .6 : .45), 0., 1.);
    XY offset = mix * cruise * (steer - h);

    // Shift the previous two-second plan by one control tick. Evaluate it,
    // then deterministic acceleration perturbations and new feedback paths.
    XY acc = command.head<2>() - .0217 * speed * v;
    for (int i = 0; i < 10; ++i) plan[i] += .1 * (plan[i + 1] - plan[i]);
    XY winner[10];
    double best = 1e9;
    for (int i = 0; i < 125; ++i) {
      double angle = 2.4 * i;
      XY e = std::cos(angle) * h + std::sin(angle) * normal;
      XY p = lag * v, u = v + lag * acc, a = acc, trial[10];
      for (auto &k : trial) k.setZero();
      double cost = 0;
      for (int j = 0; j < 10; ++j) {
        XY desired = plan[j];
        if (i >= 70)
          desired = (reference(goal - p) + offset - u) * 1.8 -
                    normal * (2 * turn * cruise * cruise / length) + e * (.25 * (i - 70));
        else if (i)
          desired += e * ((i % 8) * .34 + .09) * (i < 34 ? 1 : (j < 4 ? 1 : -.7));
        desired *= std::min(1., (o.a_max - .5) / (desired.norm() + 1e-8));
        XY da = desired - a;
        da *= std::min(1., 1.45 / (da.norm() + 1e-8));
        cost += .21 * da.squaredNorm();
        trial[j] = a + da;
        for (int k = 0; k < 4; ++k) {
          p += .05 * u + .00125 * a;
          u += .05 * a;
          a += .25 * da;
          XY world = o.pos.head<2>() + p;
          if (world.cwiseAbs().maxCoeff() > 29.1) cost += 100;
          if (p.cwiseAbs().maxCoeff() < o.sensing_radius + .5)
            cost += grid[cell(p.x())][cell(p.y())] * (1 - .065 * j);
        }
        // Limit extrapolation at patrol reversals and retain a soft buffer.
        double tau = .2 * (j + 1);
        for (const auto &m : movers) {
          double d2 = (p - m.center - m.velocity * std::min(.82, tau)).squaredNorm();
          cost += std::max(0., 1.5 - d2) * 22 / (1 + j * .4) + std::max(0., 5. - d2) * .65;
        }
        double dist = (goal - p).norm();
        if (dist < .45 + .14 * u.norm() && (goal - p).dot(u) < .10 * u.squaredNorm()) {
          double miss = (goal - p).dot(XY(-u.y(), u.x())) / (u.norm() + .01);
          cost += 50 * miss * miss;
          break;
        }
        cost += .068 * (reference(goal - p) + offset - u).squaredNorm() + .014 * a.squaredNorm();
        if (cost > best) break;
      }
      if (cost < best) {
        best = cost;
        std::copy_n(trial, 10, winner);
      }
    }
    std::copy_n(winner, 10, plan);
    plan[10] = plan[9];

    // Compensate drag, filter horizontal demand and slew-limit all axes.
    // Freeze yaw at the launch bearing to avoid camera spin on fly-through.
    XY raw = plan[0] + .0217 * speed * v;
    filtered += (fast ? .245 : .34) * (raw - filtered);
    Vec target(filtered.x(), filtered.y(), 2.1 * (height(goal.norm()) - z) - 2.6 * o.vel.z());
    Vec step = target - command;
    command += step * std::min(.115, .15 / (step.norm() + 1e-8));
    return {o.pos, o.vel, command, yaw};
  }
};
} // namespace dynamic_oa
