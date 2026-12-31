#pragma once
#include "interface.hpp"
#include "plan_manage/planner_manager.h"
namespace ego_native {
using Clock = std::chrono::steady_clock;
inline double elapsed(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
class EgoPolicy final : public obstacle_avoidance::ILiDARPolicy {
  ego_planner::EGOPlannerManager mgr;
  double horizon = 7.5;
  double yaw = 0;
  bool retryNew = false, retryCurrent = false;
  bool active = false, braking = false;
  Vec hold;

public:
  std::vector<double> replans;
  int fails = 0;
  GridMap &map() { return *mgr.grid_map_; }
  std::string name() const override { return "ego_official"; }
  void setup(const Observation &o) {
    horizon = std::max(7.5, 1.5 * o.sensing_radius);
    ros::NodeHandle nh;
    nh.params = {{"grid_map/obstacles_inflation", o.robot_radius},
                 {"manager/max_vel", o.v_max},
                 {"manager/max_acc", o.a_max},
                 {"manager/max_jerk", 4},
                 {"manager/feasibility_tolerance", .05},
                 {"manager/control_points_distance", .4},
                 {"manager/planning_horizon", horizon},
                 {"optimization/lambda_smooth", 1},
                 {"optimization/lambda_collision", .5},
                 {"optimization/lambda_feasibility", .1},
                 {"optimization/lambda_fitness", 1},
                 {"optimization/dist0", .5},
                 {"optimization/max_vel", o.v_max},
                 {"optimization/max_acc", o.a_max}};
    mgr.initPlanModules(nh);
  }
  void reset(const Observation &o) override {
    active = braking = false;
    retryNew = retryCurrent = false;
    yaw = std::atan2(o.goal.y() - o.pos.y(), o.goal.x() - o.pos.x());
    hold = o.pos;
    fails = 0;
    replans.clear();
    if ((o.goal - o.pos).norm() > .5)
      mgr.planGlobalTraj(o.pos, o.vel, o.acc, o.goal, Vec::Zero(), Vec::Zero());
  }
  // ego_replan_fsm.cpp getLocalTarget and planFromCurrentTraj.
  bool plan(const Observation &o, Vec p, Vec v, Vec a, bool reuse) {
    // GEN_NEW_TRAJ makes one attempt per tick. REPLAN_TRAJ tries all three initializers.
    for (int i = reuse ? 0 : (retryNew ? 2 : 1); i < 3; ++i) {
      auto &g = mgr.global_data_;
      double best = 1e9, progress = g.last_progress_time_;
      Vec goal = o.goal, vel = Vec::Zero();
      for (double t = progress; t < g.global_duration_; t += horizon / 20 / o.v_max) {
        Vec pt = g.getPosition(t);
        double dist = (pt - p).norm();
        if (dist < best) {
          best = dist;
          progress = t;
        }
        if (dist >= horizon) {
          goal = pt;
          g.last_progress_time_ = progress;
          if ((goal - o.goal).norm() >= o.v_max * o.v_max / (2 * o.a_max))
            vel = g.getVelocity(t);
          break;
        }
      }
      auto start = Clock::now();
      bool ok = mgr.reboundReplan(p, v, a, goal, vel, i != 0, i == 2);
      replans.push_back(elapsed(start));
      if (ok)
        return true;
      ++fails;
      if (!reuse)
        break;
    }
    return false;
  }
  ControlSetpoint compute(const Observation &o) override {
    ros::now_s = o.sim_time;
    if (braking) {
      if (o.vel.norm() >= .1)
        return {hold, Vec::Zero(), Vec::Zero(), yaw};
      braking = false;
    }
    auto &l = mgr.local_data_;
    double t = active ? o.sim_time - l.start_time_.s : 0;
    bool reuse = active && t < l.duration_ - .01;
    Vec p = o.pos, v = o.vel, a = Vec::Zero();
    double hazard = INFINITY;
    if (reuse) {
      p = l.position_traj_.evaluateDeBoorT(t);
      v = l.velocity_traj_.evaluateDeBoorT(t);
      a = l.acceleration_traj_.evaluateDeBoorT(t);
      double end = t < l.duration_ * 2 / 3 ? l.duration_ * 2 / 3 : l.duration_;
      for (double u = t; u < end; u += .01)
        if (map().getInflateOccupancy(l.position_traj_.evaluateDeBoorT(u))) {
          hazard = u - t;
          break;
        }
    }
    if (!reuse || retryCurrent || std::isfinite(hazard) ||
        ((p - l.start_pos_).norm() >= 1.5 && (o.goal - p).norm() >= 2)) {
      if (plan(o, p, v, a, reuse)) {
        retryCurrent = retryNew = false;
        active = true;
        t = 0;
      } else {
        retryCurrent = reuse && hazard >= 1.;
        retryNew = !active;
        if (!retryCurrent) {
          if (active) {
            hold = o.pos;
            mgr.EmergencyStop(hold);
            braking = true;
          }
          active = false;
        }
      }
    }
    if (!active)
      return {hold, Vec::Zero(), Vec::Zero(), yaw};
    p = l.position_traj_.evaluateDeBoorT(t);
    v = l.velocity_traj_.evaluateDeBoorT(t);
    a = l.acceleration_traj_.evaluateDeBoorT(t);
    Vec ahead = l.position_traj_.evaluateDeBoorT(std::min(t + 1., l.duration_)) - p;
    double dy = ahead.head<2>().norm() > .1
                    ? std::remainder(std::atan2(ahead.y(), ahead.x()) - yaw, 2 * M_PI)
                    : 0;
    dy = std::clamp(dy, -M_PI * .02, M_PI * .02);
    yaw += dy;
    return {p, v, a, yaw, dy / .02};
  }
};
} // namespace ego_native
