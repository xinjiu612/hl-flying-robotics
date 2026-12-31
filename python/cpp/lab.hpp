#pragma once
#include "physics/loop.hpp"
#include "world/world.hpp"
#include <chrono>
#include <memory>
#include <algorithm>

namespace lab {
using namespace sim;
using Buffer = std::vector<float>;
// Pose [xyz, quaternion xyzw, speed]. Time, clearance, policy microseconds and status follow.
struct Session {
  Buffer frame = Buffer(20+4*24+1), geometry, delta;
  std::string family;
  double us = 0;
  int done = 0;
  virtual ~Session() = default;
  virtual void tick() = 0;
  virtual void snapshot() = 0;
  template<class Callback> auto compute(Callback callback) {
    using Clock = std::chrono::steady_clock;
    auto t = Clock::now();
    auto result = callback();
    us = std::chrono::duration<double, std::micro>(Clock::now() - t).count();
    return result;
  }
  void pose(int i, V p, Eigen::Quaterniond q, double speed) {
    if (!p.allFinite() || !q.coeffs().allFinite() || !std::isfinite(speed))
      throw std::runtime_error("Nonfinite vehicle state");
    Eigen::Map<Eigen::Vector3f>(frame.data()+i) = p.cast<float>();
    Eigen::Map<Eigen::Vector4f>(frame.data()+i+3) = q.coeffs().cast<float>();
    frame[i+7] = speed;
  }
  void point(int i, V p) {Eigen::Map<Eigen::Vector3f>(frame.data()+i) = p.cast<float>();}
  void describe(const World& w);
  void vehicle(const FlightState& f,const World& w) {
    pose(0,f.pos,f.quat,f.vel.norm());
    frame[8]=f.sim_time;
    frame[9]=w.distance(f.pos,f.pos)-.25;
    point(12,f.goal);
  }
};
using Instance = std::unique_ptr<Session>;
Instance planner(const Json&),tracking(const Json&),race(const Json&),explore(const Json&);
std::shared_ptr<World> arena(const Json&);
inline FlightState initial(V p,V goal,double yaw) {
  return {p,V::Zero(),V::Zero(),Eigen::Quaterniond(Eigen::AngleAxisd(yaw,V::UnitZ())),V::Zero(),goal};
}
inline void validate(const ControlSetpoint& u) {
  if(!u.valid || !u.des_pos.allFinite() || !u.des_vel.allFinite() || !u.des_acc.allFinite() ||
      !std::isfinite(u.des_yaw+u.des_yaw_dot)) throw std::runtime_error("Invalid policy command");
}
}
