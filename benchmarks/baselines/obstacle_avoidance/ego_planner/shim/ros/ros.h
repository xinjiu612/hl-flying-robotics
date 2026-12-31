#pragma once
#include <Eigen/Dense>
#include <memory>
#include <map>
#include <string>
#include <random>
#include <iostream>
#include <chrono>
#define ROS_INFO(...) ((void)0)
#define ROS_WARN(...) ((void)0)
#define ROS_ERROR(...) ((void)0)
namespace ros {
inline constexpr bool verbose = false;
inline thread_local double now_s = 0;
inline thread_local std::minstd_rand rng;
struct Duration {
  double s = 0;
  double toSec() const { return s; }
  Duration operator+(Duration b) const { return {s + b.s}; }
};
struct Time {
  double s = 0;
  static Time now() { return {now_s}; }
  Duration operator-(Time b) const { return {s - b.s}; }
};
struct NodeHandle {
  std::map<std::string, double> params;
  template <class T, class U> void param(std::string k, T &t, U def) const {
    t = params.count(k) ? params.at(k) : def;
  }
  double get(std::string k, double def) const {
    double t;
    param(k, t, def);
    return t;
  }
};
} // namespace ros
namespace visualization_msgs {
struct Marker {};
} // namespace visualization_msgs
struct PlanningVisualization {
  using Ptr = std::shared_ptr<PlanningVisualization>;
};
