#pragma once
#include "protocol/observations.hpp"
#include "plan_env/grid_map.h"
#include <array>
#include <cstdint>

namespace target_tracking {
using sim::ControlSetpoint;
using V = Eigen::Vector3d;
enum class Mode : std::uint8_t { lidar_state, depth_box };

struct TrackEstimate {
  bool valid = false, updated = false;
  double last_hit_s = -1., age_s = -1.;
  V pos = V::Zero(), vel = V::Zero();
  std::array<V, 16> forecast;
  TrackEstimate() { for (auto& p : forecast) p.setZero(); }
};
struct BoxHit {
  bool detected = false;
  double capture_s = -1.;
  std::array<double, 4> uvwh{};
  V bearing_flu = V::Zero(), capture_pos = V::Zero();
  Eigen::Quaterniond capture_quat = Eigen::Quaterniond::Identity();
};
struct TrackingObservation {
  Mode mode = Mode::lidar_state;
  int step = 0;
  double sim_time = 0., dt = .02;
  V pos = V::Zero(), vel = V::Zero(), acc = V::Zero(), omega = V::Zero();
  Eigen::Quaterniond quat = Eigen::Quaterniond::Identity();
  double v_max = 6., a_max = 6., robot_radius = .25, d_des = 3.;
  sim::DepthCameraIntrinsics cam{};
  double sensing_radius = 0.;
  const GridMap* map = nullptr;
  const float* depth_data = nullptr;
  TrackEstimate estimate{};
  BoxHit box{};
};
using ITrackingPolicy = sim::Policy<TrackingObservation>;
} // namespace target_tracking
