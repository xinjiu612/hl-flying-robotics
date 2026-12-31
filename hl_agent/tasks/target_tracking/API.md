# Target tracking interface

Implement `TrackingSeed` exactly as declared by the starter. Use SI units.
Setpoints run at 50 Hz. World z is up. Sensor pointers are borrowed for one call.
The read-only grid supports getOrigin(), getMapSize(), getResolution(), isInMap(p), isOccupied(p), isInflatedOccupied(p), localGridPatch(p, half) and raycast(p, direction, limit).

The shared protocol may declare additional sensors. Only the observation passed to your starter is available.

```cpp
#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstdint>
#include <string>

class GridMap;

namespace sim {

struct DepthCameraIntrinsics {
  int width = 160;
  int height = 90;
  double fx = 80.0;
  double fy = 80.0;
  double cx = 80.0;
  double cy = 45.0;
  double max_depth = 20.0; // meters
};

struct FlightState {
  Eigen::Vector3d pos;     // world position (m)
  Eigen::Vector3d vel;     // world velocity (m/s)
  Eigen::Vector3d acc;     // world acceleration (m/s^2)
  Eigen::Quaterniond quat; // body-to-world attitude (FLU frame: +X forward, +Y left, +Z up)
  Eigen::Vector3d omega;   // body angular velocity (rad/s)
  Eigen::Vector3d goal;    // global target position (m)
  double sim_time = 0.0;   // elapsed simulation time (s)
  int step = 0;            // 50 Hz control step index

  // Scenario limits & geometry
  double v_max = 6.0;         // m/s
  double a_max = 6.0;         // m/s^2
  double robot_radius = 0.25; // m
};

struct LiDARObservation : FlightState {
  double sensing_radius = 7.;
  const GridMap *map = nullptr;
};

struct DepthObservation : FlightState {
  // Forward pinhole depth image: row-major [height * width] float32 in meters, clamped to [0,
  // max_depth]. Pixel (u, v) has camera-frame ray dir = normalize(1, -(u-cx)/fx, -(v-cy)/fy). Depth
  // value is camera-frame +X distance to the first hit surface (max_depth if no hit). NOTE: NO
  // external 3D map is provided. The policy may maintain its own internal history/memory across
  // steps.
  const float *depth_data = nullptr;
  DepthCameraIntrinsics cam;
  bool depth_updated = true; // true on frames where a new depth image is rendered
};

// Output-A: 50 Hz desired setpoint fed directly into SO3Control + 6-DoF Quadrotor
struct ControlSetpoint {
  Eigen::Vector3d des_pos;
  Eigen::Vector3d des_vel;
  Eigen::Vector3d des_acc;
  double des_yaw = 0.0;
  double des_yaw_dot = 0.0;
  bool valid = true;
};

template <class Observation> class Policy {
public:
  virtual ~Policy() = default;
  virtual std::string name() const = 0;
  virtual void reset(const Observation &initial) = 0;
  virtual ControlSetpoint compute(const Observation &obs) = 0;
};
} // namespace sim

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
```
