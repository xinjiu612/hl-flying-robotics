# Exploration LiDAR interface

Implement `ExplorationPolicy` exactly as declared by the starter. Use SI units.
Setpoints run at 50 Hz. World z is up. Sensor pointers are borrowed for one call.
The reset observation contains the first scan. The following compute call at step zero has no new scan. Index x + nx * (y + ny * z) in unsigned 64-bit arithmetic. Rays and deltas are borrowed only until return.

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
#include <cstdint>

namespace sim {
enum class ExplorationSensor : std::uint8_t { Depth = 0, Lidar = 1 };
enum class Evidence : std::uint8_t { Unknown = 0, Free = 1, Occupied = 2 };

struct VoxelDelta {
  std::uint32_t id;
  Evidence state;
};
struct ExplorationRay {
  Eigen::Vector3d unit_world;
  double range_m;            // Euclidean return or clipped miss distance
  bool hit;                  // a solid return, never just the box limit
};
struct ExplorationObservation {
  Eigen::Vector3d pos, vel, acc;    // world coordinates, SI
  Eigen::Quaterniond quat;        // body FLU to world
  Eigen::Vector3d omega;          // body rates, rad/s
  Eigen::Vector3d box_min, box_max;
  Eigen::Vector3i dims;
  double sim_time, horizon_s, resolution, robot_radius;
  double v_max, a_max, yaw_rate_max, range_max;
  std::uint32_t step, scan_id;
  ExplorationSensor sensor;
  bool scan_updated;
  const ExplorationRay* rays;
  std::uint32_t ray_count;
  const VoxelDelta* delta;
  std::uint32_t delta_count;
};
using IExplorationPolicy = Policy<ExplorationObservation>;
}  // namespace sim
```
