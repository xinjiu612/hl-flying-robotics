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
