#pragma once
#include "protocol/observations.hpp"

namespace dynamic_oa {
using sim::ControlSetpoint;
using sim::DepthCameraIntrinsics;
using DynamicDepthObservation = sim::DepthObservation;

// Borrowed until the next tick. Only rays with a return contribute a point.
// All points are world coordinates at the first visible surface.
struct DynamicLiDARObservation : sim::FlightState {
  double sensing_radius = 7.;
  const Eigen::Vector3d *scan_hits = nullptr;
  std::uint32_t scan_hit_count = 0;
};

using IDynamicLiDARPolicy = sim::Policy<DynamicLiDARObservation>;
using IDynamicDepthPolicy = sim::Policy<DynamicDepthObservation>;
} // namespace dynamic_oa
