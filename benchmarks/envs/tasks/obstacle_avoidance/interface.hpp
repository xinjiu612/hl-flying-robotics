#pragma once
#include "protocol/observations.hpp"
#include "plan_env/grid_map.h"

// One reset after the first scan, then compute at 50 Hz. Sensor views are borrowed.
namespace obstacle_avoidance {
using sim::ControlSetpoint;
using sim::DepthCameraIntrinsics;
using sim::DepthObservation;
using sim::LiDARObservation;
using ILiDARPolicy = sim::Policy<LiDARObservation>;
using IDepthPolicy = sim::Policy<DepthObservation>;
} // namespace obstacle_avoidance

// Source compatibility for frozen headers.
namespace ego_native {
using Observation = sim::LiDARObservation;
using IControlPolicy = obstacle_avoidance::ILiDARPolicy;
using GridMapView = GridMap;
using sim::ControlSetpoint;
} // namespace ego_native
namespace yopo_native {
using obstacle_avoidance::IDepthPolicy;
using sim::ControlSetpoint;
using sim::DepthCameraIntrinsics;
using sim::DepthObservation;
} // namespace yopo_native
