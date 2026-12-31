#pragma once
#include "interface.hpp"
#include <cmath>

namespace dynamic_oa {
class LiDARPolicy final : public IDynamicLiDARPolicy {
  Eigen::Vector3d start;
  double yaw = 0.;
public:
  std::string name() const override { return "dyn_lidar"; }
  void reset(const DynamicLiDARObservation &o) override {
    start = o.pos;
    auto d = o.goal - o.pos;
    yaw = std::atan2(d.y(), d.x());
  }
  ControlSetpoint compute(const DynamicLiDARObservation &) override {
    return {start, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), yaw};
  }
};
} // namespace dynamic_oa
