#pragma once
#include "interface.hpp"
#include <cmath>

namespace dynamic_oa {
class DepthPolicy final : public IDynamicDepthPolicy {
  Eigen::Vector3d start;
  double yaw = 0.;
public:
  std::string name() const override { return "dyn_depth"; }
  void reset(const DynamicDepthObservation &o) override {
    start = o.pos;
    auto d = o.goal - o.pos;
    yaw = std::atan2(d.y(), d.x());
  }
  ControlSetpoint compute(const DynamicDepthObservation &) override {
    return {start, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), yaw};
  }
};
} // namespace dynamic_oa
