#pragma once
#include "interface.hpp"

namespace ego_native {
// Minimal hover command implementing the original kit API. Replace in the sandbox.
class HLPolicy final : public IControlPolicy {
  Eigen::Vector3d start;
  double yaw = 0;
public:
  std::string name() const override { return "hl_lidar"; }
  void reset(const Observation &o) override {
    start = o.pos;
    auto d = o.goal - o.pos;
    yaw = std::atan2(d.y(), d.x());
  }
  ControlSetpoint compute(const Observation &) override {
    return {start, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), yaw};
  }
};
} // namespace ego_native
