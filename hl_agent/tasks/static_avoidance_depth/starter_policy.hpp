#pragma once
#include "interface.hpp"

namespace yopo_native {
// Minimal hover command implementing the original kit API. Replace in the sandbox.
class HLPolicy final : public IDepthPolicy {
  Eigen::Vector3d start;
  double yaw = 0;
public:
  std::string name() const override { return "hl_depth"; }
  void reset(const DepthObservation &o) override {
    start = o.pos;
    auto d = o.goal - o.pos;
    yaw = std::atan2(d.y(), d.x());
  }
  ControlSetpoint compute(const DepthObservation &) override {
    return {start, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), yaw};
  }
};
} // namespace yopo_native
