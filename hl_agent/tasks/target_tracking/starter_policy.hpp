#pragma once
#include "interface.hpp"

class TrackingSeed final : public target_tracking::ITrackingPolicy {
public:
  std::string name() const override { return "hl_lidar"; }
  void reset(const target_tracking::TrackingObservation&) override {}
  sim::ControlSetpoint compute(const target_tracking::TrackingObservation& o) override {
    Eigen::Vector3d forward = o.quat * Eigen::Vector3d::UnitX();
    return {o.pos, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
            std::atan2(forward.y(), forward.x()), 0., true};
  }
};
