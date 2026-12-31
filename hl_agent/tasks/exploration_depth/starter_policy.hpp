#pragma once
#include "interface.hpp"
class ExplorationPolicy final : public sim::IExplorationPolicy {
  Eigen::Vector3d position_;
  double yaw_=0;
public:
  std::string name() const override {return "ExplorationSeed";}
  void reset(const sim::ExplorationObservation& o) override {
    position_=o.pos;
    const auto R=o.quat.toRotationMatrix();
    yaw_=std::atan2(R(1,0),R(0,0));
  }
  sim::ControlSetpoint compute(const sim::ExplorationObservation&) override {
    return {position_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), yaw_, 0, true};
  }
};
