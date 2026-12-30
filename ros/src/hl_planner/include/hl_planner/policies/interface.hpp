#pragma once
#include <hl_planner/grid.hpp>
#include <memory>
#include <string>

namespace hl {
struct Observation {
  V pos=V::Zero(), vel=V::Zero(), goal=V::Zero();
  Q quat=Q::Identity();
  V acc=V::Zero();
  double sim_time=0., robot_radius=.25;
  const V* scan_hits=nullptr;
  std::uint32_t scan_hit_count=0;
  int step=0;
  double v_max=4., a_max=5., sensing_radius=7.;
  const GridMap* map=nullptr;
  const float* depth_data=nullptr;
  bool depth_updated=false;
};
using DepthObservation=Observation;
using DynamicDepthObservation=Observation;
using DynamicLiDARObservation=Observation;
struct ControlSetpoint {
  V position, velocity, acceleration;
  double yaw=0, yaw_dot=0;
};
struct IControlPolicy {
  virtual ~IControlPolicy()=default;
  virtual std::string name() const=0;
  virtual void reset(const Observation&)=0;
  virtual ControlSetpoint compute(const Observation&)=0;
};
using IDepthPolicy=IControlPolicy;
using IDynamicDepthPolicy=IControlPolicy;
using IDynamicLiDARPolicy=IControlPolicy;
std::unique_ptr<IControlPolicy> makePolicy(const std::string& name);
} // namespace hl
