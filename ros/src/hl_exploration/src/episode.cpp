#include "episode.hpp"
#include <algorithm>
#include <chrono>
#include <queue>
#include <utility>
#include <array>
#include <vector>

// Each audited header exports the same class. Give them distinct enclosing
// namespaces after loading their dependencies, preserving the frozen bytes.
namespace lidar_perf {
#include "policies/lidar_perf.hpp"
}
namespace lidar_compact {
#include "policies/lidar_compact.hpp"
}
namespace depth_perf {
#include "policies/depth_perf.hpp"
}
namespace depth_compact {
#include "policies/depth_compact.hpp"
}

namespace sim {
Episode::Episode(const std::string& name, const std::string& family, uint32_t seed, int rotation)
    : world(V(4,4,4)) {
  if (name=="lidar_perf") policy=std::make_unique<lidar_perf::ExplorationPolicy>();
  else if (name=="lidar_compact") policy=std::make_unique<lidar_compact::ExplorationPolicy>();
  else if (name=="depth_perf") policy=std::make_unique<depth_perf::ExplorationPolicy>();
  else if (name=="depth_compact") policy=std::make_unique<depth_compact::ExplorationPolicy>();
  else throw std::invalid_argument("Unknown exploration policy " + name);
  mode=name.find("depth")!=std::string::npos ? ExplorationSensor::Depth : ExplorationSensor::Lidar;

  for (;; ++retry) {
    auto s=generate(family,seed,rotation,retry);
    world=layout(s);
    state.pos=s["start"].vec();
    yaw=s["start_yaw"].num();
    horizon=s["max_time_s"].num();
    try {
      reachable=std::make_unique<Reachable>(world,state.pos);
      validate(s,world,*reachable);
      break;
    } catch (const std::runtime_error&) {
      if (retry==127) throw;
    }
  }
  state.vel.setZero(); state.acc.setZero(); state.omega.setZero(); state.goal.setZero();
  state.quat=Eigen::AngleAxisd(yaw,V::UnitZ());
  state.v_max=2; state.a_max=3;
  flight=std::make_unique<Flight>(state);
  scanner=std::make_unique<Scanner>(world,mode);
  obs.box_min=world.origin(); obs.box_max=obs.box_min+world.size;
  obs.dims=(world.size*10).array().round().cast<int>();
  obs.horizon_s=horizon; obs.resolution=.1; obs.robot_radius=.25;
  obs.v_max=2; obs.a_max=3; obs.yaw_rate_max=1.57; obs.range_max=7; obs.sensor=mode;
  observe(true);
  policy->reset(obs);
  observe(false); // compute(step=0) must not consume reset's scan twice
}

void Episode::observe(bool scan) {
  obs.pos=state.pos; obs.quat=state.quat; obs.vel=state.vel;
  obs.acc=state.acc; obs.omega=state.omega;
  obs.step=state.step; obs.sim_time=state.sim_time; obs.scan_id=state.step/5;
  obs.scan_updated=scan;
  obs.rays=nullptr; obs.delta=nullptr; obs.ray_count=obs.delta_count=0;
  if (!scan) return;
  ++scans;
  scanner->scan(state.pos,state.quat);
  obs.ray_count=scanner->packet.size(); obs.rays=scanner->packet.data();
  obs.delta_count=scanner->changes.size();
  if (obs.delta_count) obs.delta=scanner->changes.data();
  for (auto d : scanner->changes)
    if (d.state==Evidence::Free) seen+=reachable->mask[d.id];
  if (t90<0 && 100LL*seen>=90LL*reachable->count) t90=state.sim_time;
  if (100LL*seen>=95LL*reachable->count) {
    t95=state.sim_time;
    status="success";
  } else if (state.sim_time>=horizon) status="timeout";
}

void Episode::guard(ControlSetpoint& u) {
  if (!u.valid || !u.des_pos.allFinite() || !u.des_vel.allFinite() || !u.des_acc.allFinite() ||
      !std::isfinite(u.des_yaw) || !std::isfinite(u.des_yaw_dot))
    throw std::runtime_error("Invalid policy setpoint");
  auto clip=[](V v, double limit) -> V {
    double n=v.stableNorm();
    if (n<=limit) return v;
    return v*(limit/n);
  };
  u.des_pos=state.pos+clip(u.des_pos-state.pos,.5);
  u.des_vel=clip(u.des_vel,2);
  u.des_acc=clip(u.des_acc,3);
  yaw+=std::clamp(std::remainder(u.des_yaw-yaw,2*M_PI),-.0314,.0314);
  u.des_yaw=yaw;
  u.des_yaw_dot=std::clamp(u.des_yaw_dot,-1.57,1.57);
}

void Episode::advance() {
  if (finished()) return;
  using Clock=std::chrono::steady_clock;
  auto before=Clock::now();
  auto u=policy->compute(obs);
  // Peak over the five callbacks since the previous scan includes the planning tick.
  double ms=std::chrono::duration<double,std::milli>(Clock::now()-before).count();
  compute_ms=state.step%5==0 ? ms : std::max(compute_ms,ms);
  guard(u);
  flight->control(u,state);
  for (int k=1; k<=10; ++k) {
    V from=state.pos;
    flight->step(state,.002);
    state.sim_time=(10*state.step+k)/500.;
    if (!state.pos.allFinite() || !state.quat.coeffs().allFinite())
      throw std::runtime_error("Invalid dynamics state");
    // Same post-step sampling as the benchmark. Exclude the initial state.
    if (substeps) jerk_integral+=(state.acc-previous_acc).squaredNorm()/.002;
    previous_acc=state.acc;
    omega_xy_sq+=state.omega.head<2>().squaredNorm();
    ++substeps;
    length+=(state.pos-from).norm();
    if (world.distance(from,state.pos,.250001)<=.250000001) {
      status="collision";
      return;
    }
  }
  ++state.step;
  observe(state.step%5==0);
}
} // namespace sim
