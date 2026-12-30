#pragma once
#include "layouts.hpp"
#include "sensor.hpp"
#include "physics/loop.hpp"
#include <memory>

namespace sim {
// Own the world and scanner for the whole episode. A reset constructs a new
// instance, including all policy, motor and ray-carving state.
class Episode {
  std::unique_ptr<IExplorationPolicy> policy;
  std::unique_ptr<Flight> flight;
  ExplorationObservation obs{};
  double yaw = 0, jerk_integral = 0, omega_xy_sq = 0;
  V previous_acc = V::Zero();
  int substeps = 0;
  void observe(bool scan);
  void guard(ControlSetpoint& cmd);
public:
  World world;
  std::unique_ptr<Reachable> reachable;
  std::unique_ptr<Scanner> scanner;
  FlightState state;
  ExplorationSensor mode;
  double horizon = 0, length = 0, t90 = -1, t95 = -1, compute_ms = 0;
  int seen = 0, scans = 0, retry = 0;
  std::string status = "running";
  Episode(const std::string& name, const std::string& family, uint32_t seed, int rotation);
  void advance();
  double jerkRms() const { return substeps ? std::sqrt(jerk_integral/state.sim_time) : 0; }
  double omegaXYRms() const { return substeps ? std::sqrt(omega_xy_sq/substeps) : 0; }
  double coverage() const { return double(seen) / reachable->count; }
  bool finished() const { return status != "running"; }
};
} // namespace sim
