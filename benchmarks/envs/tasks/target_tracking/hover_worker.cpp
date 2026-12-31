// A fixed IPC fixture isolates the simulator checks from the selected controller.
#include "ipc.hpp"

namespace {
class Hold final : public target_tracking::ITrackingPolicy {
 public:
  std::string name() const override { return "hold"; }
  void reset(const target_tracking::TrackingObservation&) override {}
  sim::ControlSetpoint compute(const target_tracking::TrackingObservation& o) override {
    const Eigen::Vector3d forward = o.quat * Eigen::Vector3d::UnitX();
    return {o.pos, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
            std::atan2(forward.y(), forward.x()), 0., true};
  }
};
}

int main() {
  Hold policy;
  target_tracking::Diagnostics diagnostics;
  return target_tracking::serve(policy, diagnostics);
}
