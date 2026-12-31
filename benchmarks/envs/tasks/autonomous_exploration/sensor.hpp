#pragma once
#include "interface.hpp"
#include "world/world.hpp"

namespace sim {
class Scanner {
  const World& world;
  ExplorationSensor mode;
  std::vector<V> dirs;
  std::vector<Evidence> observed;
public:
  std::vector<VoxelDelta> changes;
  std::vector<ExplorationRay> packet;
  Scanner(const World&, ExplorationSensor);
  ExplorationRay cast(V origin, V dir);
  void scan(V origin, Eigen::Quaterniond attitude);
};
}
