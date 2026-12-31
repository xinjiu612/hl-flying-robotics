#pragma once
#include "interface.hpp"

namespace obstacle_avoidance {
struct LiDARAgent {
  std::unique_ptr<ILiDARPolicy> policy;
  std::unique_ptr<GridMap> owned;
  GridMap *grid;
};
LiDARAgent makeLiDAR(const std::string &name, const LiDARObservation &init, unsigned seed);
std::unique_ptr<IDepthPolicy> makeDepth(const std::string &name);
} // namespace obstacle_avoidance
