#pragma once
#include "world/world.hpp"

namespace obstacle_avoidance {
inline constexpr double goalRadius = .5;
inline bool reached(bool collided, double distance) { return !collided && distance <= goalRadius; }
inline const char *collisionReason(const sim::V &p, const sim::V &size, double radius) {
  const double r = radius + 1e-10;
  if (p.z() <= r)
    return "collision_ground";
  if (p.z() >= size.z() - r)
    return "collision_ceiling";
  if (std::abs(p.x()) >= size.x() / 2 - r || std::abs(p.y()) >= size.y() / 2 - r)
    return "collision_boundary";
  return "collision_obstacle";
}
void selfTest();
} // namespace obstacle_avoidance
