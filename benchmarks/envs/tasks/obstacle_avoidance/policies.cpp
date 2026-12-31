#include "policies.hpp"
#ifdef HAVE_EGO
#include "fsm.hpp"
#endif

#include "candidate.hpp"

namespace obstacle_avoidance {
LiDARAgent makeLiDAR(const std::string &name, const LiDARObservation &init, unsigned seed) {
#ifdef HAVE_EGO
  if (name == "ego") {
    ros::now_s = 0;
    ros::rng.seed(seed);
    auto ego = std::make_unique<ego_native::EgoPolicy>();
    ego->setup(init);
    GridMap *map = &ego->map();
    return {std::move(ego), nullptr, map};
  }
#else
  (void)init;
  (void)seed;
#endif
  std::unique_ptr<ILiDARPolicy> p;
#ifdef MODE_LIDAR
  if (name == "hl_lidar")
    p = std::make_unique<ego_native::HLPolicy>();
#endif
  if (!p)
    throw std::runtime_error("Unavailable LiDAR policy: " + name);
  auto map = std::make_unique<GridMap>();
  auto *view = map.get();
  return {std::move(p), std::move(map), view};
}
std::unique_ptr<IDepthPolicy> makeDepth(const std::string &name) {
#ifdef MODE_DEPTH
  if (name == "hl_depth")
    return std::make_unique<yopo_native::HLPolicy>();
#endif
  throw std::runtime_error("Unavailable depth policy: " + name);
}
} // namespace obstacle_avoidance
