#include "policies.hpp"
#include "candidate.hpp"

namespace dynamic_oa {
Controller makeController(const std::string &name, unsigned, Eigen::Vector3d) {
#ifdef MODE_LIDAR
  if (name == "dyn_lidar") return {std::make_unique<LiDARPolicy>(), nullptr};
#endif
#ifdef MODE_DEPTH
  if (name == "dyn_depth") return {nullptr, std::make_unique<DepthPolicy>()};
#endif
  throw std::runtime_error("Policy unavailable in this kit: " + name);
}
}
