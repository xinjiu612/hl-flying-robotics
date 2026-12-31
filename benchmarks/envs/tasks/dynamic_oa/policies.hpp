#pragma once
#include "interface.hpp"
#include <memory>

namespace dynamic_oa {
struct Controller {
  std::unique_ptr<IDynamicLiDARPolicy> scan;
  std::unique_ptr<IDynamicDepthPolicy> image;
  bool voxelCenters = false;
};
Controller makeController(const std::string &name, unsigned seed, Eigen::Vector3d extent);
}
