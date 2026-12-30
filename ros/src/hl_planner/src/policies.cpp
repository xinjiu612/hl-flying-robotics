// Rename only the enclosing namespace at inclusion. Frozen files are byte-identical.
#include <hl_planner/policies/interface.hpp>

namespace lidar_perf { using namespace hl; }
#define ego_native lidar_perf
#include <hl_planner/policies/lidar_perf.hpp>
#undef ego_native

namespace lidar_compact { using namespace hl; }
#define ego_native lidar_compact
#include <hl_planner/policies/lidar_compact.hpp>
#undef ego_native

namespace depth_perf { using namespace hl; }
#define yopo_native depth_perf
#include <hl_planner/policies/depth_perf.hpp>
#undef yopo_native

namespace depth_compact { using namespace hl; }
#define yopo_native depth_compact
#include <hl_planner/policies/depth_compact.hpp>
#undef yopo_native

namespace dynamic_lidar_compact { using namespace hl; }
#define dynamic_oa dynamic_lidar_compact
#include <hl_planner/policies/dynamic_lidar_compact.hpp>
#undef dynamic_oa

namespace dynamic_lidar_perf { using namespace hl; }
#define dynamic_oa dynamic_lidar_perf
#include <hl_planner/policies/dynamic_lidar_perf.hpp>
#undef dynamic_oa

namespace dynamic_depth_perf { using namespace hl; }
#define dynamic_oa dynamic_depth_perf
#include <hl_planner/policies/dynamic_depth_perf.hpp>
#undef dynamic_oa

namespace dynamic_depth_compact { using namespace hl; }
#define dynamic_oa dynamic_depth_compact
#include <hl_planner/policies/dynamic_depth_compact.hpp>
#undef dynamic_oa

std::unique_ptr<hl::IControlPolicy> hl::makePolicy(const std::string& name) {
  if(name=="lidar_perf") return std::make_unique<lidar_perf::HLPolicy>();
  if(name=="lidar_compact") return std::make_unique<lidar_compact::HLPolicy>();
  if(name=="depth_perf") return std::make_unique<depth_perf::HLPolicy>();
  if(name=="depth_compact") return std::make_unique<depth_compact::HLPolicy>();
  if(name=="dynamic_lidar_compact") return std::make_unique<dynamic_lidar_compact::LiDARPolicy>();
  if(name=="dynamic_lidar_perf") return std::make_unique<dynamic_lidar_perf::LiDARPolicy>();
  if(name=="dynamic_depth_perf") return std::make_unique<dynamic_depth_perf::DepthPolicy>();
  if(name=="dynamic_depth_compact") return std::make_unique<dynamic_depth_compact::DepthPolicy>();
  throw std::invalid_argument("unknown policy: "+name);
}
