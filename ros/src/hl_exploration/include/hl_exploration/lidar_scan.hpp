#pragma once
#include "interface.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

// Load common dependencies before isolating the two frozen class names.
namespace lidar_perf {
#include "policies/lidar_perf.hpp"
}
namespace lidar_compact {
#include "policies/lidar_compact.hpp"
}

namespace sim {
inline std::unique_ptr<IExplorationPolicy> lidarPolicy(const std::string& name) {
  if (name == "lidar_perf") return std::make_unique<lidar_perf::ExplorationPolicy>();
  if (name == "lidar_compact") return std::make_unique<lidar_compact::ExplorationPolicy>();
  throw std::invalid_argument("Expected lidar_perf or lidar_compact");
}

// World-frame limits and sensor settings used by the EPIC simulator.
inline ExplorationObservation lidarProfile(const std::string& name) {
  ExplorationObservation o{};
  o.sensor = ExplorationSensor::Lidar;
  o.resolution = .1;
  o.horizon_s = 180;
  o.robot_radius = .2;
  o.yaw_rate_max = 4;
  o.v_max = 4;
  if (name == "cave") {
    o.box_min = {-48.1, -206, -7.1};
    o.box_max = {176, 124, 34.1};
    o.range_max = 16;
  } else if (name == "garage") {
    o.box_min = {-10, -6, -.2};
    o.box_max = {182, 150.2, 3.8};
    o.range_max = 18;
  } else if (name == "factory") {
    o.box_min = {-16, -27, .8};
    o.box_max = {13, 26, 4};
    o.range_max = 30;
    o.v_max = 5;
  } else throw std::invalid_argument("Expected cave, garage or factory");
  o.dims = ((o.box_max-o.box_min)/o.resolution).array().round().cast<int>();
  return o;
}

// One bit per observed voxel, allocated in pages. Delta IDs are x-fast uint32.
// Choose a rays-only stream before the first scan if the box exceeds that domain.
class LidarScan {
  using I = Eigen::Vector3i;
  using V = Eigen::Vector3d;
  using Page = std::array<std::uint64_t,64>;
  I dims;
  std::vector<std::unique_ptr<Page>> pages;
  void touch(I cell, bool hit) {
    const std::uint64_t id = cell.x() + std::uint64_t(dims.x()) *
        (cell.y() + std::uint64_t(dims.y()) * cell.z());
    auto& page = pages.at(id >> 12);
    if (!page) page = std::make_unique<Page>();
    auto& word = (*page)[(id >> 6) & 63];
    const auto bit = std::uint64_t{1} << (id & 63);
    if (word & bit) return;
    word |= bit;
    changes.push_back({static_cast<std::uint32_t>(id), hit ? Evidence::Occupied : Evidence::Free});
  }
public:
  std::vector<VoxelDelta> changes;
  explicit LidarScan(I dimensions) : dims(dimensions) {
    if (dims.minCoeff() <= 0 || dims.maxCoeff() > 100000)
      throw std::invalid_argument("Invalid LiDAR grid");
    const auto cells = std::uint64_t(dims.x()) * dims.y() * dims.z();
    if (cells <= (std::uint64_t{1} << 32)) pages.resize((cells+4095)/4096);
  }
  bool raysOnly() const { return pages.empty(); }

  // Traverse a hit ray in grid coordinates. A corner crossing advances all tied axes.
  void carve(V p, V delta) {
    if (raysOnly()) return;
    V end = p + delta;
    double enter = 0, leave = 1;
    for (int k=0; k<3; ++k) {
      if (std::abs(delta[k]) < 1e-13) {
        if (p[k] < 0 || p[k] >= dims[k]) return;
        continue;
      }
      const double a = -p[k]/delta[k], b = (dims[k]-p[k])/delta[k];
      enter = std::max(enter,std::min(a,b));
      leave = std::min(leave,std::max(a,b));
    }
    if (enter >= leave) return;
    if (enter > 0) {
      p += delta * (enter+1e-10);
      delta = end-p;
    }
    I cell = p.array().floor().cast<int>(), target = end.array().floor().cast<int>(), step;
    V next, stride;
    for (int k=0; k<3; ++k) {
      step[k] = delta[k]<0 ? -1 : 1;
      stride[k] = std::abs(delta[k])<1e-13 ? 1e30 : 1/std::abs(delta[k]);
      next[k] = std::abs(cell[k]+(step[k]>0)-p[k])*stride[k];
    }
    while ((cell.array()>=0).all() && (cell.array()<dims.array()).all()) {
      if (cell == target) { touch(cell,true); return; }
      const double t = next.minCoeff();
      if (t>1+1e-9) return;
      if (t>1e-12) touch(cell,false);
      for (int k=0; k<3; ++k) if (next[k]<=t+1e-11) {
        cell[k]+=step[k];
        next[k]+=stride[k];
      }
    }
  }
};
} // namespace sim
