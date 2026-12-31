// Exercise the actual bridge and both policies without loading a truth map.
#include "lidar_scan.hpp"
#include <iostream>

int main() {
  using V = Eigen::Vector3d;
  for (auto name : {"cave", "garage", "factory"}) {
    auto o = sim::lidarProfile(name);
    sim::LidarScan scan(o.dims);
    const std::uint64_t x = o.dims.x(), y = o.dims.y(), cells = x * y * o.dims.z();
    if (name == std::string("cave") && cells != 3046863600ULL)
      throw std::runtime_error("Unexpected cave dimensions");
    std::size_t expected = 0;
    for (std::uint64_t id : {0ULL, 2147483647ULL, 2147483648ULL, cells - 1ULL}) {
      if (id >= cells) continue;
      const V p(id % x + .25, id / x % y + .25, id / x / y + .25);
      scan.carve(p, V(.1,0,0));
      scan.carve(p, V(.1,0,0));
      if (scan.changes.size() != ++expected || scan.changes.back().id != id ||
          scan.changes.back().state != sim::Evidence::Occupied)
        throw std::runtime_error("Lost, duplicate or truncated delta");
    }
    o.pos = (o.box_min + o.box_max) / 2;
    o.vel.setZero(); o.acc.setZero(); o.omega.setZero();
    o.quat = Eigen::Quaterniond::Identity();
    for (auto variant : {"lidar_perf", "lidar_compact"}) {
      auto policy = sim::lidarPolicy(variant);
      o.step = o.scan_id = 0;
      o.sim_time = 0;
      o.scan_updated = true;
      o.delta = scan.changes.data();
      o.delta_count = scan.changes.size();
      policy->reset(o);
      o.delta = nullptr;
      o.delta_count = 0;
      for (; o.step < 10; ++o.step) {
        o.scan_updated = o.step == 5;
        o.scan_id = o.step / 5;
        o.sim_time = o.step / 50.;
        auto u = policy->compute(o);
        if (!u.valid || !u.des_pos.allFinite() || !u.des_vel.allFinite() ||
            !u.des_acc.allFinite() || !std::isfinite(u.des_yaw + u.des_yaw_dot))
          throw std::runtime_error("Invalid setpoint");
      }
      std::cout << "PASS " << name << " " << variant
                << " max id " << scan.changes.back().id << std::endl;
    }
  }
  if (!sim::LidarScan({3500,3500,500}).raysOnly())
    throw std::runtime_error("Oversized grid did not select rays");
}
