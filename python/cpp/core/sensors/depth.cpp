#include "dda.hpp"
#include "depth.hpp"
#include <iostream>

namespace sim {
Camera::Camera(int threads) {
  for (int i = 1; i < threads; ++i)
    workers.emplace_back([this] { loop(); });
}
Camera::~Camera() {
  {
    std::lock_guard<std::mutex> guard(lock);
    quitting = true;
  }
  run.notify_all();
  for (auto &t : workers)
    t.join();
}
void Camera::loop() {
  int gen = 0;
  std::unique_lock<std::mutex> guard(lock);
  for (;;) {
    run.wait(guard, [&] { return gen != generation || quitting; });
    if (quitting)
      return;
    gen = generation;
    guard.unlock();
    work();
    guard.lock();
    if (!--active)
      done.notify_one();
  }
}
void Camera::work() {
  for (;;) {
    int v = row.fetch_add(1, std::memory_order_relaxed);
    if (v >= 90)
      break;
    V base = R.col(0) + ((45 - v) / 80.) * R.col(2);
    for (int u = 0; u < 160; ++u)
      frame[v * 160 + u] = ray(*world, p, base + ((80 - u) / 80.) * R.col(1));
  }
}
const Frame &Camera::render(const World &w, V pos, Eigen::Matrix3d rot) {
  std::unique_lock<std::mutex> guard(lock);
  world = &w;
  p = w.toGrid(pos);
  R = rot;
  active = workers.size();
  row = 0;
  ++generation;
  guard.unlock();
  run.notify_all();
  work();
  guard.lock();
  done.wait(guard, [&] { return active == 0; });
  return frame;
}

void testDepth() {
  World w;
  // Asymmetric test fixture viewed along +Y (yaw=90°): panel only left of centre.
  for (int x = 240; x < 300; x++)
    for (int z = 0; z < 150; z++)
      w.fill(x, 350, z);
  w.build();
  V pos(.03, .07, 2.04);
  Eigen::Matrix3d R;
  R << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  Camera camera(4);
  auto &img = camera.render(w, pos, R);
  auto check = [](bool ok) {
    if (!ok)
      throw std::runtime_error("Sensor/judge selftest failed");
  };
  for (int v = 0; v < 90; v++)
    for (int u = 0; u < 160; u++) {
      double y = (80 - u) / 80., z = (45 - v) / 80.;
      double t = z == 0 ? 20. : std::min(20., (z > 0 ? 15 - pos.z() : -pos.z()) / z);
      double wall = 5 - pos.y(), x = pos.x() - y * wall;
      if (x >= -6 && x < 0)
        t = std::min(t, wall);
      check(std::abs(img[160 * v + u] - t) < 2e-6);
    }
  check(std::abs(segmentBox2({-1, -.2, 0}, {2, -.2, 0}, V::Zero(), 1) - .04) < 1e-9);
  check(std::abs(w.distance({-2, 4, 2}, {-2, 6, 2})) < 1e-12);
  check(std::abs(w.distance({-2, 4, 2}, {-2, 4.75, 2}) - .25) < 1e-9);
  auto &up = camera.render(w, {0, 0, 14}, Eigen::Matrix3d::Identity());
  check(std::abs(up[80] - 80. / 45) < 2e-6);
  // Independent normalized-ray slab intersections at non-axis-aligned poses.
  for (double yaw : {-2.71, -.65, .84, 1.75, 2.22}) {
    R = (Eigen::AngleAxisd(yaw, V::UnitZ()) * Eigen::AngleAxisd(-.29, V::UnitY()) *
         Eigen::AngleAxisd(.18, V::UnitX()))
            .toRotationMatrix();
    const auto &view = camera.render(w, pos, R);
    for (int v = 0; v < 90; v++)
      for (int u = 0; u < 160; u++) {
        V d = R * V(1, (80 - u) / 80., (45 - v) / 80.).normalized();
        auto slab = [&](V lo, V hi) {
          V a = (lo - pos).cwiseQuotient(d), b = (hi - pos).cwiseQuotient(d);
          return std::pair<double, double>(a.cwiseMin(b).maxCoeff(), a.cwiseMax(b).minCoeff());
        };
        auto [entry, exit] = slab({-6, 5, 0}, {0, 5.1, 15});
        double t = slab(w.origin(), {30, 30, 15}).second;
        if (entry >= 0 && entry < exit)
          t = std::min(t, entry);
        double optical = std::min(20., (t * d).dot(R.col(0)));
        check(std::abs(view[v * 160 + u] - optical) < 2e-6);
      }
  }
  std::cout << "PASS 86400 FLU pixel checks incl. roll/pitch/yaw, miss/floor/ceiling, swept sphere"
            << std::endl;
}
} // namespace sim
