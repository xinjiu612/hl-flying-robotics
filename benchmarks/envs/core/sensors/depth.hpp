#pragma once
#include "world/world.hpp"
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>
namespace sim {
using Frame = std::array<float, 160 * 90>;
// A persistent pool renders independent strips. It is idle during policy calls.
class Camera {
  std::vector<std::thread> workers;
  std::mutex lock;
  std::condition_variable run, done;
  int generation = 0, active = 0;
  bool quitting = false;
  std::atomic<int> row{0};
  const World *world = nullptr;
  V p;
  Eigen::Matrix3d R;
  Frame frame;
  void loop();
  void work();

public:
  explicit Camera(int threads);
  ~Camera();
  const Frame &render(const World &w, V pos, Eigen::Matrix3d rot);
};

void testDepth();
} // namespace sim
