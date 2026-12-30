#pragma once
// EGO map_generator RandomMapGenerateCylinder, adapted to a bounded, seeded
// voxel sink. The pillars variant uses the original square post footprint.
#include <Eigen/Core>
#include <random>
#include <vector>

namespace map_generator {
template <typename Sink>
void RandomMapGenerateCylinder(Eigen::Vector3d size, Eigen::Vector3d start,
                               int seed, double density, bool pillars, Sink put) {
  std::default_random_engine eng(seed);
  std::uniform_real_distribution<double> rand_x(-size.x()/2+.7, size.x()/2-.7);
  std::uniform_real_distribution<double> rand_y(-size.y()/2+.7, size.y()/2-.7);
  std::uniform_real_distribution<double> rand_w(.5, .94);
  std::uniform_real_distribution<double> rand_h(.44*size.z(), .94*size.z());
  std::uniform_real_distribution<double> rand_inf(.75, 1.25);
  const double resolution = .1;
  std::vector<Eigen::Vector2d> obs_position;
  const int count = std::round(size.x()*size.y()*density*(pillars ? .052 : .085));
  for (int tries = 0; tries < count*100 && int(obs_position.size()) < count; ++tries) {
    double x = rand_x(eng), y = rand_y(eng);
    const double w = rand_w(eng), inf = rand_inf(eng);
    const Eigen::Vector2d center(x,y);
    if ((center-start.head<2>()).norm() < 2.4) continue;
    bool crowded = false;
    for (const auto &p : obs_position)
      if ((center-p).norm() < 1.85) { crowded = true; break; }
    if (crowded) continue;
    obs_position.push_back(center);
    x = floor(x/resolution)*resolution + resolution/2;
    y = floor(y/resolution)*resolution + resolution/2;
    const double radius = w*inf/2;
    const int half = ceil(radius/resolution);
    const int heiNum = ceil((pillars ? size.z() : rand_h(eng))/resolution);
    for (int r=-half; r<=half; ++r)
      for (int s=-half; s<=half; ++s) {
        double px=x+r*resolution, py=y+s*resolution;
        if (!pillars && std::hypot(px-x,py-y)>radius) continue;
        for (int t=0; t<heiNum; ++t) put(px,py,(t+.5)*resolution);
      }
  }
}
}  // namespace map_generator
