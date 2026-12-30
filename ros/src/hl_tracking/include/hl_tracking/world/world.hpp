#pragma once
#include "json.hpp"
#include <Eigen/Geometry>
#include <array>
#include <string>
#include <cstdint>

namespace sim {
using V = Eigen::Vector3d;
using I = Eigen::Vector3i;
struct Layer {
  int x, y, z;
  std::vector<uint8_t> bits;
  Layer(int x, int y, int z) : x(x), y(y), z(z), bits(x * y * z) {}
  int index(int i, int j, int k) const { return (k * y + j) * x + i; }
  bool inside(int i, int j, int k) const {
    return unsigned(i) < unsigned(x) && unsigned(j) < unsigned(y) && unsigned(k) < unsigned(z);
  }
  bool at(int i, int j, int k) const { return inside(i, j, k) && bits[index(i, j, k)]; }
};
struct World {
  // Axis-aligned bounding volumes on a regular octree, indexed by level.
  std::vector<Layer> layers;
  std::string fingerprint;
  int count = 0;
  V size;
  V origin() const { return {-size.x() / 2, -size.y() / 2, 0}; }
  V toGrid(V p) const { return (p - origin()) * 10; }
  explicit World(V extent = V(60, 60, 15)) : size(extent) {
    V d = size * 10;
    if (d.minCoeff() < 32 || d.maxCoeff() > 1024 || d.prod() > 150000000 ||
        !d.isApprox(d.array().round().matrix(), 1e-12))
      throw std::runtime_error("Invalid arena dimensions");
    layers.emplace_back(std::lround(d.x()), std::lround(d.y()), std::lround(d.z()));
  }
  V center(int id) const {
    const auto &g = layers.front();
    return origin() + .1 * V(id % g.x + .5, id / g.x % g.y + .5, id / g.x / g.y + .5);
  }
  explicit World(const Json &s, const std::string &tree);
  void fill(int x, int y, int z) {
    Layer &g = layers[0];
    if (g.inside(x, y, z))
      g.bits[g.index(x, y, z)] = 1;
  }
  void build();
  bool connected(const Json &s) const;
  double distance(V a, V b, double limit = 100) const;
  std::vector<int> preview(V near) const;
};
double segmentBox2(const V &a, const V &b, const V &lo, double side);
} // namespace sim
