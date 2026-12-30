#pragma once
#include <memory>
#include "raycast.h"
using Vec = Eigen::Vector3d;
using Idx = Eigen::Vector3i;
class GridMap {
  Vec origin, size;
  Idx dims;
  double res, radius, obstacleInflation = -1;
  std::vector<unsigned char> occupancy_buffer_, occupancy_buffer_inflate_;

public:
  using Ptr = std::shared_ptr<GridMap>;
  template <class Parameters> void initMap(Parameters &nh) {
    nh.param("grid_map/obstacles_inflation", obstacleInflation, -1.);
  }
  void configure(Vec s, double r, double rad) {
    size = s;
    origin = Vec(-s.x() / 2, -s.y() / 2, 0);
    res = r;
    radius = rad;
    dims = (size / r).array().ceil().cast<int>();
    occupancy_buffer_.assign(dims.prod(), 0);
    occupancy_buffer_inflate_ = occupancy_buffer_;
  }
  double getResolution() const { return res; }
  Vec getOrigin() const { return origin; }
  Vec getMapSize() const { return size; }
  Idx index(Vec p) const { return ((p - origin) / res).array().floor().cast<int>(); }
  Vec center(Idx i) const { return origin + res * (i.cast<double>().array() + .5).matrix(); }
  bool isInMap(Vec p) const {
    return (p.array() >= origin.array()).all() && (p.array() < (origin + size).array()).all();
  }
  bool inside(Idx i) const { return (i.array() >= 0).all() && (i.array() < dims.array()).all(); }
  int addr(Idx i) const { return (i.x() * dims.y() + i.y()) * dims.z() + i.z(); }
  int getInflateOccupancy(Vec p) const {
    if (!isInMap(p))
      return -1;
    // The physical flight envelope is independent of obstacle inflation.
    if ((p - origin).minCoeff() <= radius || (origin + size - p).minCoeff() <= radius)
      return 1;
    return occupancy_buffer_inflate_[addr(index(p))];
  }
  bool isInflatedOccupied(Vec p) const { return getInflateOccupancy(p) != 0; }
  bool isOccupied(Vec p) const { return !isInMap(p) || occupancy_buffer_[addr(index(p))]; }
  void inflateMap(Idx i) {
    if (occupancy_buffer_[addr(i)])
      return;
    occupancy_buffer_[addr(i)] = 1;
    int n = std::ceil((obstacleInflation < 0 ? radius : obstacleInflation) / res);
    for (int x = -n; x <= n; x++)
      for (int y = -n; y <= n; y++)
        for (int z = -n; z <= n; z++) {
          Idx j = i + Idx(x, y, z);
          if (inside(j))
            occupancy_buffer_inflate_[addr(j)] = 1;
        }
  }
  std::vector<Vec> localGridPatch(Vec p, Vec half) const {
    std::vector<Vec> out;
    Idx a = index(p - half).cwiseMax(0), b = index(p + half).cwiseMin(dims - Idx::Ones());
    for (int x = a.x(); x <= b.x(); x++)
      for (int y = a.y(); y <= b.y(); y++)
        for (int z = a.z(); z <= b.z(); z++) {
          Idx i(x, y, z);
          if (occupancy_buffer_[addr(i)])
            out.push_back(center(i));
        }
    return out;
  }
  double raycast(Vec p, Vec dir, double limit) const {
    if (!isInMap(p) || isOccupied(p) || limit <= 0)
      return 0;
    for (int k = 0; k < 3; k++)
      if (dir[k] != 0) {
        double edge = origin[k] + (dir[k] > 0 ? size[k] : 0);
        limit = std::min(limit, (edge - p[k]) * dir.norm() / dir[k]);
      }
    if (dir.isZero())
      return limit;
    dir.normalize();
    RayCaster ray;
    Vec cell;
    ray.setInput((p - origin) / res, (p + dir * limit - origin) / res);
    bool more;
    do {
      more = ray.step(cell);
      Idx i = cell.cast<int>();
      if (!inside(i) || occupancy_buffer_[addr(i)]) {
        double entry = 0;
        for (int k = 0; k < 3; k++)
          if (dir[k] != 0)
            entry = std::max(entry, (origin[k] + res * (cell[k] + (dir[k] < 0)) - p[k]) / dir[k]);
        return std::min(limit, entry);
      }
    } while (more);
    return limit;
  }
};
