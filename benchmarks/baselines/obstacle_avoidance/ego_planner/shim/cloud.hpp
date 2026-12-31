#pragma once
#include <vector>
namespace pcl {
struct PointXYZ {
  float x, y, z;
};
template <class T> struct PointCloud {
  std::vector<T> points;
  int width = 0, height = 1;
  bool is_dense = true;
  void push_back(T p) { points.push_back(p); }
};
} // namespace pcl
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
