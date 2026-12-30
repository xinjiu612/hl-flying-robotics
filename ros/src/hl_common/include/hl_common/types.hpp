#pragma once
#include <Eigen/Geometry>
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <geometry_msgs/Point.h>
#include <algorithm>
#include <vector>

namespace hl {
using V = Eigen::Vector3d;
using I = Eigen::Vector3i;
using Q = Eigen::Quaterniond;
using Cloud = sensor_msgs::PointCloud2;
template<class T> V vec(const T& p) { return V(p.x,p.y,p.z); }
template<class T> void set(T& p, const V& v) { p.x=v.x(); p.y=v.y(); p.z=v.z(); }
inline geometry_msgs::Point point(const V& p) {
  geometry_msgs::Point result;
  set(result,p);
  return result;
}
inline V readVec(ros::NodeHandle& n, const std::string& key, V def) {
  if (!n.hasParam(key)) return def;
  std::vector<double> v;
  if (!n.getParam(key,v) || v.size()!=3 || !V(v.data()).allFinite())
    throw std::invalid_argument(key+" must be an array of three finite numbers");
  return V(v.data());
}
struct Bounds {
  V size, low, high;
  explicit Bounds(ros::NodeHandle& n) : size(readVec(n,"map_size",{40,40,8})) {
    if ((size.array()<V(6,6,3).array()).any() ||
        (size.array()>V(56,56,14).array()).any())
      throw std::invalid_argument("map_size outside frozen policy domains");
    size=(size*10).array().round()*.1;
    low=V(-size.x()/2,-size.y()/2,0);
    high=low+size;
  }
  bool inside(const V& p, double margin=0) const {
    return (p.array()>=low.array()+margin).all() && (p.array()<high.array()-margin).all();
  }
  V clamp(const V& p, double margin) const {
    return p.cwiseMax(low+V::Constant(margin)).cwiseMin(high-V::Constant(margin));
  }
};
inline Cloud cloud(const std::vector<V>& points, ros::Time stamp) {
  Cloud out;
  out.header.frame_id="world"; out.header.stamp=stamp; out.height=1; out.is_dense=true;
  sensor_msgs::PointCloud2Modifier mod(out);
  mod.setPointCloud2FieldsByString(1,"xyz");
  mod.resize(points.size());
  if (!points.empty()) {
    sensor_msgs::PointCloud2Iterator<float> xyz(out,"x");
    for (const auto& p:points) {
      xyz[0]=p.x(); xyz[1]=p.y(); xyz[2]=p.z(); ++xyz;
    }
  }
  return out;
}
} // namespace hl
