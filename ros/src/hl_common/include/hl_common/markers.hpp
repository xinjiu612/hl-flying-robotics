#pragma once
#include <hl_common/types.hpp>
#include <visualization_msgs/MarkerArray.h>

namespace hl {
using Marker = visualization_msgs::Marker;
inline std_msgs::ColorRGBA color(float r,float g,float b,float a=1) {
  std_msgs::ColorRGBA c;
  c.r=r; c.g=g; c.b=b; c.a=a;
  return c;
}
inline Marker marker(const std::string& ns, int id, int type, double scale,
                     std_msgs::ColorRGBA c, ros::Time stamp) {
  Marker m;
  m.header.frame_id="world"; m.header.stamp=stamp;
  m.ns=ns; m.id=id; m.type=type; m.pose.orientation.w=1;
  m.scale.x=m.scale.y=m.scale.z=scale;
  m.color=c;
  return m;
}
inline void attitude(geometry_msgs::Quaternion& out,const Q& q) {
  out.x=q.x(); out.y=q.y(); out.z=q.z(); out.w=q.w();
}
}
