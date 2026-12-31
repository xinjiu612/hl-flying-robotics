"""Recreate the local, ROS-free build tree from the pinned immutable checkout."""
import hashlib,json,re
from pathlib import Path
root=Path('../../third_party/Elastic-Tracker')
src=root/'src/planning'
out=Path('build')
(out/'traj_opt').mkdir(exist_ok=True,parents=True)
def config(s):
    s=s.replace('ros::NodeHandle& nh','const Config& nh').replace('  ros::NodeHandle nh_;','  int code=-999, iterations=0;').replace(' : nh_(nh)','')
    return re.sub(r'nh.getParam\("(\w+)", (\w+)\);',r'\2 = nh.\1;',s)
for f in (src/'traj_opt/include/traj_opt').glob('*'):
    s=f.read_text()
    if f.name=='traj_opt.h':s=config(s.replace('#include <ros/ros.h>','#include "config.hpp"'))
    if f.name=='geoutils.hpp':s=s.replace('const Eigen::Vector3d &r) {','const Eigen::Vector3d &r) const {')
    if f.name=='sdlp.hpp':
        s=s.replace('inline void rand_permutation','inline thread_local std::mt19937_64 gen;\ninline void rand_permutation').replace('  static std::mt19937_64 gen;','').replace('static rand_int rdi','rand_int rdi')
    (out/'traj_opt'/f.name).write_text(s)
s=config((src/'traj_opt/src/traj_opt.cc').read_text())
s=re.sub(r'  std::cout << .*?\n\s*<< "ret: .*?;','  code = ret;',s)
s=s.replace('bool ret;','bool ret = false;').replace('ROS_ERROR("extractVs fail!");','code = -998;')
s=s.replace('return k > 1e3;', 'static_cast<TrajOpt*>(ptrObj)->iterations = k;\n  return k >= 128;')
s=s.replace('if (opt_ret < 0) {','if (opt_ret < 0) {\n    delete[] x_;')
(out/'traj_opt.cc').write_text(s)
s=(src/'planning/include/env/env.hpp').read_text()
s=s[:s.index('  inline void visCorridor')]+s[s.index('  bool rayValid'):]
s=re.sub(r'^.*(?:#include <(?:ros/|sensor_msgs|mapping/|decomp_ros_utils)|ros::Publisher|ros::Time t_start_|hPolyPub_|t_start_ = ros|std::cout|constexpr double MAX_DURATION).*?\n','',s,flags=re.M)
s=config(s).replace('#pragma once','#pragma once\n#include "config.hpp"\n#include "grid_adapter.hpp"')
s=re.sub(r'    double t_cost = .*?    while \(', '    while (',s,flags=re.S).replace(' && t_cost <= MAX_DURATION','')
s=s.replace('1 << 18','8192').replace('visited_nodes_.size() < MAX_MEMORY','visited_nodes_.size() + 6 < MAX_MEMORY')
s=s.replace('p0(i) / mapPtr_->resolution','(p0(i)-mapPtr_->origin(i)) / mapPtr_->resolution')
s=s.replace('std::ceil(p0(i)) - p0(i) : p0(i) - std::floor(p0(i))','(idx0(i)+1)-(p0(i)-mapPtr_->origin(i))/mapPtr_->resolution : (p0(i)-mapPtr_->origin(i))/mapPtr_->resolution-idx0(i)')
s=s.replace('      // find the shortest t_max','      for(int axis=0;axis<3;++axis) if(rayIdx[axis]==idx1[axis]) t_max[axis]=std::numeric_limits<double>::infinity();\n      // find the shortest t_max')
s=s.replace('double lambda = 1 - stop_dist / dr;', 'if (dr==0) { ptr->h=stop_dist+abs(dp.z()); return; }\n      double lambda = 1 - stop_dist / dr;')
s=s.replace('      // generate corridor with idx and next_idx','      if (next_idx==idx) throw std::runtime_error("blocked corridor");')
(out/'env.hpp').write_text(s)
