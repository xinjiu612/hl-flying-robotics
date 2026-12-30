#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace yopo_native {
class HLPolicy final : public IDepthPolicy {
  using V = Eigen::Vector3d;
  static constexpr int W=128, H=W*W;
  struct Cell {
    int turn, parent;
    float cost;
    bool wall, seen;
    int risk;
  };
  std::vector<Cell> map;
  std::vector<V> path;
  V acc;
  double yaw;

  int id(V p) {
    return int(64.5+2*p.x()) + W*int(64.5+2*p.y()) + H*int(1.5+2*p.z());
  }
  V pos(int i) {
    return V(i%W-64, i/W%W-64, i/H-1)*.5;
  }
  void plan(const DepthObservation &o) {
    int start=id(o.pos), goal=id(o.goal), turn=o.step+1;
    std::priority_queue<std::pair<float,int>> queue;
    queue.emplace(0,start);
    map[start].cost=0;
    map[start].turn=turn;
    path.clear();
    // Keep a reachable prefix if the goal is still cut off.
    int best=start;
    for(int n=0; n<20000 && !queue.empty(); n++) {
      int i=queue.top().second;
      queue.pop();
      if((pos(i)-o.goal).norm()<(pos(best)-o.goal).norm()) best=i;
      if(i==goal) break;
      for(int step : {1,-1,W,-W,W+1,W-1,1-W,-1-W,H,-H}) {
        int j=i+step;
        Cell &c=map[j];
        V p=pos(j);
        if(c.turn==turn || c.risk>=3 || p.z()<.5 || p.z()>14.5 ||
           p.head<2>().cwiseAbs().maxCoeff()>29 || (!c.seen && map[j%H].wall && j!=goal)) continue;
        c.turn=turn;
        c.parent=i;
        c.cost=map[i].cost+c.risk+(abs(step)==H ? 2 : step%W && abs(step)>1 ? 1.4 : 1);
        queue.emplace(-c.cost-3*(p-o.goal).norm(),j);
      }
    }
    for(int i=best; i!=start; i=map[i].parent)
      path.push_back(i==goal ? o.goal : pos(i));
  }
  void observe(const DepthObservation &o) {
    for(int v=o.step%4; v<90; v+=4)
      for(int u=o.step/4%4; u<160; u+=4) {
        V ray=o.quat*V(1,(80-u)/80.,(45-v)/80.);
        double d=o.depth_data[v*160+u];
        for(double t=.3; t<d; t+=.45) {
          V p=o.pos+ray*t;
          if(p.z()<0 || p.z()>15 || p.head<2>().cwiseAbs().maxCoeff()>30) break;
          map[id(p)].seen=true;
        }
        V p=o.pos+ray*d;
        if(d>=20 || p.z()<.08 || p.z()>14.92 || p.head<2>().cwiseAbs().maxCoeff()>30) continue;
        int hit=id(p);
        // The bottom layer stores the projected footprint.
        map[hit%H].wall=true;
        for(int x=-1; x<=1; x++)
          for(int y=-1; y<=1; y++)
            for(int z=-1; z<=1; z++) {
              int &risk=map[hit+x+y*W+z*H].risk;
              risk=std::max(risk,4-x*x-y*y-z*z);
            }
      }
  }
public:
  std::string name() const override { return "hl_depth"; }
  void reset(const DepthObservation &o) override {
    map.assign(35*H,{});
    path.clear();
    acc.setZero();
    V d=o.goal-o.pos;
    yaw=atan2(d.y(),d.x());
  }
  ControlSetpoint compute(const DepthObservation &o) override {
    if(o.depth_updated) observe(o);
    if(o.step%22==0) plan(o);
    V base=o.pos+.23*o.vel, aim=V::Zero();
    for(int j=std::max(0,int(path.size())-20); j<int(path.size()); j++) {
      V d=path[j]-base;
      int steps=ceil(6*d.norm()), n=steps;
      while(n>2 && map[id(base+d*n/steps)].risk<3) n--;
      if(n<=2) {
        aim=d;
        break;
      }
    }
    if(aim.norm()<.1 && o.vel.norm()<.15) {
      int here=id(o.pos);
      for(int step : {1,-1,W,-W,H,-H})
        if(map[here+step].risk>=3) aim+=pos(here)-pos(here+step);
    }
    double error=aim.norm()>.1 ? remainder(atan2(aim.y(),aim.x())-yaw,2*M_PI) : 2;
    double rate=std::clamp(3*error,-1.6,1.6);
    yaw+=.02*rate;
    double speed=std::min(o.v_max*.94,sqrt(.9*o.a_max*aim.norm()));
    if(std::abs(error)>.7) speed=.25;
    V desired=aim.normalized()*speed;
    V delta=desired-o.vel;
    acc+=.25*(delta*std::min(3.6,.69*o.a_max/(delta.norm()+.001))-acc);
    return {o.pos,o.vel,acc,yaw,rate};
  }
};
}

