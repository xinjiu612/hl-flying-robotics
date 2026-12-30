#pragma once
#include "sensors/dda.hpp"
#include <hl_planner/policies/interface.hpp>
#include <random>

// Use the planner package's single audited copy with its own observation type.
namespace ego_native {
using hl::GridMap;
using hl::Observation;
using hl::ControlSetpoint;
using hl::IControlPolicy;
}
#include <hl_planner/policies/lidar_perf.hpp>

namespace hl {
// World-aligned panoramic rays. The benchmark inserts the center of the
// first 10 cm voxel entered, including an entry face exactly at 7 m.
template<class Accept>
void scan(const sim::World& world, V pos, Accept accept) {
  static const auto beams=[] {
    std::vector<V> rays;
    constexpr double deg=M_PI/180;
    for(int az=0;az<360;az+=2) for(int line=-14;line<=14;++line) {
      double el=line*2.5*deg;
      V d(cos(el)*cos(az*deg),cos(el)*sin(az*deg),sin(el));
      for(int i=0;i<3;++i) if(std::abs(d[i])<1e-14) d[i]=0;
      rays.push_back(d);
    }
    return rays;
  }();
  const V origin=world.toGrid(pos);
  for(const V& d:beams) {
    int id=-1;
    sim::ray(world,origin,d,7.+2e-11,&id);
    if(id>=0) accept(world.center(id));
  }
}

class Evader {
  Bounds bounds;
  std::mt19937 rng;
  GridMap seen;
  ego_native::HLPolicy policy;
  Observation o;
  bool active=false;
  V previous=V::UnitX();
  double closest=INFINITY;
  int stalled=0;

  // Ground truth is used only by the simulator to reject blocked destinations
  // and enforce the target's physical radius. The policy only sees its scans.
  bool free(const sim::World& w,V p,double radius) const {
    if(!bounds.inside(p,radius)) return false;
    I c=w.toGrid(p).cast<int>();
    const auto& layer=w.layers.front();
    int n=std::ceil(radius*10);
    for(int z=c.z()-n;z<=c.z()+n;++z)
      for(int y=c.y()-n;y<=c.y()+n;++y)
        for(int x=c.x()-n;x<=c.x()+n;++x) {
          if(!layer.at(x,y,z)) continue;
          V d=((p-w.center(layer.index(x,y,z))).cwiseAbs().array()-.05).max(0.);
          if(d.squaredNorm()<=radius*radius) return false;
        }
    return true;
  }
  bool choose(const sim::World& w,V p) {
    double span=std::min(16.,.4*bounds.size.head<2>().minCoeff());
    std::uniform_real_distribution<double> angle(-M_PI,M_PI), length(.5*span,span);
    std::uniform_real_distribution<double> height(1.5,std::min(4.5,bounds.high.z()-1.));
    for(int i=0;i<300;++i) {
      double a=angle(rng);
      V dir(cos(a),sin(a),0);
      if(i<100 && dir.dot(previous)<-.45) continue;
      V g=p+length(rng)*dir;
      g.z()=height(rng);
      if(!bounds.inside(g,1.1) || !free(w,g,.85)) continue;
      previous=dir;
      start(p,g);
      ROS_INFO("Agile goal %.2f %.2f %.2f",g.x(),g.y(),g.z());
      return true;
    }
    return false;
  }
  void start(V p,V g) {
    o.pos=p; o.goal=g; o.step=0;
    active=true; stalled=0; closest=INFINITY;
    policy.reset(o);
  }
public:
  // Leave turning room at blind wall corners without closing narrow forest gaps.
  Evader(const Bounds& b,unsigned seed,double speed,bool walls)
      :bounds(b),rng(seed),seen(b,walls?.60:.25) {
    o.map=&seen; o.v_max=speed; o.a_max=5.;
  }
  bool click(const sim::World& w,V p,V g) {
    g.z()=2.;
    if(!free(w,g,.55)) return false;
    start(p,g);
    return true;
  }
  V step(const sim::World& w,V p,bool agile) {
    double distance=(o.goal-p).norm();
    if(agile && (!active || distance<.85 || stalled>150)) {
      if(!choose(w,p)) { active=false; o.vel.setZero(); return p; }
      distance=(o.goal-p).norm();
    }
    if(!active) return p;
    if(!agile && distance<.08 && o.vel.norm()<.45) {
      active=false; o.vel.setZero(); return o.goal;
    }
    if(distance<closest-.10) {closest=distance;stalled=0;} else ++stalled;
    scan(w,p,[this](const V& q){seen.insert(q);});
    o.pos=p;
    o.acc=policy.compute(o).acceleration;
    ++o.step; o.sim_time+=.02;
    if(!o.acc.allFinite()) throw std::runtime_error("nonfinite evader acceleration");
    V next=o.vel+.02*o.acc;
    next/=std::max(1.,next.norm()/o.v_max);
    V q=p+.01*(o.vel+next);
    if(!free(w,q,.25)) {
      o.vel.setZero(); active=false;
      ROS_WARN("Target motion stopped at obstacle clearance limit");
      return p;
    }
    o.vel=next;
    return q;
  }
};
}
