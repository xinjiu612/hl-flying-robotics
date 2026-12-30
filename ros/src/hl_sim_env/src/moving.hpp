#pragma once
#include <hl_common/markers.hpp>
#include <random>

namespace hl {
class Moving {
  struct Mover {V p,v;};
  std::vector<Mover> movers;
  bool cylinders=false;
  ros::Publisher pub;
  const Bounds& box;
  static constexpr double radius=.40;
public:
  Moving(ros::NodeHandle& n,const Bounds& b):box(b) {
    if(!n.param("dynamic_obstacles",false)) return;
    auto shape=n.param<std::string>("dynamic_shape","cylinders");
    if(shape!="cylinders" && shape!="spheres")
      throw std::invalid_argument("dynamic_shape must be cylinders or spheres");
    cylinders=shape=="cylinders";
    int count=n.param("num_dynamic",10);
    double speed=n.param("dyn_speed",1.5);
    if(count<1 || count>500 || !(speed>0 && speed<=30))
      throw std::invalid_argument("invalid obstacle count or speed");
    V start=readVec(n,"start_pos",{0,0,2});
    std::mt19937 generator(n.param("seed",42));
    std::uniform_real_distribution<double> rand(0.,1.);
    for(int i=0;i<count;++i) {
      V p;
      do {
        for(int j=0;j<3;++j) p[j]=box.low[j]+radius+(box.size[j]-2*radius)*rand(generator);
        p.z()=std::clamp(start.z()+2*rand(generator)-.8,.5,box.high.z()-.5);
      } while((cylinders ? (p-start).head<2>().norm() : (p-start).norm())<2.);
      double angle=rand(generator)*2*M_PI;
      V direction(cos(angle),sin(angle),0);
      // One cross-traffic patrol initially visible to both instruments.
      if(!i && box.inside(start+V(4.5,-1.6,0),radius)) {
        p=start+V(4.5,-1.6,0); direction=V::UnitY();
      }
      if(cylinders) p.z()=box.size.z()/2;
      movers.push_back({p,speed*direction});
    }
    pub=n.advertise<visualization_msgs::MarkerArray>("/hl_sim/dynamic_obstacles",2);
  }
  void update(ros::Time stamp) {
    if(movers.empty()) return;
    visualization_msgs::MarkerArray array;
    int id=0;
    for(auto& b:movers) {
      auto body=marker("patrol",id++,cylinders?Marker::CYLINDER:Marker::SPHERE,2*radius,color(1,.12,.035),stamp);
      if(cylinders) body.scale.z=box.size.z();
      body.pose.position=point(b.p); array.markers.push_back(body);
      auto arrow=marker("patrol",id++,Marker::ARROW,.085,color(1,.53,.04),stamp);
      arrow.scale.y=.19; arrow.scale.z=.25;
      arrow.points={point(b.p),point(b.p+b.v)};
      array.markers.push_back(arrow);
    }
    pub.publish(array);
  }
  // Split each 20 ms patrol step at wall reflections. On each piece the
  // relative XY position is affine, so project the origin onto its chord.
  double advance(const V& previous,const V& current) {
    constexpr double dt=.02;
    double best=INFINITY;
    for(auto& b:movers) {
      double t=0;
      while(t<dt) {
        double end=dt;
        int wall=-1;
        for(int k=0;k<2;++k) if(b.v[k]!=0) {
          double edge=b.v[k]>0 ? box.high[k]-radius : box.low[k]+radius;
          double hit=t+std::max(0.,(edge-b.p[k])/b.v[k]);
          if(hit<end) {end=hit;wall=k;}
        }
        V a=previous+(current-previous)*(t/dt)-b.p;
        b.p+=(end-t)*b.v;
        V d=previous+(current-previous)*(end/dt)-b.p-a;
        if(cylinders) a.z()=d.z()=0;
        double len2=d.squaredNorm();
        double u=len2>0 ? std::clamp(-a.dot(d)/len2,0.,1.) : 0.;
        best=std::min(best,(a+u*d).norm()-radius-.25);
        if(wall>=0) b.v[wall]*=-1;
        t=end;
      }
    }
    return best;
  }
  double clearance(const V& p) const {
    double best=INFINITY;
    for(const auto& b:movers) {
      V d=p-b.p;
      if(cylinders) d.z()=0;
      best=std::min(best,d.norm()-radius-.25);
    }
    return best;
  }
  double intersect(const V& origin,const V& d,double limit) const {
    // Sensors are inside the arena. A ray leaving through floor/ceiling
    // cannot re-enter. Keep the unnormalized FLU optical-depth parameter.
    double a=cylinders ? d.head<2>().squaredNorm() : d.squaredNorm();
    for(const auto& b:movers) {
      V q=b.p-origin;
      if(cylinders) q.z()=0;
      double h=q.dot(d),c=q.squaredNorm()-radius*radius;
      if(c<=0) return 0;
      if(h<=0) continue;
      double disc=h*h-a*c;
      if(disc < -1e-14*a*q.squaredNorm()) continue;
      double t=c/(h+std::sqrt(std::max(0.,disc)));
      double z=origin.z()+t*d.z();
      if(!cylinders || (z>=0 && z<=box.size.z())) limit=std::min(limit,t);
    }
    return limit;
  }
};
}
