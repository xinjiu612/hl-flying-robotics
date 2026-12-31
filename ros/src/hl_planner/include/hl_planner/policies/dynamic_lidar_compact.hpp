#pragma once
#include "interface.hpp"
#include <vector>
namespace dynamic_oa {
using V=Eigen::Vector2d;
using O=DynamicLiDARObservation;
class LiDARPolicy final: public IDynamicLiDARPolicy {
 struct Hit {V p,v; double r;V lo,hi;double run;};
 std::vector<Hit> last;
 double yaw;
 std::vector<V> trail;
public:
 std::string name()const override{return "dyn_lidar";}
 void reset(const O&o)override{
  last.clear();trail.clear();
  V d=(o.quat*Eigen::Vector3d::UnitX()).head<2>();
  yaw=atan2(d.y(),d.x());
 }
 ControlSetpoint compute(const O&o) override{
  V p=o.pos.head<2>(),v=o.vel.head<2>(),g=o.goal.head<2>()-p;
  // Nearest slab return per bearing.
  V h[182];
  bool seen[182]={};
  for(unsigned i=0;i<o.scan_hit_count;i++){
   auto x=o.scan_hits[i];
   if(abs(x.z()-o.pos.z())>.55)continue;
   V d=x.head<2>()-p;
   int j=(270+lround(atan2(d.y(),d.x())*90/M_PI))%180;
   if(seen[j]&&(h[j]-p).squaredNorm()<d.squaredNorm())continue;
   h[j]=x.head<2>();seen[j]=true;
  }
  for(int j=0;j<2;j++)if((seen[180+j]=seen[j]))h[180+j]=h[j];
  // Recover circle centers and observed patrol extents.
  std::vector<Hit> obs;
  for(int i=0;i<180;i++)if(seen[i]){
   if(seen[i+1]&&seen[i+2]){
    V d=h[i+2]-h[i];
    double q=d.squaredNorm();
    if(q>0&&q<.64){
     V c=h[i]+d*.5+V(d.y(),-d.x())*sqrt(.16/q-.25);
     if(abs((c-h[i+1]).norm()-.4)<1e-5){
      V u=V::Zero(),lo=c,hi=c;
      for(const auto &x:last)if(x.r&&(x.p-c).norm()<.09){
       u=50*(c-x.p);lo=x.lo;hi=x.hi;
       if((c-hi).norm()>(lo-hi).norm())lo=c;
       if((c-lo).norm()>(lo-hi).norm())hi=c;
      }
      double run=std::max(0.,std::max((lo-c).dot(u),(hi-c).dot(u))/(u.squaredNorm()+1e-6)-.025);
      obs.push_back({c,u,.4,lo,hi,run});
      while(i<179&&seen[i+1]&&abs((c-h[i+1]).norm()-.4)<1e-5)i++;
      continue;
     }
    }
   }
   obs.push_back({h[i],V::Zero(),0,h[i],h[i],0});
  }
  last=obs;
  if(o.step%15==0)trail.push_back(p);
  // Prefer the less crowded side of a visible crossing.
  V side(-g.y(),g.x());
  side.normalize();
  double bias=0;
  for(auto &x:obs)if(x.r)
   bias+=std::clamp((p-x.p).dot(side),-1.,1.)/(1+(p-x.p).squaredNorm()/16);
  double best=-1e9,A=.89*o.a_max,S=std::min(5.3,o.v_max);
  V cmd=V::Zero();
  // Roll out velocity transitions against possible reversals.
  for(int j=0;j<=144;j++){
   double b=atan2(g.y(),g.x())+j*M_PI/24;
   V u=S*(1-j/48*.34)*V(cos(b),sin(b));
   V a=u-v;
   double t=std::max(a.norm()/A,.21);
   a/=t;
   double risk=0,sum=0;
   V z=V::Zero();
   for(int k=1;k<=(g.squaredNorm()<16?13:16);k++){
    double s=k*.08,b=s-.07,w=std::min(b,t);
    z=s*v+a*w*(b-w*.5);
    double cost=0;
    for(const auto &x:obs){
     V d=p+z-x.p-s*x.v;
     double l=d.squaredNorm();
     if(x.r){
      V near=p+z-x.p;
      double t=near.dot(x.v)/(x.v.squaredNorm()+1e-6);
      double e=(near-std::clamp(t,2*std::min(x.run,s)-s,s)*x.v).norm()+.16*s;
      l=std::min(l,e*e);
     }
     if(l<2.56){
      double gap=sqrt(l)-x.r-(x.r?.26:.10);
      cost=std::max(cost,(std::max(0.,.95-gap)+8*std::max(0.,.5-gap)+40*std::max(0.,.35-gap))/(.3+s));
     }
    }
    risk=std::max(cost,risk);sum+=cost;
   }
   double score=-(g+.92*g.normalized()-z).norm()-2*risk-.08*sum-.07*(a-o.acc.head<2>()).norm();
   for(V x:trail)score-=1.15*std::min(1.,g.squaredNorm()/36)/(1+(p+z-x).squaredNorm());
   for(const auto &x:obs)if(x.r)
    score-=2.6*std::min(1.,g.norm()/4)/(1+(p+.73*z-x.p).squaredNorm());
   score+=.22*o.v_max*std::clamp(bias,-.8,.8)*side.dot(z)*std::min(1.,g.norm()/6);
   if(score>best){best=score;cmd=a;}
  }
  double az=std::clamp(4*(o.goal.z()-o.pos.z())-3*o.vel.z(),-2.,2.);
  Eigen::Vector3d ref=o.vel;
  if(ref.norm()>o.v_max)ref*=o.v_max/ref.norm();
  return {o.pos,ref,{cmd.x(),cmd.y(),az},yaw};
 }
};
}
