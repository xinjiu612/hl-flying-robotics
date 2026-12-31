#include "episode.hpp"
#include "ipc.hpp"
#include "sensors/lidar.hpp"
#include <iostream>
#include <cstring>
namespace target_tracking {
static void require(bool b,const char* label){if(!b)throw std::runtime_error(label);}
static ControlSetpoint hold(const TrackingObservation&o){
 return {o.pos,V::Zero(),V::Zero(),yawOf(o.quat),0,true};
}
static bool same(V a,V b){return !std::memcmp(a.data(),b.data(),24);}
void selfTest(Path worker){
 auto w=std::make_shared<World>(V(12,12,9));w->build();
 V p(-2,0,4),q(1,0,4);auto unit=Eigen::Quaterniond::Identity();
 auto t=std::make_shared<Tape>(10001,q);
 require(!project(*w,q,unit,p).fov&&project(*w,p,unit,q+V(0,3,0)).fov&&!project(*w,p,unit,q-V(0,3,0)).fov,"frustum");
 require(!project(*w,p,Eigen::Quaterniond(Eigen::AngleAxisd(1.,V::UnitY())),q).fov,"pitch");
 Episode ep;ep.reset(w,t,p,42);Remote client(worker);Diagnostics d;
 client.call(ep.obs,ep.delta,d,true);
 while(!ep.done()){
  auto u=client.call(ep.obs,ep.delta,d);
  require(same(u.des_pos,ep.obs.pos)&&u.des_vel.isZero()&&u.des_acc.isZero(),"hover IPC");
  ep.step(u);
 }
 require(ep.stats.visible==1000&&ep.stats.success()&&ep.stats.err2<1e-12,"hover");
 for(int n:{50,51}){
  Stats s;View f=project(*w,p,unit,q);
  for(int k=0;k<1000;k++){f.los=k>=n;s.frame(f,f.los,3);}
  s.end="horizon";require(s.success()==(n==50),"outage");
 }
 for(int loss:{100,101}){
  Stats s;View f=project(*w,p,unit,q);
  for(int k=0;k<=loss;k++){
   f.los=k>=loss/2;f.fov=k==loss;s.frame(f,false,3);
  }
  require(s.events==1&&s.recovered==(loss==100),"recovery deadline");
 }
 {
  Stats s;View f=project(*w,p,unit,q);
  f.los=false;s.frame(f,false,3);s.end="static";
  require(!s.recovered&&s.events==1&&s.score()==-100,"interrupted recovery");
 }
 require(relativeClearance({-1,0,0},{1,0,0})<=0&&relativeClearance({-1,.46,0},{1,.46,0})>0,"swept crossing");
 Detector det;Estimator est;
 for(int k=0;k<=55;k++){
  auto a=est.update(k,det.deliver({k,k==0||k==2,q}));
  require(a.updated==(k==2||k==4)&&a.valid==(k>=2&&k<=52),"delay / expiry");
  if(!a.valid)require(a.pos.isZero()&&a.forecast[15].isZero(),"clear stale");
 }
 auto altered=std::make_shared<Tape>(*t);
 for(int i=100;i<=10000;i++)(*altered)[i].y()=.5;
 Episode alt;ep.reset(w,t,p,42);alt.reset(w,altered,p,42);
 for(int k=0;k<12;k++){
  auto&a=ep.obs;auto&b=alt.obs;
  require(same(a.pos,b.pos)&&same(a.vel,b.vel)&&same(a.acc,b.acc)&&same(a.omega,b.omega)
   &&!std::memcmp(a.quat.coeffs().data(),b.quat.coeffs().data(),32)&&ep.delta==alt.delta
   &&same(a.estimate.pos,b.estimate.pos)&&same(a.estimate.vel,b.estimate.vel)
   &&a.estimate.valid==b.estimate.valid&&a.estimate.updated==b.estimate.updated&&a.estimate.age_s==b.estimate.age_s,"counterfactual");
  for(int i=0;i<16;i++)require(same(a.estimate.forecast[i],b.estimate.forecast[i]),"forecast");
  auto x=hold(a),y=hold(b);require(same(x.des_pos,y.des_pos)&&x.des_yaw==y.des_yaw,"actions");
  ep.step(x);alt.step(y);
 }
 require(!same(ep.obs.estimate.pos,alt.obs.estimate.pos),"delivered perturbation");
 auto cross=std::make_shared<Tape>(*t);(*cross)[1]=p-V(1,0,0);ep.reset(w,cross,p,42);
 ep.step(hold(ep.obs));require(ep.stats.end=="target"&&ep.stats.steps==1,"2ms collision");
 for(int z=30;z<=49;z++)w->fill(60,60,z);
 w->build();
 require(!project(*w,p,unit,q).los&&w->distance(p,q)<1e-8&&w->distance(p,p)>.25&&w->distance(q,q)>.25,"pillar and sweep");
 require(project(*w,p+V(0,1,0),unit,q+V(0,1,0)).visible(),"reacquisition");
 require(w->distance(p,V(-5.8,0,4))<=.25,"boundary");
 ep.reset(w,t,p,42);GridMap m;m.configure(w->size,.15,.25);sim::LiDAR sensor(false);sensor.sense(*w,p,7,m);
 require(sim::LiDAR::beamCount()==5220&&!ep.delta.empty(),"scan");
 for(int i=0;i<80;i++)for(int j=0;j<80;j++)for(int k=0;k<60;k++){
  V c=m.center({i,j,k});
  require(m.isOccupied(c)==ep.map.isOccupied(c)&&m.isInflatedOccupied(c)==ep.map.isInflatedOccupied(c),"sensor parity");
 }
 auto u=hold(ep.obs);u.des_pos+=V(3,4,0);u.des_acc={6,8,0};u.des_yaw=1;bool clip=false;double y=0;
 require(constrain(u,p,y,clip)&&clip&&std::abs((u.des_pos-p).norm()-2)<1e-10&&u.des_acc.norm()<=6.00001&&y==.04,"saturation");
 u.des_yaw=NAN;require(!constrain(u,p,y,clip),"nonfinite");
 std::cout<<"PASS 100/101 recovery, interrupted recovery, hover 100%, IPC, 50/51 outage, 2 ms swept static/target, FOV/LOS, 40 ms delay, expiry, counterfactual bitwise prefix, LiDAR parity, saturation\n";
}
}
