#include "episode.hpp"
#include "sensors/dda.hpp"
namespace target_tracking {
double yawOf(const Eigen::Quaterniond&r){V d=r*V::UnitX();return atan2(d.y(),d.x());}
V cap(V v,double m){double a=v.cwiseAbs().maxCoeff();if(a>m)v*=m/a;return v/std::max(1.,v.norm()/m);}
bool constrain(ControlSetpoint&u,V p,double& yaw,bool& clipped){
 if(!u.valid||!u.des_pos.allFinite()||!u.des_vel.allFinite()||!u.des_acc.allFinite()
    ||!std::isfinite(u.des_yaw)||!std::isfinite(u.des_yaw_dot))return false;
 double d=std::remainder(u.des_yaw-yaw,2*M_PI);
 clipped=(u.des_pos-p).norm()>2||u.des_vel.norm()>6||u.des_acc.norm()>6||std::abs(d)>.04||std::abs(u.des_yaw_dot)>2;
 u.des_pos=p+cap(u.des_pos-p,2);u.des_vel=cap(u.des_vel,6);u.des_acc=cap(u.des_acc,6);
 yaw=std::remainder(yaw+std::clamp(d,-.04,.04),2*M_PI);u.des_yaw=yaw;
 u.des_yaw_dot=std::clamp(u.des_yaw_dot,-2.,2.);return true;
}
void Episode::reset(std::shared_ptr<const World>w,std::shared_ptr<const Tape>t,V start,unsigned seed,bool save){
 world=std::move(w);tape=std::move(t);record=save;stats=Stats{};filter=Estimator{};detector=Detector(seed);
 V dir=tape->front()-start;
 commanded=atan2(dir.y(),dir.x());lastAcc.setZero();
 state.step=0;state.sim_time=0;state.pos=start;state.quat=Eigen::AngleAxisd(commanded,V::UnitZ());
 state.goal.setZero();state.vel.setZero();state.acc.setZero();state.omega.setZero();
 plant=std::make_unique<sim::Flight>(state);map.configure(world->size,.15,.25);
 observe();
}
void Episode::scan(){
 static const auto rays=[]{
  std::vector<V> dirs;constexpr double deg=M_PI/180;
  for(int az=0;az<360;az+=2)for(int line=-14;line<=14;++line){
   double el=line*2.5*deg;V d(cos(el)*cos(az*deg),cos(el)*sin(az*deg),sin(el));
   for(double& x:d)if(std::abs(x)<1e-14)x=0;
   dirs.push_back(d);
  }
  return dirs;
 }();
 delta.clear();observed.clear();
 V g=world->toGrid(state.pos);
 for(const auto&d:rays){
  int id=-1;sim::ray(*world,g,d,7+2e-11,&id);
  if(id<0)continue;
  V c=world->center(id);
  if(!map.isOccupied(c)){
   auto ix=map.index(c);map.inflateMap(ix);delta.push_back(map.addr(ix));
  }
  if(record)observed.push_back(id);
 }
 std::sort(delta.begin(),delta.end());
}
void Episode::observe(){
 const auto&s=state;
 scan();V q=(*tape)[s.step*10];
 view=project(*world,s.pos,s.quat,q);
 obs=TrackingObservation{};obs.pos=s.pos;obs.vel=s.vel;obs.acc=s.acc;obs.omega=s.omega;obs.quat=s.quat;
 obs.step=s.step;obs.sim_time=s.sim_time;obs.map=&map;obs.sensing_radius=7;
 obs.estimate=filter.update(s.step,detector.capture(s.step,view,q));
 stats.frame(view,detector.captured,(q-s.pos).head<2>().norm());
}
bool Episode::step(ControlSetpoint u){
 if(done())throw std::logic_error("step after termination");
 bool clip=false;double prev=commanded;
 if(!constrain(u,state.pos,commanded,clip)){stats.end="invalid";return true;}
 applied=u;stats.clipped+=clip;stats.cmd2+=(lastAcc-u.des_acc).squaredNorm();lastAcc=u.des_acc;
 stats.yawSlew+=std::abs(std::remainder(commanded-prev,2*M_PI));plant->control(u,state);
 for(int j=0;j<10;++j){
  V p=state.pos,a=state.acc;
  plant->step(state,.002);
  int i=++stats.steps;
  stats.jerk+=(state.acc-a).squaredNorm()/.002;stats.length+=(state.pos-p).norm();
  double speed=state.vel.norm(),acc=state.acc.norm();
  stats.vmax=std::max(stats.vmax,speed);stats.amax=std::max(stats.amax,acc);
  stats.overV+=speed>6;stats.overA+=acc>6;
  double target=relativeClearance(p-(*tape)[i-1],state.pos-(*tape)[i]);
  double fixed=world->distance(p,state.pos,std::min(2.,stats.margin+.25))-.25;
  stats.margin=std::min({stats.margin,target,fixed});
  if(fixed<=0||target<=0){
   V d=world->toGrid(state.pos)*.1;
   bool edge=std::min(d.minCoeff(),(world->size-d).minCoeff())<=.25;
   stats.end=fixed<=0?(edge?"boundary":"static"):"target";
   state.sim_time=i*.002;return true;
  }
 }
 state.sim_time=.02*++state.step;
 if(state.step==1000){stats.end="horizon";return true;}
 observe();return false;
}
}
