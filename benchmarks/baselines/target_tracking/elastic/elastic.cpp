#include "ipc.hpp"
#include "env.hpp"
#include <traj_opt/traj_opt.h>
#include <iostream>
using namespace target_tracking;
namespace {
struct Plan {
 Trajectory curve;
 double start=0,yaw=0;
 bool active=false;
 bool live(double now)const{return active&&now>=start&&now-start<curve.getTotalDuration();}
 bool clear(double now,const GridMap& map)const{
  if(!live(now))return false;
  double end=std::min(now-start+1.,curve.getTotalDuration());
  for(double t=now-start;t<end;t+=.01){
   V p=curve.getPos(t);
   if(!p.allFinite()||map.isInflatedOccupied(p))return false;
  }
  return true;
 }
};
class Elastic final:public ITrackingPolicy {
 Diagnostics& diag;
 const Config config{};
 std::shared_ptr<mapping::OccGridMap> grid=std::make_shared<mapping::OccGridMap>();
 std::unique_ptr<env::Env> search=std::make_unique<env::Env>(config,grid);
 traj_opt::TrajOpt opt{config};
 Plan current,pending;
 int boundary=0;
 bool solve(const TrackingObservation&o){
  const auto&e=o.estimate;
  Plan next;
  next.start=o.sim_time+.03;
  Eigen::MatrixXd initial=Eigen::MatrixXd::Zero(3,3),terminal=initial;
  if(current.live(next.start)){
   double t=next.start-current.start;
   initial.col(0)=current.curve.getPos(t);
   initial.col(1)=current.curve.getVel(t);
   initial.col(2)=current.curve.getAcc(t);
  }else{
   initial.col(0)=o.pos;initial.col(1)=o.vel;
  }
  V p=initial.col(0);
  std::vector<V> targets(e.forecast.begin(),e.forecast.end()),waypoints,path,visible;
  std::vector<double> angles;
  std::vector<Eigen::MatrixXd> corridors;
  std::vector<std::pair<V,V>> keys;
  diag.stage=1;
  if(!search->findVisiblePath(p,targets,waypoints,path))return false;
  targets.pop_back();waypoints.pop_back();
  search->generate_visible_regions(targets,waypoints,visible,angles);
  waypoints.insert(waypoints.begin(),p);
  search->pts2path(waypoints,path);
  diag.stage=2;
  search->generateSFC(path,2.,corridors,keys);
  diag.corridors=corridors.size();
  terminal.col(0)=path.back();terminal.col(1)=e.vel;
  diag.stage=3;
  opt.iterations=0;opt.code=-999;
  bool ok=opt.generate_traj(initial,terminal,targets,visible,angles,corridors,next.curve);
  diag.iterations=opt.iterations;diag.code=opt.code;
  if(!ok)return false;
  diag.stage=4;next.active=true;
  if(!next.clear(next.start,*o.map))return false;
  V heading=e.pos+.03*e.vel-p;
  next.yaw=atan2(heading.y(),heading.x());
  pending=std::move(next);diag.stage=5;
  return true;
 }
public:
 explicit Elastic(Diagnostics& d):diag(d){}
 std::string name()const override{return "elastic_shared";}
 void reset(const TrackingObservation&)override{
  sdlp::gen.seed(std::mt19937_64::default_seed);
  current={};pending={};boundary=0;diag={};
 }
 ControlSetpoint compute(const TrackingObservation&o)override{
  grid->bind(o.map);diag={};
  if(pending.active&&o.sim_time>=pending.start){
   current=std::move(pending);pending={};
  }
  if(o.step*20>=boundary){
   boundary+=50;
   if(o.estimate.valid){
    diag.attempt=1;
    try{diag.success=solve(o);}catch(const std::runtime_error&){diag.success=0;}
   }
   if(!diag.success){
    if(current.clear(o.sim_time,*o.map))diag.continued=1;
    else{current.active=false;diag.brake=1;}
   }
  }
  if(current.live(o.sim_time)){
   double t=o.sim_time-current.start;
   return {current.curve.getPos(t),current.curve.getVel(t),current.curve.getAcc(t),current.yaw,0,true};
  }
  V d=o.quat*V::UnitX();
  return {o.pos,V::Zero(),V::Zero(),atan2(d.y(),d.x()),0,true};
 }
};
void fixture(){
 GridMap map;map.configure({60,60,15},.15,.25);
 TrackingObservation o;o.map=&map;o.pos={0,0,4};o.estimate.valid=true;
 Diagnostics d;Elastic policy(d);
 std::vector<double> first;
 for(int run=0;run<2;run++){
  policy.reset(o);int ok=0;
  std::vector<double> trace;
  for(int k=0;k<21;++k){
   o.step=k;o.sim_time=k*.02;o.estimate.pos={3.+o.sim_time,0,4};o.estimate.vel={1,0,0};
   for(int i=0;i<16;i++)o.estimate.forecast[i]=o.estimate.pos+.2*i*o.estimate.vel;
   auto cmd=policy.compute(o);ok+=d.success;
   if(d.attempt)std::cout<<"straight tick "<<k<<" stage "<<d.stage<<" corridors "<<d.corridors<<" iterations "<<d.iterations<<" code "<<d.code<<" x "<<cmd.des_pos.x()<<'\n';
   for(auto v:{cmd.des_pos,cmd.des_vel,cmd.des_acc})for(int i=0;i<3;i++)trace.push_back(v[i]);
  }
  if(ok!=9||trace[180]<=0||(run&&trace!=first))throw std::runtime_error("straight fixture");
  first=trace;
  o.step=23;o.sim_time=.46;o.estimate.valid=false;policy.compute(o);
  if(!d.continued)throw std::runtime_error("old trajectory");
  map.inflateMap(map.index(o.pos));o.step=25;o.sim_time=.5;o.estimate.valid=true;
  policy.compute(o);if(!d.brake||d.success)throw std::runtime_error("blocked");
  map.configure({60,60,15},.15,.25);
 }
 std::cout<<"PASS straight, repeatability, old plan, blocked brake\n";
}
}
int main(int argc,char**argv){
 if(argc==2&&std::string(argv[1])=="--self-test"){fixture();return 0;}
 Diagnostics d;Elastic policy(d);
 return serve(policy,d);
}
