#include "evader.hpp"
#include "tape.hpp"
#include "physics/loop.hpp"
#include "sensors/lidar.hpp"
#include <iostream>
#include <random>
using namespace target_tracking;
namespace {
bool blocked(const World& w,V a,V b){
 V d=b-a; int hit=-1;
 if(d.norm()<1e-6)return false;
 sim::ray(w,w.toGrid(a),d.normalized(),d.norm(),&hit);
 return hit>=0;
}
struct Counter {
 bool was=false;
 int events=0,ticks=0;
 void count(bool b){events+=b&&!was;ticks+=b;was=b;}
};
bool generate(Json::Obj s,Path out){
 unsigned seed=s.at("seed").num();
 std::mt19937 rng(seed^0x99d9a2c7u);
 auto draw=[&](double lo,double hi){return lo+(hi-lo)*rng()/4294967296.;};
 const double speed=s.at("target_speed_m_s").num(),angle=draw(-M_PI,M_PI);
 V axis(cos(angle),sin(angle),0),normal(-axis.y(),axis.x(),0);
 double along=draw(6,10),side=draw(-5,5);
 V spawn=-along*axis+side*normal;spawn.z()=draw(1.25,3.5);
 V start=spawn-3*axis;
 s["start"]=start;s["goal"]=spawn;
 World w(s,TREE_FILE);
 int r=s.at("rotation_quarters").num();
 s["base_voxel_hash"]=w.fingerprint;rotateGrid(w,r);s["voxel_hash"]=w.fingerprint;
 start=rotate(start,r);spawn=rotate(spawn,r);axis=rotate(axis,r);
 if(w.distance(start,start,.3)<=.25||w.distance(spawn,spawn,.3)<=.25||blocked(w,start,spawn))return false;
 V p=spawn,prev=axis;
 Json::Arr goals;
 for(int i=0;i<7;i++){
  bool ok=false;
  for(int a=0;a<600;a++){
   V q; q.x()=draw(-13.8,13.8);q.y()=draw(-13.8,13.8);q.z()=draw(1.1,4.45);
   V leg=q-p;double dist=leg.norm(),dot=leg.normalized().dot(prev);
   if(dist<12||dist>20||(i==0?dot<.84:(dot<-.94||dot>.75)))continue;
   if(w.distance(q,q,.81)<.8)continue;
   if((!i||a<300)&&!blocked(w,p,q))continue;
   goals.emplace_back(q);prev=leg.normalized();p=q;ok=true;break;
  }
  if(!ok)return false;
 }
 s["goals"]=goals;
 GridMap map;map.configure(w.size,.15,.25);sim::LiDAR sensor(false);
 sim::LiDARObservation o;
 o.map=&map;o.v_max=speed;o.a_max=5;o.pos=spawn;o.goal=goals[0].vec();
 o.vel.setZero();o.acc.setZero();o.omega.setZero();
 V first=o.goal-o.pos;
 o.quat=Eigen::AngleAxisd(atan2(first.y(),first.x()),V::UnitZ());
 sim::Flight flight(o);ego_native::HLPolicy policy;
 Tape tape{spawn};tape.reserve(10001);
 size_t leg=0;double length=0,minDist=2,peak=0;int close=0;
 Counter tangent,pursuit;V follower=start;
 for(;o.step<1000;++o.step){
  if((o.goal-o.pos).norm()<=1.5){
   if(++leg==goals.size())return false;
   o.goal=goals[leg].vec();
  }
  sensor.sense(w,o.pos,7,map);
  if(!o.step)policy.reset(o);
  auto u=policy.compute(o);
  if(!u.valid||!u.des_acc.allFinite()||!u.des_vel.allFinite()||!u.des_pos.allFinite()||
     !std::isfinite(u.des_yaw+u.des_yaw_dot))return false;
  flight.control(u,o);
  close+=w.distance(o.pos,o.pos,.71)<.7;
  V trail=o.pos-3*o.vel.normalized();
  tangent.count(o.vel.norm()>.4&&w.distance(trail,trail,.26)>.25&&blocked(w,trail,o.pos));
  V d=o.pos-follower;
  if(d.norm()>3)follower=o.pos-3*d.normalized();
  pursuit.count(w.distance(follower,follower,.26)>.25&&blocked(w,follower,o.pos));
  for(int j=0;j<10;j++){
   V old=o.pos;
   flight.step(o,.002);o.sim_time=tape.size()*.002;
   if(!o.pos.allFinite()||!o.vel.allFinite())return false;
   double dist=w.distance(old,o.pos,minDist);
   minDist=std::min(minDist,dist);
   if(minDist<=.2500000001)return false;
   V delta=o.pos-old;
   double t=std::clamp((start-old).dot(delta)/std::max(1e-24,delta.squaredNorm()),0.,1.);
   if((old+t*delta-start).norm()<=.46)return false;
   length+=delta.norm();peak=std::max(peak,o.vel.norm());tape.push_back(o.pos);
  }
 }
 if(length<.55*speed*20)return false;
 if(s.at("enrich").num()&&s.at("attempt").num()<5&&std::max(tangent.ticks,pursuit.ticks)<5)return false;
 s["goals_reached"]=int(leg);s["path_m"]=length;s["peak_m_s"]=peak;s["min_dist_m"]=minDist;
 s["near_fraction"]=.001*close;s["tangent_ticks"]=tangent.ticks;s["tangent_events"]=tangent.events;
 s["pursuit_ticks"]=pursuit.ticks;s["pursuit_events"]=pursuit.events;
 s["target_tape_hash"]=sha(tape);
 std::ofstream f;f.exceptions(std::ios::badbit|std::ios::failbit);
 f.open(out,std::ios::binary);f.write(reinterpret_cast<const char*>(tape.data()),tape.size()*24);f.close();
 std::cout<<std::setprecision(17);Json(s).write(std::cout);std::cout<<'\n';return true;
}
}
int main(int argc,char**argv){
 if(argc!=2)return 1;
 auto j=Json::parse(std::cin);
 return generate(std::get<Json::Obj>(j.data),argv[1])?0:2;
}
