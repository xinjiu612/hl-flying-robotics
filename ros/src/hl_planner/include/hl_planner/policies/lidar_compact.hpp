#pragma once
#include "interface.hpp"
#include <queue>
namespace ego_native {
class HLPolicy final:public IControlPolicy{
 using V=Eigen::Vector3d;
 using I=Eigen::Vector3i;
 std::vector<V> path;
 V acc;
 double yaw;
 bool tunnel;
public:
 std::string name()const override{return "hl_lidar";}
 void reset(const Observation&o)override{
  tunnel=false;path.clear(); acc.setZero();
  V d=o.goal-o.pos; yaw=atan2(d.y(),d.x());
 }
 ControlSetpoint compute(const Observation&o)override{
  V p=o.pos,v=o.vel;
  auto blocked=[&](V q,double r){
   if(o.map->isInflatedOccupied(q))return true;
   for(int j=0;j<3;j++)
    for(double s:{-r,r})
     if(o.map->isInflatedOccupied(q+s*V::Unit(j)))return true;
   return false;
  };
  // A sill or lintel unlocks the full height band.
  for(double z:{-1.,1.,1.6,-1.6})
   if(p.z()+z>.5&&o.map->isInflatedOccupied(p+z*V::UnitZ()))tunnel=true;
  if(!tunnel&&o.step%10==0){
   bool close=blocked(p,.8);
   for(int i=-3;i<=3;i++)for(int j=-3;j<=3;j++){
    V q=p+V(.75*i,.75*j,0);
    if((i*i+j*j<=4||close)&&!blocked(q,.39)&&!blocked(q+V(0,0,.45),.24)&&
       o.map->isInflatedOccupied(q+V(0,0,1.5))&&o.map->isInflatedOccupied(q+V(0,0,1.95)))tunnel=true;
   }
  }
  // Weighted 3D search on a 45 cm lattice.
  if(o.step%22==0){
   double climb=tunnel?1.4:2;
   const double h=.45;
   V origin(-30,-30,0);
   auto id=[](I i){return (i.x()*135+i.y())*35+i.z();};
   auto point=[&](int u)->V{return origin+h*V(u/4725,u/35%135,u%35);};
   int start=id(((p-origin)/h).array().round().cast<int>());
   std::vector<float> cost(135*135*35,1e6);
   std::vector<int> parent(cost.size());
   std::priority_queue<std::pair<double,int>> open;
   open.push({0,start});cost[start]=0;
   int end=start;
   double best=1000;
   for(int n=0;n<26000&&!open.empty();){
    int u=open.top().second;open.pop();
    if(cost[u]<0)continue;
    double g=cost[u];cost[u]=-1;++n;
    V a=point(u);
    double d=(a-o.goal).norm();
    if(d<best){best=d;end=u;}
    if(d<.5)break;
    for(int x=-1;x<=1;x++)for(int y=-1;y<=1;y++)for(int z=-1;z<=1;z++){
     int w=u+id(I(x,y,z));
     double f=g+sqrt(x*x+y*y+climb*climb*z*z);
     if(unsigned(w)>=cost.size()||cost[w]<=f)continue;
     V b=point(w);
     if(cost[w]==1e6&&(b.z()<.8 || (!tunnel&&b.z()>std::max(p.z()+.3,o.goal.z()+2.6)) || blocked(b,tunnel?.20:.22))){cost[w]=-1;continue;}
     if(tunnel&&blocked((a+b)*.5,.12)&&u!=start)continue;
     cost[w]=f;parent[w]=u;
     V r=o.goal-b;r.z()*=climb;
     open.push({-f-1.25*r.norm()/h,w});
    }
   }
   path.clear();
   if(best<.5)path.push_back(o.goal);
   for(int i=end;i!=start;i=parent[i])path.push_back(point(i));
  }
  double a=o.a_max*.76;
  // Check shortcuts and the stopping segment every scan.
  V target=path.empty()?p:path.back();
  V lead=p+v*(.12+.46*v.norm()/a);
  for(V q:path){
   V d=q-p;
   double l=d.norm();
   if(l>o.sensing_radius)continue;
   bool ok=true;
   for(double i=.15;i<l+.14;i+=.14)
    if(blocked(p+std::min(i/l,1.)*d,tunnel?.165:.135)){ok=false;break;}
   if(ok){target=q;break;}
  }
  V dir=target-p;
  if(tunnel&&dir.z()>.38&&dir.z()>.67*dir.norm()){
   V top=p;
   while(top.z()<p.z()+3.8&&!blocked(top+.18*V::UnitZ(),.18))
    top.z()+=.18;
   if(top.z()>target.z())dir.z()+=.75*(top.z()-target.z());
  }
  double l=dir.norm();
  V vel=dir.normalized()*std::min(.96*o.v_max,sqrt(.97*a*l));
  V cmd=3.4*(vel-v)-3*(lead-p-dir.normalized().dot(lead-p)*dir.normalized());
  for(double f=.12;f<1.2;f+=.08)
   if(blocked(p+f*(lead-p),.11)){
    cmd=-v*4+(vel-v);
    break;
   }
  for(int i=0;i<3;i++)for(double s:{-1.,1.})
   if(o.map->isInflatedOccupied(p+s*.235*V::Unit(i)))
    cmd[i]-=s*std::max(0.,1+v[i]*s*8);
  acc+=.25*(cmd/std::max(1.,cmd.norm()/a)-acc);
  return {p,v,acc,yaw};
 }
};
}

