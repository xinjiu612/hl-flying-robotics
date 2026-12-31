#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>
namespace dynamic_oa{
class DepthPolicy final:public IDynamicDepthPolicy{
 using V=Eigen::Vector3d;
 using O=DynamicDepthObservation;
 V s,x,y,a,f,t,l,n;
 double h,L,D;
 std::vector<float> m,cost;
 std::vector<int> prev,chain;
public:
 std::string name()const override{return "dyn_depth";}
 void reset(const O&o)override{
  s=o.pos;x=o.goal-s;x.z()=0;L=x.norm();if(L<1e-6)x=V::UnitX();else x.normalize();y=V(-x.y(),x.x(),0);
  D=1;t=l=n=o.goal;a.setZero();f=y;h=atan2(x.y(),x.x());
  m.assign(25600,0);cost.resize(25600);prev.resize(25600);chain.resize(25600);
 }
 ControlSetpoint compute(const O&o)override{
  using namespace std;
  V p=o.pos,v=o.vel,g=o.goal;
  auto id=[&](V r){r-=s;return clamp(int(34.5+3*x.dot(r)),2,157)+160*clamp(int(80.5+3*y.dot(r)),2,157);};
  auto pos=[&](int i)->V{return s+((i%160-34)*x+(i/160-80)*y)/3;};
  auto height=[&](V r){
   return 1.25+(s.z()-1.25)*max(0.,1-(r-s).head<2>().norm()/8.)+(g.z()-1.25)*max(0.,1-(r-g).head<2>().norm()/8.);
  };
  auto R=o.quat.toRotationMatrix();
  if(o.depth_data&&o.depth_updated)for(int j=0;j<90;j+=5)for(int i=0;i<160;i+=4){
   double d=o.depth_data[160*j+i];
   if(!(d>0&&d<=15))continue;
   V r=p+d*(R.col(0)+(45-j)/80.*R.col(2)+(80-i)/80.*R.col(1));
   if(abs(r.z()-height(r))>.62)continue;
   int k=id(r);
   if(m[k]>=100||k%160<5||k%160>154||k/160<5||k/160>154)continue;
   for(int b=-5;b<=5;b++)for(int c=-5;c<=5;c++){
    int l=k+160*b+c,t=b*b+c*c;
    m[l]=max(m[l],float(!t?100.f:t<3?18.:t<7?2.:t<13?.4:t<=21?.16f:0.f));
   }
  }
  if(o.step==48){
   int a=0;
   for(int i=0;i<12;i++)for(int j=0;j<24;j++)a+=m[id(s)+i+160*j]>=100;
   if(a>=30){D=-1;f=-y;}
  }
  // Replan at 12.5 Hz in a goal-aligned grid, 3 cells/m.
  if(o.step%4==0){
  fill(cost.begin(),cost.end(),0);
  int u=id(p),end=id(g);
  priority_queue<pair<float,int>> q;
  q.emplace(0,u);cost[u]=1;
  while(!q.empty()){
   int k=q.top().second;q.pop();
   if(k==end)break;
   if(cost[k]<0)continue;
   cost[k]*=-1;
   if(k%160<2||k%160>157||k/160<2||k/160>157)continue;
   for(int j:{-160,0,160})for(int i:{-1,0,1}){
    int l=k+i+j;
    if(cost[l]<0)continue;
    double X=(l%160-34)/3.,Y=D*(l/160-80)/3.;
    float z=(1+m[l]+.2*min({abs(Y-6.4),2*abs(X+.4),2*abs(L-X-.4)})+1.1*max(0.,min({X,L-X-2.5,6.-Y})))*(i&&j?1.414:1)-cost[k];
    if(!cost[l]||z<cost[l]){
     cost[l]=z;prev[l]=k;q.emplace(-z-4.5*sqrt((L-X)*(L-X)+Y*Y),l);
    }
   }
  }
  t=l=n=g;
  int count=0;
  for(int k=end;k!=u;k=prev[k])chain[count++]=k;
  if(count>3)n=pos(chain[count-4]);
  if(count>6)t=pos(chain[count-7]);
  if(count>11)l=pos(chain[count-12]);
  }
  V r=.75*(n-p)+.4*(t-p)+.2*(l-p);r.z()=0;
  if((g-p).norm()<2.2){r=g-p;r.z()=0;}
  f+=.16*(r-f);
  h+=clamp(remainder((o.sim_time<1.65&&D>0?atan2(x.y(),x.x())+1.95:atan2(f.y(),f.x()))-D*.15*clamp((x.dot(p-s)-15)/6.,0.,1.)+.14*sin(2.3*o.sim_time)-h,6.283185307),-.023,.023);
  V w=f*min(1.15,min(o.v_max,2.85)/max(.01,f.norm()))*clamp(1.6*(o.sim_time-.25),0.,1.);
  w*=clamp(1.25*cos(atan2(R(1,0),R(0,0))-atan2(f.y(),f.x()))-.12,0.,1.);
  if(D<0&&o.sim_time<2)w.setZero();
  // Bound approach speeds at the predicted position.
  V c=p+.37*v+.06*a;
  int j=id(c);
  for(int i=-7;i<=7;i++)for(int b=-7;b<=7;b++){
   int k=j+160*i+b;
   if(k<0||k>=25600||m[k]<100)continue;
   V e=pos(k)-c;e.z()=0;
   double r=e.norm();
   w-=e*(max(0.,w.dot(e)-2*r*(r-.4-.06*min(v.norm(),3.)))/max(.04,r*r));
  }
  w.z()=1.25*(height(p+.78*v)-p.z());
  V b=2.2*(w-v)+.022*v.norm()*v;
  b*=min(1.,min(o.a_max,3.3)/max(.01,b.norm()));
  a+=(b-a)*min(.11,.14/max(.01,(b-a).norm()));
  return {p,v,a,h};
 }
};
}
