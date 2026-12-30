#pragma once
#include "interface.hpp"
#include <vector>
#include <algorithm>
#include <cmath>
namespace dynamic_oa{
using P=Eigen::Vector2d;
using V=Eigen::Vector3d;
struct Hit{P x,v;int t;bool m;};
class DepthPolicy final:public IDynamicDepthPolicy{
 std::vector<Hit> pts;
 P aim,dir;
 double yaw,z,near;
 int last;
 bool pan;
public:
 std::string name()const override{return "dyn_depth";}
 void reset(const DynamicDepthObservation&o) override{
  pan=0;near=1e9;last=0;pts.clear();aim.setZero();
  dir=(o.goal-o.pos).head<2>();z=o.pos.z();
  if(dir.isZero())dir.x()=1;
  yaw=atan2(dir.y(),dir.x());
 }
 ControlSetpoint compute(const DynamicDepthObservation&o) override{
  using namespace std;
  double A=o.a_max,S=o.v_max,vz=o.vel.z(),H=o.goal.z();
  auto R=o.quat.toRotationMatrix();
  P p=o.pos.head<2>(),v=o.vel.head<2>(),g=(o.goal-o.pos).head<2>();
  int n=o.step;double D=g.norm();
  for(auto&h:pts)h.x+=.02*h.v;
  pts.erase(remove_if(pts.begin(),pts.end(),[n](const Hit&h){return n-h.t>(h.m?90:80);}),pts.end());
  P a[160];
  for(int i=0;i<160;i++){
   V r=R*V(1,1-i/80.,0);
   int j=clamp(int(45.5+80*r.z()/max(.2,R(2,2))),0,89);
   V d=(r+(45-j)/80.*R.col(2))*o.depth_data[j*160+i];
   a[i]=p+d.head<2>();
  }
  for(int i=1;i<159;i++){
   P x=a[i],w=a[i+1]-a[i-1];
   if((x-p).norm()>11)continue;
   double l=w.squaredNorm();
   if(l>0&&l<.64){
    P c=(a[i-1]+a[i+1])*.5+P(-w.y(),w.x())*sqrt(.16/l-.25);
    if(fabs((x-c).norm()-.4)<.00003){
     Hit*m=nullptr;double top=.21;
     for(auto&h:pts)if(h.m&&(h.x-c).norm()<top){
      m=&h;top=(h.x-c).norm();
     }
     if(!m)pts.push_back({c,P::Zero(),n,1});
     else if(m->t<n){
      m->v+=.85*(c-m->x)/(.02*(n-m->t));
      m->x=c;m->t=n;
     }
    }
   }
  }
  if(n%3==0)for(int j=0;j<90;j+=5)for(int i=0;i<160;i+=4){
   V d=R*V(1,1-i/80.,(45-j)/80.)*o.depth_data[160*j+i];
   if(fabs(d.z())>.62||d.norm()>9)continue;
   P x=p+d.head<2>();
   bool add=1;
   for(auto&h:pts)if((h.x-x).squaredNorm()<(h.m?.19:.056)){
    if(!h.m)h.t=n;
    add=0;break;
   }
   if(add)pts.push_back({x,P::Zero(),n,0});
  }
  P L(-dir.y(),dir.x());
  if(!n){
   double d=9;
   for(auto&h:pts)if(fabs((h.x-p).dot(L))<.65*dir.norm())
    d=min(d,h.m?0.:(h.x-p).norm());
   double stop=S*S/(2*A);
   pan=stop<2||(d>stop+1&&d<9);
  }
  double top=-1e9,s=n<(pan?53:34)?0:S;
  P next=aim;
  double t=clamp(g.dot(dir)/dir.squaredNorm(),0.,1.);
  P goal=g+L*.69*clamp((t-.27)*2.25,0.,1.)*clamp(2.-o.sim_time*S/dir.norm(),0.,1.);
  if(D<near-.6)near=D,last=n;
  double k=D<8&&H>z?clamp((n-last-100)/55.,0.,1.):0;
  for(int i=0;i<108;i++){
   double b=atan2(g.y(),g.x())+i*6.2831853/36;
   P u=min(s,sqrt(6*D))*(i<36?1:i<72?.55:.23)*P(cos(b),sin(b));
   P x=p+.09*v,q=v+.075*o.acc.head<2>();
   double cost=0,val=-10,risk=0;
   for(int j=1;j<=12;j++){
    P d=u-q;
    d*=min(.63,.15*A/(.001+d.norm()));
    x+=.16*(q+.5*d);q+=d;
    for(auto&h:pts){
     double dt=.09+.16*j;
     P w=x-h.x;
     if(pan&&h.m&&j<=6&&w.norm()<5){
      double l=clamp(w.dot(h.v)/(.001+h.v.squaredNorm()),-dt,dt);
      double gap=(w-l*h.v).norm()-.65;
      risk=max(risk,(1.16-dt)*(4*max(0.,.7-gap)+12*max(0.,.12-gap)));
     }
     double r=(w-dt*h.v).squaredNorm();
     if(r<2.25){
      double gap=sqrt(r)-(h.m?.65:.37);
      cost=max(cost,(1.25-.088*j)*(4*max(0.,(h.m?1.:.65)-gap)+85*max(0.,(h.m?.29:.2-.05*k)-gap)));
     }
    }
    double r=(p+goal-x).norm();
    val=max(val, -r-.17*j+goal.norm());
    if(r<.39)break;
   }
   val-=.16*(aim-u).norm()+cost+risk+.3*(p+goal-x).norm();
   val+=.39*min((x-p).norm(),goal.norm());
   if(val>top)top=val,next=u;
  }
  aim=next;
  P f=v+.9*aim+goal.normalized();
  if(n<(pan?49:27))f=(pan&&n<13?-1:1)*L;
  yaw+=clamp(remainder(atan2(f.y(),f.x())-yaw-.22*pan*clamp(2.-4*t,0.,1.),6.2831853),-.055,.055);
  V acc;
  acc<<4*(aim-v),5*(H+(z-H)*max(clamp(t*1.65-.45,0.,1.),k*clamp((D-1.5)/3.,0.,1.))-o.pos.z())-3.5*vz;
  if(vz<0&&o.pos.z()-o.robot_radius<.38-vz*(.22-vz/A)){acc.z()=A;acc.head<2>()*=.45;}
  acc*=min(1.,A/(.001+acc.norm()));
  return {o.pos,o.vel*min(1.,S/(.001+o.vel.norm())),acc,yaw};
 }
};
}
