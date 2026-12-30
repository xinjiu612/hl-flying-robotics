#pragma once
#include "interface.hpp"
#include <vector>
class ExplorationPolicy final:public sim::IExplorationPolicy {
 using V=Eigen::Vector3d;
 using O=sim::ExplorationObservation;
 struct Cell {int p=0,d=0; unsigned char f=0,b=0,v=0,sup=0,col=0;};
 std::vector<Cell> g;
 std::vector<int> q;
 std::vector<char> occ;
 int w,h,r,n;
 V lo,a,b,c,d;
 double yaw;
 static constexpr int K=47;
 int id(int x,int y,int z){return x+w*y+h*z+r;}
 int at(V p){
  auto i=((p-lo)*5).cast<int>().eval();
  return id(i[0],i[1],i[2]);
 }
 V pos(int j){
  j-=r;
  return lo+V(j%w+.5,j%h/w+.5,j/h+.5)*.2;
 }
 void scan(const O&o){
  for(unsigned k=0;k<o.delta_count;k++){
   auto t=o.delta[k];
   int i=t.id,x=o.dims[0],y=o.dims[1];
   int j=id(i%x/2,i/x%y/2,i/x/y/2);
   g[j%h].col++;
   if(t.state==sim::Evidence::Free){
    if(++g[j].f==2)for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++)
     g[j+x+w*y+h*z].sup++;
   }
   else {
    occ[i]=1;
    auto sq=[](int a,int b){int u=4*a+1-2*(b%2);return u*u;};
    for(int z=-2;z<=2;z++)for(int y=-2;y<=2;y++)for(int x=-2;x<=2;x++)
     if(sq(x,i)+sq(y,i/o.dims[0])+sq(z,i/o.dims[0]/o.dims[1])<=76)g[j+x+w*y+h*z].b=1;
   }
  }
 }
 bool safe(V v){
  v=(v-lo)*10;
  int X=2*w-24,Y=2*h/w-24,Z=2*n/h-24;
  for(int k=std::max(0,int(v.z())-4);k<std::min(Z,int(v.z())+5);k++)
   for(int j=std::max(0,int(v.y())-4);j<std::min(Y,int(v.y())+5);j++)
    for(int i=std::max(0,int(v.x())-4);i<std::min(X,int(v.x())+5);i++)
     if(occ[(k*Y+j)*X+i]&&(V(i+.5,j+.5,k+.5)-v).squaredNorm()<19.2)return false;
  return true;
 }
 V next(){
  int s=at(c),t=s;
  V u=(c-b).normalized();
  for(int z=-5;z<=5;z++)for(int y=-5;y<=5;y++)for(int x=-5;x<=5;x++){
   auto &v=g[s+x+w*y+h*z].v;
   if(v<250)v++;
  }
  q.clear(); q.push_back(s); g[s].p=s; g[s].d=0;
  double best=0;
  for(size_t j=0;j<q.size();j++){
   int i=q[j],l=g[i].d;
   if(best*(l+19)>320)break;
   for(int e:{1,-1,w,-w,h,-h}){
    auto &m=g[i+e];
    if(!m.p&&!m.b&&(m.sup==27||(m.f>=2&&l<4&&g[s].sup<27))){
     m.p=i;m.d=l+1;q.push_back(i+e);
    }
   }
   if(l<3||g[i].sup<27)continue;
   int gain=0;
   for(int z=-3;z<=3;z+=3)for(int y=-3;y<=3;y+=3)for(int x=-3;x<=3;x+=3){
    auto &m=g[i+x+w*y+h*z];
    if(!m.b&&m.f<2){
     int j=i+2*(x+w*y+h*z);
     gain+=1+(!g[j].b&&!g[j].f?5+(g[j%h].col<15?12:0):0);
    }
   }
   if(gain){
    V e=(pos(i)-c).normalized();
    double score=gain*(1+13*u.dot(e)/(l+14)-.2*std::abs(e.z()))/((l+19)*(1+g[i].v*8));
    if(score>best)best=score,t=i;
   }
  }
  auto clear=[&](V e){
   for(int i=1;i<=35;i++){
    auto &m=g[at(c+e*(i/35.))];
    if((m.b&&(!g[s].b||e.norm()*i/35>.42))||(m.sup<27&&(g[s].sup>=27||e.norm()*i/35>.84)))return false;
   }
   return true;
  };
  V p=c;
  for(int i=t;i!=s;i=g[i].p){
   V e=pos(i)-c;
   if(e.norm()>3.6)continue;
   if(clear(e)){
    e*=std::min(1.,(1.24+.55*u.dot(e.normalized()))/e.norm());
    bool ok=true;
    for(int k=1;k<=14&&ok;k++)ok=safe(c+e*(k/14.));
    for(double t:{-.4,-.2,0.,.2,.4}){
     double l=1-std::abs(t);
     if(!safe(c+(b-c)*(l*l*l/6+std::max(0.,-t))+e*(l*l*l/6+std::max(0.,t))))ok=false;
    }
    if(ok||(e.norm()<.36&&safe(c+e))){p+=e;break;}
   }
  }
  for(int i:q)g[i].p=0;
  return p;
 }
public:
 std::string name()const override{return "SplineFrontier";}
 void reset(const O&o)override{
  lo=o.box_min;
  int x=o.dims[0]/2,y=o.dims[1]/2,z=o.dims[2]/2;
  w=x+12;h=w*(y+12);r=6*(1+w+h);n=h*(z+12);
  g.assign(n,{});q.clear();occ.assign(o.dims.prod(),0);
  for(int i=0;i<n;i++){
   int a=i%w,b=i%h/w,c=i/h;
   if(a<8||a>=x+4||b<8||b>=y+4||c<8||c>=z+4)g[i].b=1;
  }
  a=b=c=d=o.pos;
  auto R=o.quat.toRotationMatrix();
  yaw=atan2(R(1,0),R(0,0));
  scan(o);
 }
 sim::ControlSetpoint compute(const O&o)override{
  if(o.scan_updated)scan(o);
  if(o.step%K==0){a=b;b=c;c=d;d=next();}
  double t=double(o.step%K)/K,T=.02*K;
  V p=(a+4*b+c)/6,v=(c-a)/2,x=a-2*b+c,j=d-c*3+b*3-a;
  return {p+t*(v+t*(x*.5+t*j/6)),(v+t*(x+.5*t*j))/T,(x+t*j)/(T*T),yaw,0,true};
 }
};
