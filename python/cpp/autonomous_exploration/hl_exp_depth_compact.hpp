#pragma once
#include "interface.hpp"
#include <vector>
class ExplorationPolicy:public sim::IExplorationPolicy{
 using V=Eigen::Vector3d;
 using O=sim::ExplorationObservation;
 struct Cell{int n=0,f=0,c=81,par=0,d=0;float age=0;};
 std::vector<Cell> g;
 std::vector<int> nb,Q[64];
 V start,l,p,t,x,v,a,F[3][38],A[3],goal;
 int X,Y;
 double y,r,h;
 int id(int i,int j,int k){return i+j*X+k*Y;}
 int at(V u){auto m=((u-l)/.3).cast<int>().eval();return id(m[0],m[1],m[2]);}
 V pt(int i){return l+.3*V(i%X+.5,i%Y/X+.5,i/Y+.5);}
 void add(const O&o){
  for(unsigned j=0;j<o.delta_count;j++){
   auto e=o.delta[j];
   int i=e.id,B=o.dims[0],S=B*o.dims[1],u=i%B,b=i%S/B,k=i/S;
   int z=id(u/3+4,b/3+4,k/3+4);
   if(e.state==sim::Evidence::Free){
    g[z].n++;
    for(int d:nb){
     V w=pt(z+d)-o.box_min-.1*V(u+.5,b+.5,k+.5);
     if(w.squaredNorm()<.161)g[z+d].f++;
    }
   }
   else for(int w=-2;w<=2;w++)for(int m=-2;m<=2;m++)for(int n=-2;n<=2;n++){
    int dx=n*3+1-u%3,dy=m*3+1-b%3,dz=w*3+1-k%3;
    int&c=g[z+id(n,m,w)].c;
    c=std::min(c,dx*dx+dy*dy+dz*dz);
   }
  }
 }
 void plan(const O&o){
  int s=at(p),m=s;
  double best=-1;
  for(int d:nb)for(int b:nb)g[s+d+b].age+=.1;
  for(auto&c:g)c.par=0;
  for(auto&q:Q)q.clear();
  Q[0].push_back(s);g[s].par=s;g[s].d=0;
  int count=1;
  for(int D=0;count&&D<5000;D++){
   auto&q=Q[D%64];
   for(int i:q){
    count--;
    if(g[i].d!=D)continue;
    int u=0;
    for(int d:nb){
     if(!d)continue;
     auto&c=g[i+d];
     auto&b=g[i+2*d];
     if(c.c>=10&&b.c>=12&&b.n<12){
      int a=abs(d)<Y/2?6:1;
      u+=a;
      auto&far=g[i+3*d];
      if(far.c>=12&&far.n<10){
       u+=a;
       for(int dz:{-Y,Y})if(g[i+3*d+dz].n<10&&g[i+3*d+dz].c>=12)u+=a;
      }
     }
     if(c.c<25||c.n<18||(c.f<220&&(pt(i+d)-start).norm()>.9))continue;
     int L=D+(abs(d)==1||abs(d)==X||abs(d)==Y?10:15)+(81-c.c)/9+(abs(d)>Y/2?5:0);
     if(!c.par||L<c.d){
      c.par=i;c.d=L;Q[L%64].push_back(i+d);count++;
     }
    }
    if(!u)continue;
    V w=pt(i)-p;
    double f=(u+1)*(1+.32*w.normalized().dot((t-p).normalized())+0.64/((pt(i)-goal).norm()+1))/((D+130)*(1+g[i].age));
    if(f>best)best=f,m=i;
   }
   q.clear();
   if(best*(D+130)>430)break;
  }
  goal=pt(m);
  while(g[m].d>105)m=g[m].par;
  for(;;){
   t=pt(m);
   bool clear=true;
   for(int n=1;n<16;n++){
    auto&c=g[at(p+(t-p)*(n/16.))];
    if(c.c<32||c.n<16||c.f<219)clear=false;
   }
   if(clear||g[m].par==s||m==s)break;
   m=g[m].par;
  }
  V w=t-o.pos;
  double score=-1e6,G[24]={};
  for(int k=0;k<24;k++){
   double b=y+k*.261799;
   for(int j=-3;j<=3;j++){
    V u(.27*cos(b),.27*sin(b),.044*j);
    for(int n=2;n<=23;n++){
     auto&c=g[at(.6*o.pos+.4*p+n*u)];
     if(c.c<=4)break;
     if(c.n<17&&c.c>=10){
      G[k]+=.05*(27-c.n)*std::min(n,11);
      break;
     }
    }
   }
  }
  for(int k=-12;k<=12;k++){
   double b=y+k*.261799,f=9*(cos(b)*w[0]+sin(b)*w[1])-fabs(k)*2.4+k*r*.86;
   for(int j=-2;j<=2;j++)f+=G[(k+j+24)%24]*(1-.2*abs(j));
   if(f>score)score=f,h=b;
  }
 }
public:
 std::string name()const override{return "Survey";}
 void reset(const O&o)override{
  start=o.pos;l=o.box_min-V::Constant(1.2);goal=x=p=t=o.pos;v.setZero();a=v;
  V b=o.quat*V::UnitX();h=y=atan2(b[1],b[0]);r=0;
  X=o.dims[0]/3+9;Y=X*(o.dims[1]/3+9);
  g.assign(Y*(o.dims[2]/3+9),{});nb.clear();
  for(int z=-1;z<=1;z++)for(int j=-1;j<=1;j++)for(int i=-1;i<=1;i++)nb.push_back(id(i,j,z));
  for(int i=0;i<int(g.size());i++)
   if(((pt(i)-o.box_min).cwiseMin(o.box_max-pt(i))).minCoeff()<.41)g[i].c=0;
  for(int j=0;j<3;j++){A[j]=p;for(auto&u:F[j])u=p;}
  add(o);
 }
 sim::ControlSetpoint compute(const O&o)override{
  if(o.scan_updated)add(o);
  if(o.step%20==0)plan(o);
  V u=t-p;
  double d=u.norm();
  p+=.02*std::min({2.3*d,sqrt(3.6*d),1.87})*u.normalized();
  u=p;
  for(int j=0;j<3;j++){
   V&b=F[j][o.step%38];
   A[j]+=(u-b)/38;b=u;u=A[j];
  }
  V w=(u-x)*50;
  a=50*(w-v);x=u;v=w;
  r+=.12*(std::clamp(2.5*(h-y),-.97,.97)-r);y+=.02*r;
  return {x,v,a*std::min(1.,2.95/(a.norm()+1e-6)),y,r,true};
 }
};
