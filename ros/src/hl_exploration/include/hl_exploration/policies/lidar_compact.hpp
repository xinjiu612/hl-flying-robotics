#pragma once
#include "interface.hpp"
#include <algorithm>
#include <array>
#include <vector>
#include <memory>
struct ExplorationPolicy:sim::IExplorationPolicy{using V=Eigen::Vector3d;
using I=Eigen::Vector3i;
using Obs=sim::ExplorationObservation;
using Byte=unsigned char;
using Tile=std::array<Byte,4096>;
std::vector<std::unique_ptr<Tile>>W;
std::vector<Byte>f;
std::vector<I>X[8];
I dims,size,F;
V G,A,Y,D,B;
double H,M,step,P;
int h,l,e;
bool Q,Z;
std::string name()const override{return"FarSight";
}
bool replanned()const{return Q;
}
Byte&J(I q){q.array()+=16;
uint64_t ao=(q.x()>>4)+uint64_t(F.x())*((q.y()>>4)+uint64_t(F.y())*(q.z()>>4));
auto&aa=W[ao];
if(!aa)aa=std::make_unique<Tile>();
return(*aa)[(q.x()&15)+16*(q.y()&15)+256*(q.z()&15)];
}
int K(I q)const{return q.x()+2+h*(q.y()+2)+l*(q.z()+2);
}
I ap(int id)const{return I(id%h-2,id/h%size.y()-2,id/l-2);
}
V s(int id)const{return(ap(id).cast<double>().array()+.5)*step;
}
void ag(I q,bool aq){int id=K(e==2?I(q/4):I(q/8));
f[id]|=1;
if(!aq)return;
I c=(q.array()+1)/2;
if(e==4&&(J(c)&4))return;
J(c)|=4;
for(auto&d:X[(q.x()&1)+2*(q.y()&1)+4*(q.z()&1)]){I a=c+d;
J(a)|=1;
if((a.array()>=0).all()&&((a.x()&(e-1))==e/2&&(a.y()&(e-1))==e/2&&(a.z()&(e-1))==e/2))f[K(a/e)]|=2;
}
}
void ah(const Obs&o){if(o.delta&&o.delta_count){Z=true;
unsigned x=dims.x(),y=dims.y();
for(unsigned i=0;
i<o.delta_count;
i++){auto d=o.delta[i];
unsigned k=d.id/x;
if(k/y<unsigned(dims.z())&&d.state!=sim::Evidence::Unknown)ag(I(d.id%x,k%y,k/y),d.state==sim::Evidence::Occupied);
}
}
else if(o.rays&&!Z){for(unsigned i=0;
i<o.ray_count;
i++){auto&r=o.rays[i];
double ab=std::min(o.range_max,r.range_m);
for(double t=0;
t<=ab;
t+=step*.65){V p=o.pos-G+t*r.unit_world;
if((p.array()<0).any()||(p.array()>=A.array()).any())break;
f[K((p/step).cast<int>())]|=1;
}
V p=o.pos-G+ab*r.unit_world;
if(r.hit&&ab==r.range_m&&(p.array()>=0).all()&&(p.array()<A.array()).all())ag((p*10).cast<int>(),true);
}
}
}
void reset(const Obs&o)override{G=o.box_min;
A=o.box_max-G;
dims=o.dims;
P=o.v_max;
e=o.range_max>10?4:2;
step=.2*e;
size=(dims.array()+2*e-1)/(2*e)+4;
h=size.x();
l=h*size.y();
f.assign(size_t(l)*size.z(),2);
for(int k=2;
k<size.z()-2;
k++)for(int j=2;
j<size.y()-2;
j++)for(int i=2;
i<h-2;
i++){int id=i+h*j+l*k;
V p=s(id);
if(p.cwiseMin(A-p).minCoeff()>=(e==2?.38:.78))f[id]=0;
}
F=dims.array()/32+3;
W.clear();
W.resize(size_t(F.x())*F.y()*F.z());
for(int i=0;
i<8;
i++){X[i].clear();
V off=V(i&1,(i>>1)&1,i>>2)*.1-V::Constant(.05);
for(int x=-4;
x<=4;
x++)for(int y=-4;
y<=4;
y++)for(int z=-4;
z<=4;
z++){I d(x,y,z);
if((.2*d.cast<double>()+off).norm()<(e==2?.425:.78))X[i].push_back(d);
}
}
auto R=o.quat.toRotationMatrix();
H=atan2(R(1,0),R(0,0));
M=0;
Y=D=o.pos-G;
B.setZero();
Q=Z=false;
ah(o);
}
bool clear(V p,V q){int n=int((q-p).norm()*9)+1;
for(int i=1;
i<=n;
i++){V a=p+(q-p)*(double(i)/n);
if(a.cwiseMin(A-a).minCoeff()<.33||J((a*5).array().round().cast<int>())&1)return false;
if(!(f[K((a/step).cast<int>())]&1))return false;
}
return true;
}
struct ar{int id,ai,S;
}
;
std::vector<ar>u;
void as(V p,V v){p=p.cwiseMax(.01).cwiseMin(A-V::Constant(.01));
V b=p+(e==2?.67:.86)*v+.2*B;
b=b.cwiseMax(.01).cwiseMin(A-V::Constant(.01));
int T=K((b/step).cast<int>());
double m=1e30;
int N=T;
for(int x=-2;
x<=2;
x++)for(int y=-2;
y<=2;
y++)for(int z=-2;
z<=2;
z++){int j=T+x+h*y+l*z;
if((f[j]&3)!=1)continue;
V w=s(j);
double C=(w-b).squaredNorm();
if(C<m&&clear(p,w)){m=C;
N=j;
}
}
if(m==1e30){T=K((p/step).cast<int>());
for(int x=-2;
x<=2;
x++)for(int y=-2;
y<=2;
y++)for(int z=-2;
z<=2;
z++){int j=T+x+h*y+l*z;
if((f[j]&3)!=1)continue;
V w=s(j);
double C=(w-p).squaredNorm();
if(C<m){m=C;
N=j;
}
}
if(m==1e30){D=p;
return;
}
}
int aj[26]={1,-1,h,-h,l,-l}
;
int ac=6,ad[26]{}
;
if(e==2)for(int x=-1;
x<=1;
x++)for(int y=-1;
y<=1;
y++)for(int z=-1;
z<=1;
z++)if(x*x+y*y+z*z==2){ad[ac]=x?x:y*h;
aj[ac++]=x+h*y+l*z;
}
u.clear();
u.push_back({N,-1,0}
);
f[N]|=4;
int U=0;
m=1e30;
double L=step*18;
V at=(v+V(cos(H),sin(H),0)*.4).normalized();
for(int i=0;
i<int(u.size());
i++){auto[id,ai,S]=u[i];
if(S*step>m+L*1.7||i>120000)break;
bool ak=false;
for(int k=0;
k<ac;
k++){int j=id+aj[k];
if(k<6&&!f[j])ak=true;
if((f[j]&7)==1){if(k>=6&&((f[id+ad[k]]&3)==1||(f[j-ad[k]]&3)==1))continue;
if(e==2&&(J(((s(id)+s(j))*2.5).array().round().cast<int>())&1))continue;
f[j]|=4;
u.push_back({j,i,S+1}
);
}
}
if(!ak||f[id]&8)continue;
V w=s(id),ae=w-b;
double al=ae.norm();
if((w-p).norm()<L*(e==2?.32:.54)){f[id]|=8;
continue;
}
int am=0;
for(int x=-1;
x<=1;
x++)for(int y=-1;
y<=1;
y++)for(int z=-1;
z<=1;
z++)am+=!f[id+x+h*y+l*z];
double C=.54*S*step+.3*al-.069*am*L+.32*std::min(L,(w-Y).norm())-.65*L*at.dot(ae)/(al+.2)+(e==2?.35:1.45)*abs(ae.z());
if(C<m){m=C;
U=i;
}
}
for(auto n:u)f[n.id]&=~4;
if(!U){D=p;
return;
}
Y=s(u[U].id);
D=s(N);
for(int i=U;
i>0;
i=u[i].ai){V w=s(u[i].id);
if((w-p).norm()<L*1.65&&clear(p,w)&&clear(b,w)&&(v.norm()<.35||aw(p,v,B,w))){D=w;
break;
}
}
}
static V O(V v,double max){double n=v.norm();
return n>max?V(v*(max/n)):v;
}
V an(V p,V v,V a,V g){double E=P>3?.47:.34;
V au=g-p-(2*E+.08)*v-(E*E+.16*E)*a;
V av=O(2.*au,P*(e==2?.985:.995));
return O((av-v-(2*E+.08)*a)/(E*E),e==2?4.2:4.);
}
bool aw(V p,V v,V a,V g){for(int i=0;
i<22;
i++){V j=an(p,v,a,g);
p+=.075*v+.0028*a;
v+=.075*a;
a+=.075*j;
if(p.cwiseMin(A-p).minCoeff()<.36||(J((p*5).array().round().cast<int>())&1))return false;
}
return true;
}
sim::ControlSetpoint compute(const Obs&o)override{V p=o.pos-G,v=o.vel;
if(o.scan_updated||o.delta_count||o.ray_count)ah(o);
Q=o.step%5==0;
if(Q)as(p,v);
V ax=an(p,v,B,D);
B=O(B+.02*ax,o.a_max>0?o.a_max:4.);
V af=D-p;
double ay=af.head<2>().norm()>.5?remainder(atan2(af.y(),af.x())-H,2*M_PI):(e==4?.6:0);
double max=std::min(1.65,o.yaw_rate_max>0?o.yaw_rate_max:2.);
M+=std::clamp(std::clamp(2.*ay,-max,max)-M,-.08,.08);
H+=.02*M;
V desired=O(v+.16*B,P);
V thrust=B+.022*v.norm()*v-(desired-v).cwiseProduct(V(3.47,3.47,4.08));
return{o.pos,desired,O(thrust,o.a_max>0?o.a_max:4.),H,M,true}
;
}
}
;

