#include "visibility.hpp"
#include "sensors/dda.hpp"
namespace target_tracking {
View project(const World&w,V p,Eigen::Quaterniond r,V q){
 View f;
 V d=q-p,b=r.conjugate()*d;
 f.range=d.norm();f.x=b.x();f.angle=std::atan2(std::hypot(b.y(),b.z()),f.x);
 if(f.x>0){
  f.u=80-80*b.y()/f.x;f.v=45-80*b.z()/f.x;
  f.fov=f.u>=0&&f.u<160&&f.v>=0&&f.v<90;
 }
 if(f.range>0){
  double h=sim::ray(w,w.toGrid(p),d/f.range,f.range,&f.hit);
  f.los=f.hit<0||h>=f.range-1e-6;
 }
 return f;
}
double relativeClearance(V a,V b){
 V d=b-a;
 return (a+d*(d.squaredNorm()?std::clamp(-a.dot(d)/d.squaredNorm(),0.,1.):0.)).norm()-.45;
}
}
