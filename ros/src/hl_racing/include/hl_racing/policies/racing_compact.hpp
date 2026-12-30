#pragma once
#include "interface.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace racing {
struct Policy {
  using Vec = Eigen::Vector3f;
  Vec start, entry, exit, last;
  float t=0, duration=1, first=0, lag=.33f;
  using Four = Eigen::Array4f;

  Action operator()(const Observation &o) {
    using std::clamp;
    using std::sqrt;
    using std::max;
    using A = Eigen::AngleAxisf;
    Vec x(o[0],o[1],o[2]), v(o[3],o[4],o[5]);
    Vec down(0,0,9.81f);
    auto R = (A(o[8],Vec::UnitZ())*A(o[7],Vec::UnitY())*
                         A(o[6],Vec::UnitX())).toRotationMatrix();

    if (!first || (last-x).norm()>2) {
      t = 0;
      start = x;
      entry = v;
      Vec next(o[16],o[17],o[18]);
      Vec forward(std::cos(o[19]),std::sin(o[19]),0);
      auto cost=[&](Vec mean,Vec u,Vec w,float h) {
        Vec a=(6*mean-4*u-2*w)/h, b=(2*u+4*w-6*mean)/h;
        auto penalty=[&](Vec acc,Vec speed) {
          float f=(acc-down+.45f*speed).norm();
          float risk=max(0.f,f-34), dive=max(0.f,acc.z()-8);
          return .00005f*f*f+.003f*risk*risk+.015f*dive*dive;
        };
        return h+penalty(a,u)+penalty(b,w)+.00003f*(a-b).squaredNorm()/(h*h);
      };
      float best=1e8f;
      for(float h=first?.68f:.96f;h<2.25f;h+=.06f)
        for(float g=.68f;g<2.25f;g+=.07f) {
          Vec l=-x/h,r=next/g,w=forward*clamp(r.dot(forward),7.f,20.f);
          w.z()=r.z()/2;
          Vec a=.375f*((3*l-v)*g+(3*r-w)*h)/(h+g)+.125f*(l+r);
          a.x()=clamp(a.x(),6.5f,20.f);
          a.y()=clamp(a.y(),-3.f,3.f);
          a.z()=clamp(a.z(),-3.f,3.f);
          float score=cost(l,v,a,h)+.8f*cost(r,a,w,g);
          if(score<best) { best=score; duration=h; exit=a; }
        }
    }
    last = x;

    // Cubic tracking with jerk preview.
    float h = duration;
    Vec a = (-6*start/h-4*entry-2*exit)/h;
    Vec j = (12*start/h+6*(entry+exit))/(h*h);
    Vec ref = start+t*(entry+t*(a*.5f+t*j/6));
    Vec speed = entry+t*(a+t*j*.5f);
    Vec force = down-a-(t+.06f)*j+38*(x-ref)+9.5f*(v-speed);
    t += .01f;
    Vec aim = R.transpose()*force, b=R.transpose()*v;
    // Invert rotor inflow.
    float loC=.48f, hiC=8.4f;
    for(int i=0;i<9;i++) {
      float c=.5f*(loC+hiC), h=48.58f*sqrt(c);
      float f=1+3.125f*std::atan2(b.z(),h)+7.225f*std::atan2(b.head<2>().squaredNorm(),h*h);
      if(6.2f*c*f<aim.z()) loC=c;
      else hiC=c;
    }
    float c=.5f*(loC+hiC);
    aim.x()-=b.x()*(.215f*sqrt(c)+.0041f*std::abs(b.x()));
    aim.y()-=b.y()*(.215f*sqrt(c)+.0151f*std::abs(b.y()));
    aim/=max(16.f,aim.norm());
    Four w,L(-.499f,-.378f,.482f,.383f),M(-.205f,.246f,-.202f,.257f),Y(-1,1,1,-1);
    for(int i=0;i<4;i++) w[i]=1.5f*(1+o[12+i]);
    // One spin-up sample identifies the lag.
    if(first>0) { lag=w[0]/first; first=-1; }
    float p=o[9],q=o[10],r=o[11];
    float roll=.4f*(-16*aim.y()-p-(L*w.square()).sum())+.012f*q*r;
    float pitch=.4f*(16*aim.x()-q-(M*w.square()).sum())-.013f*p*r;
    Four lo=(w+lag*(.34175f-w)).square(), hi=(w+lag*(3.1f-w)).square();
    Four z=Four::Constant(c).max(lo).min(hi);
    // Constrained torque and thrust fit.
    for(int k=0;k<32;k++) {
      int i=k%4;
      float e=L[i]*((L*z).sum()-roll)+M[i]*((M*z).sum()-pitch)
             +.12f*(z.sum()-4*c)+.03f*Y[i]*((Y*z).sum()+1.2f*r*sqrt(c));
      z[i]=clamp(z[i]-e/(L[i]*L[i]+M[i]*M[i]+.15f),lo[i],hi[i]);
    }
    Action u;
    for(int i=0;i<4;i++) {
      float target=w[i]+(sqrt(z[i])-w[i])/lag;
      if(!first) first=target;
      float y=clamp((target-.34175f)/2.75825f,0.f,1.f);
      u[i]=sqrt(1+8*y*y)-2;
    }
    return u;
  }
};
}
