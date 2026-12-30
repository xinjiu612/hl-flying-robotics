#include "estimator.hpp"
namespace target_tracking {
TrackEstimate Estimator::update(int k,const Packet& m){
 constexpr double dt=.02,R=.0025;
 TrackEstimate out;
 if(m.tick<0)return out;
 if(m.tick!=k-2)throw std::logic_error("bad packet age");
 if(last>=0){
  p+=v*dt;
  Eigen::Matrix2d A=Eigen::Matrix2d::Identity();A(0,1)=dt;
  Eigen::Vector2d g(dt*dt/2,dt);
  cov=A*cov*A.transpose()+9*g*g.transpose();
  if(m.hit){
   Eigen::Vector2d K=cov.col(0)/(cov(0,0)+R);
   V residual=m.measurement-p;p+=K.x()*residual;v+=K.y()*residual;
   Eigen::Matrix2d L=Eigen::Matrix2d::Identity();L.col(0)-=K;
   cov=L*cov*L.transpose()+R*K*K.transpose();
  }
 }else if(m.hit){p=m.measurement;v.setZero();cov<<R,0,0,9;}
 if(m.hit)last=m.tick;
 if(last<0||k-last>50){last=-1;return out;}
 out.valid=true;out.updated=m.hit;out.last_hit_s=last*dt;out.age_s=(k-last)*dt;
 out.pos=p+2*dt*v;out.vel=v/std::max(1.,v.norm()/5.5);
 for(int i=0;i<16;++i)out.forecast[i]=out.pos+.2*i*out.vel;
 return out;
}
}
