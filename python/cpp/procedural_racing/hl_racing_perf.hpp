#pragma once
#include "interface.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>

namespace racing {
struct Policy {
  using Vec = Eigen::Vector3f;
  using Mat = Eigen::Matrix3f;
  using A = Eigen::AngleAxisf;
  using Four = Eigen::Array4f;
  static float clip(float x, float a, float b) { return std::clamp(x,a,b); }
  static float sqr(float x) { return x*x; }
  static Vec gravity() { return Vec(0,0,9.81f); }

  // All position and velocity state lives in the active gate frame.
  Vec start, entry, exit, last, velocity, wind = Vec::Zero();
  Mat rotation;
  Vec ahead, bias, miss;
  Eigen::Matrix4f cov=Eigen::Matrix4f::Identity();
  float t=0, duration=0, power=0, sum=0, thrust=1, drag=1;
  float lag=.333f, firstCommand=0, yawJump=0;

  // Scaled motors are in krad/s.
  static float inflow(const Vec& b, float spin) {
    float den = 12.144375f*spin;
    return 1+3.12514f*std::atan2(b.z(),den)+
        7.225f*std::atan2(sqr(b.x())+sqr(b.y()),den*den);
  }
  static Vec resistance(Vec b, float spin) {
    return Vec(b.x()*(.0537f*spin+.0041f*std::abs(b.x())),
               b.y()*(.0537f*spin+.0151f*std::abs(b.y())),0);
  }

  void identify(Vec v, bool changed) {
    // Preserve the velocity increment and observer when the target rotates.
    if (changed) {
      Mat turn=A(-yawJump,Vec::UnitZ()).toRotationMatrix();
      rotation=turn*rotation;
      velocity=turn*velocity;
      wind=turn*wind;
      Eigen::Matrix4f transform=Eigen::Matrix4f::Identity();
      transform.topLeftCorner<3,3>()=turn;
      cov=transform*cov*transform.transpose();
    }
    if (power<2) return;
    Vec b=rotation.transpose()*(velocity-wind);
    Vec observed=rotation.transpose()*(gravity()-100*(v-velocity));
    float k=observed.z()/(1.55f*power*std::max(.2f,inflow(b,sum)));
    thrust+=.15f*(clip(k,.7f,1.45f)-thrust);
    // Recursive estimate of three wind components and drag/mass.
    for(int i=0;i<2;++i) {
      float u=rotation.col(i).dot(velocity-wind);
      float d=.0537f*sum, e=std::abs(u)*(i?.0151f:.0041f);
      Eigen::Vector4f row;
      row.head<3>()=-drag*(d+2*e)*rotation.col(i);
      row[3]=u*(d+e);
      Eigen::Vector4f ph=cov*row, gain=ph/(.002f+row.dot(ph));
      float err=observed[i]-drag*row[3];
      wind+=gain.head<3>()*err;
      drag=clip(drag+gain[3]*err,.55f,1.6f);
      cov-=gain*ph.transpose();
    }
    if(wind.norm()>2.4f) wind=wind.normalized()*2.4f;
  }

  void plan(Vec x, Vec v, Vec next, bool launch, Vec rates, Four w) {
    start=x;
    entry=v;
    ahead=next;
    float d=x.head<2>().norm(), m=next.head<2>().norm();
    Vec forward(std::cos(yawJump),std::sin(yawJump),0);
    auto minimum=[](float length,float dz) {
      return std::max({.35f,length/33.f,.30f*std::sqrt(std::abs(dz)+.3f)});
    };
    float low=launch ? .82f : minimum(d,x.z());
    float low2=minimum(m,next.z());
    // Evaluate two joined cubic transfers. Penalize thrust and jerk beyond a reserve.
    auto cost=[&](Vec avg,Vec a,Vec b,float h) {
      Vec l=(6*avg-4*a-2*b)/h;
      Vec r=(2*a+4*b-6*avg)/h;
      auto bound=[&](Vec acc,Vec vel) {
        Vec force=acc-gravity()+.45f*(vel-wind);
        float need=force.norm();
        return .0000008f*sqr(need)+.00005f*sqr(std::max(0.f,need-72*thrust))
               +.00022f*sqr(std::max(0.f,acc.z()-17));
      };
      return h+bound(l,a)+bound(r,b)+.00000012f*(r-l).squaredNorm()/sqr(h);
    };
    struct Candidate { float score, time; Vec speed; };
    std::array<Candidate,21> choices;
    for(auto &a:choices) a.score=1e9f;
    for(int i=0;i<=20;++i) {
      float h=low+.04f*i;
      Vec left=-x/h;
      for(int k=0;k<=14;++k) {
        float g=low2+.06f*k;
        Vec right=next/g;
        Vec guess=forward*clip(forward.dot(right),8,25);
        guess.z()=.5f*right.z();
        // Blend the acceleration-continuous cubic join with the two mean velocities.
        Vec join=((3*left-v)*g+(3*right-guess)*h)/(2*(h+g));
        join=.75f*join+.125f*(left+right);
        join.x()=clip(join.x(),8.f,clip(2.05f*m,10,28.5f));
        join.y()=clip(join.y(),-3.f,3.f);
        join.z()=clip(join.z(),-3.2f,3.2f);
        // With coincident horizontal centers, exit the frame before reversing.
        if (d<2 || m<2) {
          join.x()=8;
          join.y()=0;
        }
        float score=cost(left,v,join,h)+.8f*cost(right,join,guess,g);
        if(score<choices[i].score) choices[i]={score,h,join};
      }
    }
    std::sort(choices.begin(),choices.end(),[](const Candidate &a,const Candidate &b){
      return a.score<b.score;
    });
    // Evaluation cost is bounded by candidate count and simulated duration.
    // Bias shifts only the reference endpoint. Clearance uses the physical center.
    float best=1e9f, chosen=0, loss=0;
    Vec speed=Vec::Zero();
    float simulatedSeconds=0;
    bias.setZero();
    Vec correction=bias, picked=bias;
    miss.setZero();
    t=0;
    for(const auto &a:choices) {
      if(a.score>=best || (simulatedSeconds>8 && best<choices[0].score+.28f)) break;
      duration=a.time;
      exit=a.speed;
      float score=a.score;
      if(!launch) score+=preview(x,v,rates,w,m);
      simulatedSeconds+=t;
      if(score<best) {
        best=score; chosen=duration; speed=exit;
        picked.setZero(); correction=miss; loss=best-a.score;
      }
      // A second rollout can salvage a short leg by compensating its predicted miss.
      if(!launch && a.score<best && simulatedSeconds<5.5f && miss.norm()>.16f && miss.norm()<.73f) {
        bias=-.88f*miss;
        float retry=a.score+preview(x,v,rates,w,m);
        simulatedSeconds+=t;
        if(retry<best) {
          best=retry; chosen=duration; speed=exit; correction=miss; loss=best-a.score;
          picked=bias;
        }
        bias.setZero();
      }
    }
    duration=chosen;
    exit=speed;
    bias=picked;
    // Refine a marginal passage only when the new forecast improves its score.
    if(!launch && correction.norm()>.165f) {
      bias-=.85f*correction/std::max(1.f,correction.norm()/.65f);
      float improved=preview(x,v,rates,w,m);
      if(improved>.06f && miss.norm()<correction.norm()) {
        Vec old=bias;
        bias-=.8f*miss;
        float retry=preview(x,v,rates,w,m);
        if(retry>=improved) bias=old;
        improved=std::min(improved,retry);
      }
      if(improved>=loss) bias=picked;
    }
    t=0;
  }

  Vec guidance(Vec x, Vec v) {
    float h=duration;
    // Cubic Hermite trajectory with acceleration feedforward and 50 ms jerk lead.
    Vec a=(-6*(start-bias)/h-4*entry-2*exit)/h;
    Vec j=(12*(start-bias)/h+6*(entry+exit))/(h*h);
    Vec ref=start+t*(entry+t*(a*.5f+t*j/6));
    Vec speed=entry+t*(a+t*j*.5f);
    t+=.01f;
    return a+(t+.04f)*j+39*(ref-x)+9.5f*(speed-v);
  }

  Four allocate(Four w, Vec rates, Vec goal, float c) {
    const Four L(-.499f,-.378f,.482f,.383f), M(-.205f,.246f,-.202f,.257f);
    const Four Y(-1,1,1,-1);
    float p=rates.x(), q=rates.y(), r=rates.z();
    float pn=p+(L*w.square()).sum()-.0089f*q*r;
    float qn=q+(M*w.square()).sum()+.0096f*p*r;
    // Predict tilt and rates at the first controllable torque sample.
    Vec rel=goal-.01f*rates.cross(goal);
    float k=std::min(1.6f,1.f+.55f*(1-rel.z()));
    float lp=.39f*(clip(-19*k*rel.y(),-12,12)-pn)+.0089f*qn*r;
    float lq=.39f*(clip(19*k*rel.x(),-12,12)-qn)-.0096f*pn*r;
    float ly=clip(-1.2f*r*std::sqrt(c),-1.1f*c,1.1f*c);
    Four lo=(w+lag*(.34175f-w)).square();
    Four hi=(w+lag*(3.1f-w)).square();
    Four u=Four::Constant(c).max(lo).min(hi);
    // Bounded weighted least squares on next-sample squared speeds.
    float ep=(L*u).sum()-lp, eq=(M*u).sum()-lq;
    float ec=u.sum()-4*c, ey=(Y*u).sum()-ly;
    constexpr float wc=.12f, wy=.033f;
    for(int it=0;it<8;++it) for(int j=0;j<4;++j) {
      int i=(it&1)?3-j:j;
      float d=-(L[i]*ep+M[i]*eq+wc*ec+wy*Y[i]*ey)/(sqr(L[i])+sqr(M[i])+wc+wy);
      d=clip(d,lo[i]-u[i],hi[i]-u[i]);
      u[i]+=d;
      ep+=d*L[i]; eq+=d*M[i]; ec+=d; ey+=d*Y[i];
    }
    return u.sqrt();
  }

  Action operator()(const Observation& o) {
    Vec x(o[0],o[1],o[2]), v(o[3],o[4],o[5]), rates(o[9],o[10],o[11]);
    Four w;
    for(int i=0;i<4;++i) w[i]=1.5f*(1+o[12+i]);
    bool launch=!firstCommand;
    bool changed=!launch && (last-x).norm()>2;
    if (!launch) {
      // From rest, the first rotor response gives the discrete lag coefficient.
      if (!power) lag=clip(w[0]/firstCommand,.22f,.5f);
      identify(v,changed);
    }
    yawJump=o[19];
    last=x;
    velocity=v;
    rotation=(A(o[8],Vec::UnitZ())*A(o[7],Vec::UnitY())*A(o[6],Vec::UnitX())).toRotationMatrix();
    power=w.square().sum();
    sum=w.sum();

    if (launch || changed) plan(x,v,Vec(o[16],o[17],o[18]),launch,rates,w);
    Four desired=control(x,v,rotation,rates,w);
    Action out;
    for(int i=0;i<4;++i) {
      float target=w[i]+(desired[i]-w[i])/lag;
      if(launch && i==0) firstCommand=target;
      float z=clip((target-.34175f)/2.75825f,0,1);
      out[i]=std::sqrt(1+8*z*z)-2;
    }
    return out;
  }

  Four control(Vec x, Vec v, const Mat& R, Vec rates, Four w) {
    Vec b=R.transpose()*(v-wind);
    Vec h=R.transpose()*(gravity()-guidance(x,v));
    // Find the high-speed positive-thrust branch at this inflow.
    float lo=.45f, hi=8.5f;
    for(int i=0;i<9;++i) {
      float c=.5f*(lo+hi);
      if (6.2f*thrust*c*inflow(b,4*std::sqrt(c))<h.z()) lo=c;
      else hi=c;
    }
    float c=.5f*(lo+hi);
    Vec aim=h-drag*resistance(b,4*std::sqrt(c));
    aim/=std::max(19.f,aim.norm());
    return allocate(w,rates,aim,c);
  }

  // Predict the closed-loop passage in the current gate frame.
  float preview(Vec x, Vec v, Vec omega, Four w, float following) {
    using Quat=Eigen::Quaternionf;
    Quat pose(rotation);
    t=0;
    // Check the full slab and the end of the crossing sample separately.
    float edge=0;
    miss.setZero();
    while(t<duration+.2f) {
      Mat R=pose.toRotationMatrix();
      Four u=control(x,v,R,omega,w);
      Vec air=R.transpose()*(v-wind);
      Vec force=drag*resistance(air,w.sum());
      force.z()=1.55f*thrust*inflow(air,w.sum())*w.square().sum();
      Vec y=x+.01f*v;
      if(std::abs(y.x())<.27f && v.x()>0)
        edge=std::max(edge,y.tail<2>().cwiseAbs().maxCoeff());
      if(x.x()<0 && y.x()>0) {
        edge=std::max(edge,(y+v*((.25f-y.x())/std::max(1.f,v.x()))).tail<2>().cwiseAbs().maxCoeff());
        miss=Vec(0,y.y(),y.z());
        Vec normal(std::cos(yawJump),std::sin(yawJump),0);
        // Keep enough room to brake before the next plane in a tight chicane.
        float vn=std::max(0.f,normal.dot(v));
        float depth=normal.dot(ahead-y);
        float brake=following<2?0.f:std::max(0.f,.09f*vn+vn*vn/86-depth);
        return .03f*sqr(brake)+.006f*sqr(std::max(0.f,v.x()-clip(2.15f*following,12,28)))
              +120*sqr(std::max(0.f,edge-.15f))
              +40*sqr(std::max(0.f,y.head<2>().norm()-.255f))+.00028f*(v-exit).squaredNorm()
              +.00008f*omega.squaredNorm();
      }
      x=y;
      v+=.01f*(gravity()-R*force);
      pose=pose*Quat(1,.005f*omega.x(),.005f*omega.y(),.005f*omega.z()).normalized();
      float p=omega.x(),q=omega.y(),r=omega.z();
      Four w2=w.square();
      omega.x()+=(w2*Four(-.499f,-.378f,.482f,.383f)).sum()-.0089f*q*r;
      omega.y()+=(w2*Four(-.205f,.246f,-.202f,.257f)).sum()+.0096f*p*r;
      omega.z()+=((.0338f*w+.324f*(u-w))*Four(-1,1,1,-1)).sum()-.0034f*p*q;
      if(omega.cwiseAbs().maxCoeff()>27) return 8;
      w=u;
    }
    return 8;
  }
};
}
