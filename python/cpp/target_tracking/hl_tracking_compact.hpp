#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>

class TrackingSeed final : public target_tracking::ITrackingPolicy {
  using V = Eigen::Vector3d;
  using Obs = target_tracking::TrackingObservation;
  V goal, vel, acc, fast, slow, trail, cmd;

  static V cap(V v, double m) { return v/std::max(1.,v.norm()/m); }
  static V flat(V v) { v.z() = 0; return v; }

  void track(const Obs& o) {
    const auto& e = o.estimate;
    if (e.updated) {
      fast += .225*(e.vel-fast);
      slow += .105*(fast-slow);
      acc = cap(5.7*(fast-slow),3.55);
      goal = e.pos+.021*acc;
      vel = cap(fast+.27*acc,4.3);
      if (vel.dot(acc)>0.) acc *= std::clamp((4.36-vel.norm())*1.8,.04,1.);
      trail += .095*(goal-trail);
    } else {
      goal += o.dt*vel;
      vel = cap(vel+o.dt*acc,4.55);
      acc *= .948;
      if (!e.valid) vel *= .988;
    }
  }

  V ahead(double h) const {
    return goal+h*cap(vel+std::min(.5*h,.32)*acc,4.6);
  }

public:
  std::string name() const override { return "hl_lidar"; }
  void reset(const Obs& o) override {
    trail = goal = o.pos+3.*(o.quat*V::UnitX());
    fast = slow = vel = acc = cmd = V::Zero();
  }

  sim::ControlSetpoint compute(const Obs& o) override {
    using std::clamp;
    track(o);
    auto& map = *o.map;
    V drag = .0217*o.vel.norm()*o.vel;
    V p = o.pos+.11*o.vel;
    V v = o.vel+.115*(cmd-drag);
    V d = ahead(.105)-p;
    V u = flat(d).normalized(), side(-u.y(),u.x(),0);
    V rel = vel+.105*acc-v;
    double r = flat(d).norm(), s = side.dot(rel), rate = s/std::max(1.9,r);
    double offset = clamp(1.85*(r-2.94),-2.2,1.56);
    double radial = 4.5*(clamp(u.dot(vel+.105*acc)+offset,-4.5,5.45)-u.dot(v))+.72*u.dot(acc)+.85*s*rate;
    double turn = 3.65*(.09*s-side.dot(v))+.53*rate*u.dot(v);
    double vz = clamp(vel.z()+1.95*d.z(),-1.5,1.5);
    V a = u*radial+side*turn+drag;
    a.z() += 4.7*(vz-v.z())+.23*acc.z();
    a = cap(a,4.9);

    V end = cap(ahead(.65)-p,6.);
    V top = end.cwiseMax(v).cwiseMax(0.), low = end.cwiseMin(v).cwiseMin(0.);
    auto cells = map.localGridPatch(p+.5*(top+low),.5*(top-low)+V::Constant(1.25));

    V ray = (trail-p).normalized(), steer = V::Zero();
    for (double t:{.23,.40,.61}) {
      V eye = p+t*v+.4*t*t*(a-drag), line = ahead(t+.105)-eye;
      double inv = 1./(.01+line.squaredNorm());
      for (const auto& q:cells) {
        double f = (q-eye).dot(line)*inv;
        if (f<.035 || f>.95) continue;
        V b = eye+f*line-q;
        if (b.squaredNorm()>.16) continue;
        V old = p-q, n = (old-ray*old.dot(ray)).normalized();
        double need = (.315-n.dot(b))*(1.25-.38*f)/(.075+.38*t*t);
        if (need>steer.norm()) steer = need*n;
      }
    }
    a += cap(steer,5.8) + u*std::min(1.5,.27*steer.norm());
    if (o.estimate.age_s>.14) a += cap(3.*(trail-p)-1.5*v,3.);

    a = cap(a,5.15);
    double pitch = a.dot(u)+(9.81+a.z())*(d.z()+.13*rel.z())/std::max(1.9,r);
    double limit = std::max(2.,4.11+.4*a.z());
    a += (clamp(pitch,-limit,limit)-pitch)*u;
    V lo = map.getOrigin(), hi = lo+map.getMapSize();

    for (int pass=0;pass<2;pass++) {
      for (double t=.14;t<(pass?.9:1.02);t+=.074) {
        double h = t<.41 ? .5*t*t : .41*(t-.205);
        V x = p+t*v+h*(a-drag);
        V sep = flat(ahead(t+.105)-x);
        double zone = 1.96-.25*t;
        if (!pass && sep.norm()<zone) {
          V axis = (sep+std::max(0.,.65-sep.dot(u))*u).normalized();
          a -= axis*((zone-axis.dot(sep))/h);
          a = cap(a,5.55);
          x = p+t*v+h*(a-drag);
        }

        double pad = std::min(.75,.50+.45*t), gap = pad;
        V n = V::Zero();
        for (const auto& q:cells) {
          V b = x-q;
          if (b.squaredNorm()<gap*gap) {
            gap = b.norm();
            n = b.normalized();
          }
        }
        a += n*((pad-gap)/h);
        for (int i=0;i<3;i++)
          a[i] += (clamp(x[i],lo[i]+.43,hi[i]-.43)-x[i])/h;
        a = cap(a,5.8);
      }
    }
    cmd += .195*(a-cmd);
    return {o.pos,o.vel,cmd,std::atan2(d.y(),d.x()),0.,true};
  }
};
