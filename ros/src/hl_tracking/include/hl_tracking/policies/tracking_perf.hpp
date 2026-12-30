#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>

// Camera pursuit with a short motion predictor and a local acceleration filter.
class TrackingSeed final : public target_tracking::ITrackingPolicy {
  using V = Eigen::Vector3d;
  using Obs = target_tracking::TrackingObservation;
  V target, velocity, accel, fast, slow, anchor, cmd;
  double age;

  static V cap(V v, double m) { return v/std::max(1.,v.norm()/m); }
  static V flat(V v) { v.z() = 0; return v; }

  // Smooth the velocity innovation on two time scales. The supplied velocity
  // trails accelerating targets, so compensate for this in the short preview.
  void track(const Obs& o) {
    const auto& e = o.estimate;
    if (e.updated) {
      fast += .225*(e.vel-fast);
      slow += .105*(fast-slow);
      accel = cap(5.7*(fast-slow),3.55);
      target = e.pos+.021*accel;
      velocity = cap(fast+.27*accel,4.3);
      if (velocity.dot(accel)>0.) accel *= std::clamp((4.36-velocity.norm())*1.8,.04,1.);
      anchor += .095*(target-anchor);
      age = 0;
    } else {
      age += o.dt;
      target += o.dt*velocity;
      velocity = cap(velocity+o.dt*accel,4.55);
      accel *= .948;
      if (age>1.) velocity *= .988;
    }
  }

  V forecast(double h) const {
    double s = std::min(h,.44);
    return target+h*cap(velocity+s*(1.-.5*s/h)*accel,4.6);
  }

public:
  std::string name() const override { return "hl_lidar"; }
  void reset(const Obs& o) override {
    anchor = target = o.pos+3.*(o.quat*V::UnitX());
    fast = slow = velocity = accel = cmd = V::Zero();
    age = 0;
  }

  sim::ControlSetpoint compute(const Obs& o) override {
    track(o);
    const GridMap& map = *o.map;
    V drag = .0217*o.vel.norm()*o.vel;
    V p = o.pos+.105*o.vel+.006*(cmd-drag);
    V v = o.vel+.115*(cmd-drag);
    V d = forecast(.105)-p;
    V u = flat(d).normalized(), lateral(-u.y(),u.x(),0);
    V rel = velocity+.105*accel-v;
    double r = flat(d).norm();
    double sideways = lateral.dot(rel);
    double rate = sideways/std::max(1.9,r);
    double correction = std::clamp(1.85*(r-2.94),-2.2,1.56);
    double cruise = std::clamp(u.dot(velocity+.105*accel)+correction,-4.5,5.45);
    double forward = 4.5*(cruise-u.dot(v))+.72*u.dot(accel)+.85*sideways*rate;
    double turn = 3.65*(.09*sideways-lateral.dot(v))+.53*rate*u.dot(v);
    double vz = std::clamp(velocity.z()+1.95*d.z(),-1.5,1.5);
    V a = u*forward+lateral*turn+drag;
    a.z() += 4.7*(vz-v.z())+.23*accel.z();
    a = cap(a,4.9);

    // Query the swept region of the flight path and the camera ray.
    V end = cap(forecast(.65)-p,6.);
    V high = end.cwiseMax(v).cwiseMax(0.), low = end.cwiseMin(v).cwiseMin(0.);
    auto points = map.localGridPatch(p+.5*(high+low),.5*(high-low)+V::Constant(1.25));

    // A voxel near a future sightline should stay on its original side.
    // Use a ray towards a recent hit to keep that choice through a dropout.
    V ray = (anchor-p).normalized();
    V steer = V::Zero();
    for (double t:{.23,.40,.61}) {
      V eye = p+t*v+.4*t*t*(a-drag);
      V line = forecast(t+.105)-eye;
      double inv = 1./(.01+line.squaredNorm());
      for (const auto& q:points) {
        double f = (q-eye).dot(line)*inv;
        if (f<.035 || f>.95) continue;
        V b = eye+f*line-q;
        if (b.squaredNorm()>.16) continue;
        V old = p-q, normal = (old-ray*old.dot(ray)).normalized();
        double need = (.315-normal.dot(b))*(1.25-.38*f)/(.075+.38*t*t);
        if (need>steer.norm()) steer = need*normal;
      }
    }
    a += cap(steer,5.8) + u*std::min(1.5,.27*steer.norm());
    if (age>.1 && map.raycast(o.pos,target-o.pos,(target-o.pos).norm()) < (target-o.pos).norm()-.12) {
      a += cap(3.*(anchor-p)-1.5*v,3.);
    }

    // Protect the vertical field of view during both thrust and braking.
    a = cap(a,5.15);
    double pitch = a.dot(u)+(9.81+a.z())*(d.z()+.13*rel.z())/std::max(1.9,r);
    double limit = std::max(2.,4.11+.4*a.z());
    a += (std::clamp(pitch,-limit,limit)-pitch)*u;
    V lo = map.getOrigin(), hi = lo+map.getMapSize();

    // Sweep a constant acceleration arc followed by a coasting segment.
    // The second pass resolves urgent constraints after the longer preview.
    for (int pass=0;pass<2;pass++) {
      for (double t=.14;t<(pass?.9:1.02);t+=.074) {
        double h = t<.41 ? .5*t*t : .41*(t-.205);
        V x = p+t*v+h*(a-drag);
        V delta = flat(forecast(t+.105)-x);
        double zone = 1.88-.29*t;
        if (!pass && delta.norm()<zone) {
          V axis = (delta+std::max(0.,.65-delta.dot(u))*u).normalized();
          a -= axis*((zone-axis.dot(delta))/h);
          a = cap(a,5.55);
          x = p+t*v+h*(a-drag);
        }

        double margin = std::min(.75,.50+.45*t);
        V normal = V::Zero();
        double gap = margin;
        for (const auto& q:points) {
          V b = x-q;
          if (b.squaredNorm()<gap*gap) {
            gap = b.norm();
            normal = b.normalized();
          }
        }
        a += normal*((margin-gap)/h);
        for (int i=0;i<3;i++)
          a[i] += (std::clamp(x[i],lo[i]+.43,hi[i]-.43)-x[i])/h;
        a = cap(a,5.8);
      }
    }
    cmd += .195*(a-cmd);
    return {o.pos,o.vel,cmd,std::atan2(d.y(),d.x()),0.,true};
  }
};
