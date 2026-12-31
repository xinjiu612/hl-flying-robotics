#pragma once
#include "world/world.hpp"
#include <algorithm>
namespace sim {
struct Reachable {
  std::vector<uint8_t> mask;
  int count=0;
  Reachable(const World&,V start);
};
inline double score(bool safe, double H,double t90,double t95,double auc,double final) {
  return safe?100*((t90<0?0:.35+.2*(1-t90/H))+(t95<0?0:.2+.1*(1-t95/H))+.1*auc+.05*final):0;
}
// base = score(safe,H,t90,t95,auc,final). RMS inputs use m/s^3 for jerk
// and command rate, rad/s for roll/pitch magnitude and body yaw rate.
// Each linear penalty saturates independently. An unsafe episode always scores zero.
inline double smooth_score(bool safe,double base,double jerk_rms,double omega_xy_rms,
                           double yaw_rate_rms,double cmd_acc_step_rms) {
  const double jerk_pen=14.0*std::clamp((jerk_rms-3.0)/14.0,0.0,1.0);
  const double tilt_pen=6.0*std::clamp((omega_xy_rms-0.30)/1.00,0.0,1.0);
  const double yaw_pen=4.0*std::clamp((yaw_rate_rms-0.85)/0.70,0.0,1.0);
  const double cmd_pen=4.0*std::clamp((cmd_acc_step_rms-4.0)/16.0,0.0,1.0);
  return safe?std::max(0.0,base-jerk_pen-tilt_pen-yaw_pen-cmd_pen):0.0;
}
}
