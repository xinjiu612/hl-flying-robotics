#pragma once
struct Config {
  int K=8;
  double vmax=6, amax=6, rhoT=100, rhoP=10000, rhoV=1000, rhoA=1000;
  double rhoTracking=1000, rhosVisibility=10000, theta_clearance=.8;
  double clearance_d=.2, tolerance_d=.3, tracking_dist=3, tracking_dur=3, tracking_dt=.2;
};
