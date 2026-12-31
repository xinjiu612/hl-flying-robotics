#pragma once
#include "estimator.hpp"
#include "metrics.hpp"
#include "physics/loop.hpp"
namespace target_tracking {
double yawOf(const Eigen::Quaterniond&);
V cap(V,double);
bool constrain(ControlSetpoint&,V,double&,bool&);
struct Episode {
 std::shared_ptr<const World> world;
 std::shared_ptr<const Tape> tape;
 std::unique_ptr<sim::Flight> plant;
 sim::FlightState state;
 Detector detector;
 Estimator filter;
 GridMap map;
 TrackingObservation obs;
 Stats stats;
 View view;
 V lastAcc=V::Zero();
 double commanded=0;
 ControlSetpoint applied;
 std::vector<int> delta;
 std::vector<int> observed;
 bool record=false;
 void reset(std::shared_ptr<const World>,std::shared_ptr<const Tape>,V,unsigned,bool=false);
 void scan();
 void observe();
 bool step(ControlSetpoint);
 bool done()const{return !stats.end.empty();}
};
}
