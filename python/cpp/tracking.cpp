#include "lab.hpp"
#include "target_tracking/episode.hpp"
#include "target_tracking/hl_tracking_compact.hpp"
#define TrackingSeed TrackingPerf
#include "target_tracking/hl_tracking_perf.hpp"
#undef TrackingSeed
#include "sensors/lidar.hpp"
#include "obstacle_avoidance/hl_lidar_compact.hpp"
#include <random>

namespace lab {
// Only the target is steered here. The drone uses the original Episode, detector, KF and judge.
struct Tracking : Session {
  target_tracking::Episode e;
  std::shared_ptr<World> w;
  std::shared_ptr<target_tracking::Tape> tape;
  std::unique_ptr<target_tracking::ITrackingPolicy> policy;
  V target, destination;
  // The evader has its own 6-DoF plant and scan history. Only Episode
  // can see the tape, for camera projection and swept collision checks.
  LiDARObservation evader;
  std::unique_ptr<Flight> plant;
  GridMap terrain;
  LiDAR lidar{false};
  ego_native::HLPolicy navigator;
  std::mt19937 rng;
  int leg=0, mapped=0, legStart=0;
  V heading=V::UnitX();
  Tracking(const Json& j):w(arena(j)),target(j["goal"].vec()),rng(unsigned(j["seed"].num()) ^ 0x8e71af03u) {
    describe(*w);
    tape=std::make_shared<target_tracking::Tape>(10001,target);
    e.reset(w,tape,j["start"].vec(),j["seed"].num());
    if(j["policy"].num()) policy=std::make_unique<TrackingPerf>();
    else policy=std::make_unique<TrackingSeed>();
    policy->reset(e.obs);
    static_cast<FlightState&>(evader)=initial(target,target,0);
    evader.v_max=j["speed"].num();
    evader.a_max=5;
    terrain.configure(w->size,.15,.25);
    evader.map=&terrain;
    nextGoal();
    evader.quat=Eigen::AngleAxisd(atan2(heading.y(),heading.x()),V::UnitZ());
    plant=std::make_unique<Flight>(evader);
  }
  void nextGoal() {
    auto draw=[&](){return rng()/4294967296.;};
    // Sample clear endpoints. The policy alone decides how to reach them.
    destination=target;
    for(int i=0;i<600;++i) {
      V p;
      p.x()=27.6*draw()-13.8;
      p.y()=27.6*draw()-13.8;
      p.z()=1.1+3.35*draw();
      V d=p-target;
      double dot=d.normalized().dot(heading);
      if(d.norm()<12 || d.norm()>20 || (!leg?dot<.84:(dot<-.94||dot>.75)))continue;
      if(w->distance(p,p,.81)<.8)continue;
      int hit=-1;
      if(i<300 && w->count) {
        sim::ray(*w,w->toGrid(target),d.normalized(),d.norm(),&hit);
        if(hit<0)continue;
      }
      destination=p;
      heading=d.normalized();
      break;
    }
    evader.goal=destination;
    legStart=evader.step;
    ++leg;
  }
  void flyEvader() {
    if((target-destination).norm()<=1.5 || evader.step-legStart>500)nextGoal();
    lidar.sense(*w,target,evader.sensing_radius,terrain);
    if(!evader.step)navigator.reset(evader);
    auto u=navigator.compute(evader);
    validate(u);
    plant->control(u,evader);
    for(int i=1;i<=10;++i) {
      V prev=evader.pos;
      plant->step(evader,.002);
      if(w->distance(prev,evader.pos,.251)<=.25)done=2;
      (*tape)[e.state.step*10+i]=evader.pos;
    }
    ++evader.step;
    evader.sim_time+=.02;
    target=evader.pos;
  }
  void tick() override {
    flyEvader();
    mapped+=e.delta.size();
    auto u=compute([&]{return policy->compute(e.obs);});
    if(e.step(u) && !done)done=e.stats.end=="horizon"?3:2;
  }
  void snapshot() override {
    vehicle(e.state,*w);
    point(12,target); point(20,destination);
    frame[15]=100.*e.stats.visible/std::max(1,e.stats.n);
    frame[19]=e.view.visible();
    frame[23]=w->distance(target,target);
    frame[24]=w->distance(destination,destination);
    frame[25]=mapped;
    frame[26]=e.stats.blocked;
    frame[27]=e.stats.recovered;
    frame[28]=leg;
    frame[29]=e.stats.margin;
  }
};
Instance tracking(const Json& j){return std::make_unique<Tracking>(j);}
}
