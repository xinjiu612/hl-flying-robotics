#include "lab.hpp"
#include "sensors/lidar.hpp"
#include "dynamic_oa/moving_cylinders.hpp"
#include "obstacle_avoidance/hl_lidar_compact.hpp"
#include "obstacle_avoidance/hl_depth_compact.hpp"
#include "dynamic_oa/hl_dyn_lidar_compact.hpp"
// The compact controllers use V for different vector dimensions.
#define V DepthVector
#include "dynamic_oa/hl_dyn_depth_compact.hpp"
#undef V

#define LiDARPolicy PerfLiDARPolicy
#include "dynamic_oa/hl_dyn_lidar_perf.hpp"
#undef LiDARPolicy
#define DepthPolicy PerfDepthPolicy
#include "dynamic_oa/hl_dyn_depth_perf.hpp"
#undef DepthPolicy
#define HLPolicy PerfHLPolicy
#include "obstacle_avoidance/hl_lidar_perf.hpp"
#undef HLPolicy
#define HLPolicy PerfHLPolicy
#include "obstacle_avoidance/hl_depth_perf.hpp"
#undef HLPolicy
namespace lab {
// Best-candidate sampling spreads patrols
// across the arena while keeping the original analytic sensor and swept judge.
static dynamic_oa::Traffic spread(const World& world,const Json& j) {
  using namespace dynamic_oa;
  const auto& opts=j["dynamic_obstacles"];
  int count=opts["count"].num();
  double speed=opts["speed_m_s"].num();
  Json::require(count>=0 && count<=24 && speed>=1 && speed<=4);
  Traffic result;
  if(!count)return result;
  Footprint terrain(world);
  XY half=.425*world.size.head<2>(), start=j["start"].vec().head<2>(), goal=j["goal"].vec().head<2>();
  std::mt19937 rng(opts["seed"].num());
  auto draw=[&](){return rng()/4294967296.;};
  for(int i=0;i<count;i++){
    Patrol best{};
    double score=-1;
    for(int n=0,valid=0;n<6000 && valid<32;n++){
      double a=draw()*2*M_PI, len=n<220?3+draw()*4:n<1200?1.5+draw()*2:.6+draw();
      XY dir(cos(a),sin(a));
      // Sequence the random draws identically under GCC and Clang.
      XY mid{(2*draw()-1)*half.x(),(2*draw()-1)*half.y()};
      Patrol m{mid-.5*len*dir,dir,len,draw()*2*len,speed,.4};
      XY b=mid+.5*len*dir;
      if((mid.cwiseAbs()+.5*len*dir.cwiseAbs()-half).maxCoeff()>0 ||
         chordDistance(m.a-start,b-start)<1.45 || chordDistance(m.a-goal,b-goal)<1.1 ||
         !terrain.free(m.a,b,.42))continue;
      double separation=half.maxCoeff()*3;
      for(const auto& other:result) {
        XY c=other.a+.5*other.length*other.dir;
        separation=std::min({separation,(mid-c).norm(),(m.center(0)-other.center(0)).norm()});
      }
      if(separation<1.)continue;
      ++valid;
      if(separation>score){score=separation;best=m;}
    }
    if(score<0)break; // Densely interlocking forest canopies can exhaust viable corridors.
    result.push_back(best);
  }
  return result;
}
struct Planner : Session {
  std::shared_ptr<World> w;
  FlightState f;
  Flight flight;
  GridMap grid;
  LiDAR laser{false};
  Camera camera{1};
  Frame image;
  dynamic_oa::Traffic traffic;
  std::vector<V> hits;
  dynamic_oa::LiDARPolicy dynamicPolicy;
  dynamic_oa::DepthPolicy dynamicDepth;
  ego_native::HLPolicy staticPolicy;
  yopo_native::HLPolicy depthPolicy;
  dynamic_oa::PerfLiDARPolicy perfLaser;
  dynamic_oa::PerfDepthPolicy perfDepth;
  ego_native::PerfHLPolicy perfStatic;
  yopo_native::PerfHLPolicy perfCamera;
  int mode;
  bool perf;
  bool reset=true;
  double jerkIntegral=0;
  Planner(const Json& j): w(arena(j)),f(initial(j["start"].vec(),j["goal"].vec(),0)),
      flight(f),mode(j["policy"].num()),perf(j["perf"].num()) {
    f.v_max=j["speed"].num(); f.a_max=5;
    if(mode<2) traffic=spread(*w,j);
    if(mode==2) grid.configure(w->size,.15,.25);
    describe(*w);
  }
  template<class O,class P> ControlSetpoint run(O& o,P& policy) {
    static_cast<FlightState&>(o)=f;
    if(reset) policy.reset(o);
    reset=false;
    return compute([&]{return policy.compute(o);});
  }
  ControlSetpoint command() {
    if(mode==0) {
      dynamic_oa::DynamicLiDARObservation o;
      dynamic_oa::lidar(*w,traffic,f.pos,f.sim_time,o.sensing_radius,hits);
      o.scan_hits=hits.data(); o.scan_hit_count=hits.size();
      return perf ? run(o,perfLaser) : run(o,dynamicPolicy);
    }
    if(mode==2) {
      LiDARObservation o;
      laser.sense(*w,f.pos,o.sensing_radius,grid);
      o.map=&grid;
      return perf ? run(o,perfStatic) : run(o,staticPolicy);
    }
    DepthObservation o;
    image=camera.render(*w,f.pos,f.quat.toRotationMatrix());
    o.depth_data=image.data();
    if(mode==1) {
      dynamic_oa::depth(image,traffic,f.pos,f.quat.toRotationMatrix(),f.sim_time,w->size.z());
      return perf ? run(o,perfDepth) : run(o,dynamicDepth);
    }
    return perf ? run(o,perfCamera) : run(o,depthPolicy);
  }
  void tick() override {
    auto u=command(); validate(u); flight.control(u,f);
    for(int i=0;i<10&&!done;i++) {
      V prev=f.pos, acc=f.acc;
      flight.step(f,.002);
      jerkIntegral+=(f.acc-acc).squaredNorm()/.002;
      double t=(10*f.step+i+1)*.002;
      if(w->distance(prev,f.pos,.251)<=.25+1e-10) done=2;
      for(auto& m:traffic) if(m.swept(prev,f.pos,f.sim_time,t)<=.25+1e-10) done=2;
      if(!done && (f.goal-f.pos).norm()<=.5) done=1;
      f.sim_time=t;
    }
    ++f.step;
  }
  void snapshot() override {
    vehicle(f,*w);
    frame[15]=(f.goal-f.pos).norm();
    frame[19]=traffic.size();
    frame.back()=f.sim_time>0 ? std::sqrt(jerkIntegral/f.sim_time) : 0;
    int i=20;
    for(auto& m:traffic) {
      auto p=m.center(f.sim_time);
      Eigen::Vector2d v=(m.center(f.sim_time+.001)-p)*1000;
      frame[9]=std::min(frame[9],float((f.pos.head<2>()-p).norm()-.65));
      frame[i++]=p.x();frame[i++]=p.y();frame[i++]=v.x();frame[i++]=v.y();
    }
  }
};
Instance planner(const Json& j){return std::make_unique<Planner>(j);}
}
