#include "wire.hpp"
#ifdef HL_CANDIDATE
#include "candidate.hpp"
#else
#include "seed_policy.hpp"
#endif
#include <chrono>
#include <ctime>
#include <sys/resource.h>
#include <iostream>
int main() {
  using namespace sim;
  using Clock=std::chrono::steady_clock;
  try {
    ExplorationPolicy policy;
    std::vector<ExplorationRay> rays;
    std::vector<VoxelDelta> changes;
    for(int tick=-1;;tick++){
      Wire w;w.reading=true;
      try {w.transfer(3);} catch(...) {return 0;}
      ExplorationObservation o{};
      w.header(o);
      if(o.step!=unsigned(std::max(0,tick)) || o.scan_id!=o.step/5 ||
         o.scan_updated!=(tick<0||(tick>0&&tick%5==0))) return 2;
      rays.resize(o.ray_count);changes.resize(o.delta_count);
      for(auto& r:rays) w.ray(r);
      for(auto& d:changes) w.delta(d);
      o.rays=rays.empty()?nullptr:rays.data(); o.delta=changes.empty()?nullptr:changes.data();
      ControlSetpoint u{Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),0,0,true};
      auto before=Clock::now();
      if(tick<0) policy.reset(o); else u=policy.compute(o);
      double ms=std::chrono::duration<double,std::milli>(Clock::now()-before).count();
      rusage ru{};getrusage(RUSAGE_CHILDREN,&ru);
      double cpu=std::clock()/double(CLOCKS_PER_SEC)+ru.ru_utime.tv_sec+ru.ru_stime.tv_sec+
         1e-6*(ru.ru_utime.tv_usec+ru.ru_stime.tv_usec);
      int replan=0;
#ifdef POLICY_TIMING
      replan=policy.replanned();
#endif
      Wire out;out.result(u,ms,cpu,replan);out.transfer(3);
    }
  } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
