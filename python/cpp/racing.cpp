#include "lab.hpp"
#include "random_course.hpp"
#include "drone_racing/race.hpp"
// Procedural courses have their own arena fit and per-gate height tests.
#include "procedural_racing/race.hpp"
#define Policy RacingPerf
#include "procedural_racing/hl_racing_perf.hpp"
#undef Policy
#define Policy RacingCompact
#include "procedural_racing/hl_racing_compact.hpp"
#undef Policy
namespace lab {
struct Race : Session {
  racing::Course course;
  std::unique_ptr<procedural::Course> alternate;
  racing::RacingPerf perf;
  racing::RacingCompact compact;
  bool useCompact;
  struct Pilot {racing::State s; int gates=0,tick=0,status=0;};
  Pilot p;
  Race(const Json& j):course(racing::load(j)),useCompact(j["policy"].num()) {
    if(j.has("procedural")&&j["procedural"].num()) {
      alternate=std::make_unique<procedural::Course>(procedural::load(j));
      // Display coordinates are x, -y, -z. Reverse the corresponding limits.
      const auto& lo=alternate->lo;
      const auto& hi=alternate->hi;
      point(40,V(lo.x(),-hi.y(),-hi.z()));
      point(43,V(hi.x(),-lo.y(),-lo.z()));
      if(j.has("family")) family=j["family"].str();
    }
    p.s=course.start;
    for(auto& g:course.gates) geometry.insert(geometry.end(),{g.x.x(),-g.x.y(),-g.x.z(),-g.yaw});
  }
  void tick() override {
    auto i=p.gates%course.gates.size();
    auto obs=alternate?procedural::observe(p.s,*alternate,i):racing::observe(p.s,course,i);
    auto a=compute([&]{return useCompact?compact(obs):perf(obs);});
    for(float v:a) if(!std::isfinite(v)||std::abs(v)>1) throw std::runtime_error("Invalid motor command");
    auto next=racing::advance(p.s,a,course.params);
    racing::Verdict verdict;
    if(alternate) {
      auto v=procedural::judge(*alternate,i,p.s,next);
      verdict={v.pass,v.failure,v.error,v.margin};
    } else verdict=racing::judge(course,i,p.s,next);
    ++p.tick;
    if(verdict.pass) ++p.gates;
    if(!verdict.failure && p.tick<course.steps) p.s=next;
    if(verdict.failure) p.status=2;
    else if(size_t(p.gates)==course.laps*course.gates.size()) p.status=1;
    else if(p.tick>=course.steps) p.status=3;
    done=p.status;
  }
  void snapshot() override {
    auto& s=p.s;
    pose(0,V(s.x.x(),-s.x.y(),-s.x.z()),Eigen::Quaterniond(s.q.w(),s.q.x(),-s.q.y(),-s.q.z()),s.v.norm());
    frame[8]=p.tick*.01;
    frame[12]=p.gates;
    frame[13]=course.laps;
    frame[14]=course.gates.size();
  }
};
Instance race(const Json& j){
  if(!j.has("gates")) return std::make_unique<Race>(courses::generate(j));
  return std::make_unique<Race>(j);
}
}
