#include "replay.hpp"
namespace target_tracking {
void Replay::capture(const Episode&e,Diagnostics d,double ms,const ControlSetpoint*raw,bool terminal){
 const auto&s=e.state;const auto&t=*e.tape;
 int i=e.stats.steps;
 V q=t[i];V vel=(t[std::min(i+1,10000)]-t[std::max(i-1,0)])*(i==0||i==10000?500:250);
 auto f=terminal?project(*e.world,s.pos,s.quat,q):e.view;
 auto&a=e.obs.estimate;
 const auto&r=s.quat;
 Obj row{{"p",s.pos},{"v",s.vel},{"a",s.acc},{"quat",Json::Arr{r.x(),r.y(),r.z(),r.w()}},
 {"t",s.sim_time},{"ms",ms},{"target_p",q},{"target_v",vel},{"visible",f.visible()},
 {"fov_ok",f.fov},{"los_ok",f.los},{"range_m",f.range},{"bearing_deg",f.angle*180/M_PI},
 {"occluder_p",!f.los&&f.hit>=0?Json(e.world->center(f.hit)):Json()},
 {"hit_received",!terminal&&a.updated},{"estimate_age_s",!terminal&&a.valid?Json(a.age_s):Json()},
 {"estimate_p",!terminal&&a.valid?Json(a.pos):Json()},{"replan",bool(d.attempt)},{"plan_ok",bool(d.success)},
 {"clr",std::min(e.world->distance(s.pos,s.pos,7)-.25,f.range-.45)},{"terminal",terminal}};
 if(raw){
  row["raw"]=Json::Arr{raw->des_pos,raw->des_vel,raw->des_acc,raw->des_yaw,raw->des_yaw_dot};
  auto u=*raw;double y=e.commanded;bool clip=false;
  if(constrain(u,s.pos,y,clip))row["applied"]=Json::Arr{u.des_pos,u.des_vel,u.des_acc,u.des_yaw,u.des_yaw_dot};
 }
 samples.emplace_back(std::move(row));
 if(!terminal)for(int id:e.observed){
  auto&v=hits[id];if(v.empty()||v.back()+1<s.step)v.insert(v.end(),{s.step,s.step});else v.back()=s.step;
 }
}
void Replay::save(const Episode&e,Obj row,Path file){
 auto ids=e.world->preview(e.state.pos);
 std::vector<int> observed;
 for(auto&it:hits)observed.push_back(it.first);
 size_t n=std::min<size_t>(6500,observed.size());
 for(size_t i=0;i<n;++i)ids.push_back(observed[i*observed.size()/n]);
 std::sort(ids.begin(),ids.end());ids.erase(std::unique(ids.begin(),ids.end()),ids.end());
 Json::Arr xyz,intervals;
 for(int id:ids){
  xyz.emplace_back(e.world->center(id));Json::Arr v;
  for(int k:hits[id])v.emplace_back(k);
  intervals.emplace_back(std::move(v));
 }
 row["samples"]=std::move(samples);row["obstacles_xyz"]=std::move(xyz);row["hit_intervals"]=std::move(intervals);
 row["scan_count"]=e.stats.n;row["scan_period_s"]=.02;
 Json(std::move(row)).save(file,12);
}
}
