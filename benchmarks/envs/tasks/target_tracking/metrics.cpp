#include "metrics.hpp"
namespace target_tracking {
double percentile(std::vector<double> v,double p){
 if(v.empty())return 0;
 auto i=v.begin()+std::min(v.size()-1,size_t(ceil(v.size()*p)-1));
 std::nth_element(v.begin(),i,v.end());return *i;
}
void Stats::frame(const View&f,bool captured,double horizontal){
 ++n;visible+=f.visible();band+=f.range>=2&&f.range<=4;near+=f.range<1;horiz+=horizontal<3;
 // One event per contiguous geometric obstruction. Reacquisition also needs FOV.
 if(!f.los){
  lastBlocked=n;
  if(!prevBlocked){++events;awaiting.push_back(n);}
 }
 prevBlocked=!f.los;
 if(f.visible()){
  for(int onset:awaiting)recovered+=n-onset<=100;
  awaiting.clear();
  reacq+=gap>=5;gap=0;
  central+=std::abs(f.u-80)<=20&&std::abs(f.v-45)<=11.25;
  px2+=(f.u-80)*(f.u-80)+(f.v-45)*(f.v-45);
  if(prevVis){image+=50*std::hypot(f.u-lastU,f.v-lastV);++nimage;}
 }else longest=std::max(longest,++gap);
 prevVis=f.visible();lastU=f.u;lastV=f.v;
 fovLoss+=!f.fov;blocked+=!f.los;both+=!f.fov&&!f.los;miss+=f.visible()&&!captured;
 err2+=(f.range-3)*(f.range-3);theta+=f.angle;
 angles.push_back(f.angle*180/M_PI);errors.push_back(std::abs(f.range-3));
}
double Stats::score()const{
 if(end!="horizon")return crash()?-100:-120;
 return 35*success()+.025*visible+.015*band+8*recovery()+6*exp(-sqrt(err2/n)/1.5)
   +6*exp(-theta*180/(M_PI*n*20))+5*exp(-sqrt(jerk/(.002*steps))/30);
}
Obj Stats::result()const{
 return {{"success",success()},{"strict_success",end=="horizon"&&visible==1000},
 {"uninterrupted_success",success()&&longest==0},{"legacy_success",success()},
 {"los_events",events},{"los_recovered",recovered},{"los_recovery",events?Json(recovery()):Json()},
 {"collision_after_los_loss",crash()&&n-lastBlocked<100},{"termination",end},{"collision",crash()},
 {"invalid",end=="invalid"},{"failure",end=="worker"},{"score",score()},{"frames",n},{"duration_s",.002*steps},
 {"visibility",visible*.001},{"visibility_observed",n?Json(double(visible)/n):Json()},{"range_band",band*.001},
 {"range_rmse",n?Json(sqrt(err2/n)):Json()},{"center_deg",n?Json(theta*180/M_PI/n):Json()},
 {"jerk_rms",steps?Json(sqrt(jerk/(steps*.002))):Json()},{"norm_jerk",jerk/std::max(length,1e-6)},
 {"longest_gap",std::max(longest,gap+1000-n)},{"close_ticks",near},{"blocked",blocked},{"offscreen",fovLoss},
 {"both",both},{"misses",miss},{"reacquisitions",reacq},{"minimum_margin",margin},{"path_m",length},
 {"speed_peak",vmax},{"acc_peak",amax},{"speed_over_s",overV*.002},{"acc_over_s",overA*.002},
 {"saturation_ticks",clipped},{"horizontal_under_3",horiz*.001},{"center_p95_deg",percentile(angles,.95)},
 {"range_p95_m",percentile(errors,.95)},{"pixel_rms",visible?Json(sqrt(px2/visible)):Json()},
 {"central",central*.001},{"image_px_s",nimage?Json(image/nimage):Json()},
 {"cmd_delta2",cmd2/std::max(n,1)},{"yaw_slew",yawSlew/std::max(n,1)}};
}
}
