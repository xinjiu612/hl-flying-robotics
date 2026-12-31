#include "layouts.hpp"
#include "sensor.hpp"
#include "wire.hpp"
#include "physics/loop.hpp"
#include <filesystem>
#include <iostream>
#include <sys/resource.h>
#include <sys/wait.h>
#include <chrono>
#include <csignal>
#include <map>
namespace fs=std::filesystem;
namespace sim {
struct Client {
  int fd=-1;pid_t pid=-1;
  Client(const fs::path& exe,const fs::path& cwd) {
    int s[2];
    if(socketpair(AF_UNIX,SOCK_STREAM,0,s)) throw std::runtime_error("socketpair");
    pid=fork();
    if(pid<0) throw std::runtime_error("fork");
    if(!pid){
      setpgid(0,0);
      close(s[0]);dup2(s[1],3);if(s[1]!=3) close(s[1]);
      if(chdir(cwd.c_str())) _exit(126);
#ifndef __APPLE__
      rlimit limit{2ULL<<30,2ULL<<30};
      if(setrlimit(RLIMIT_AS,&limit)) _exit(126);
#endif
      execl(exe.c_str(),"policy",nullptr);_exit(127);
    }
    close(s[1]);fd=s[0];timeval tv{1,0};
    for(int k:{SO_RCVTIMEO,SO_SNDTIMEO}) setsockopt(fd,SOL_SOCKET,k,&tv,sizeof(tv));
  }
  ~Client(){close(fd);if(pid>0){kill(-pid,SIGKILL);waitpid(pid,nullptr,0);}}
  ControlSetpoint call(ExplorationObservation& o,double& ms,double& cpu,int& replan) {
    Wire w;w.data.reserve(512+o.ray_count*33+o.delta_count*5);w.header(o);
    for(unsigned i=0;i<o.ray_count;i++){auto r=o.rays[i];w.ray(r);}
    for(unsigned i=0;i<o.delta_count;i++){auto d=o.delta[i];w.delta(d);}
    w.transfer(fd);Wire reply;reply.reading=true;reply.transfer(fd);
    ControlSetpoint u{};reply.result(u,ms,cpu,replan);
    return u;
  }
};
Json nullable(double x){return x<0?Json():Json(x);}
Json percentile(std::vector<double> v,double p){
  if(v.empty()) return {};
  std::sort(v.begin(),v.end());return v[std::ceil(v.size()*p)-1];
}
Json episode(const Json& s,ExplorationSensor mode,const fs::path& exe,const fs::path& dir) {
  auto w=layout(s);
  FlightState f;f.pos=s["start"].vec();f.vel.setZero();f.acc.setZero();f.goal.setZero();f.omega.setZero();
  double yaw=s["start_yaw"].num(),H=s["max_time_s"].num();
  f.quat=Eigen::AngleAxisd(yaw,V::UnitZ());f.v_max=2;f.a_max=3;
  Flight flight(f);
  Reachable R(w,f.pos);
  if(s.has("reachable") && R.count!=s["reachable"].num()) throw std::runtime_error("Reachability mismatch");
  Scanner scan(w,mode);
  ExplorationObservation o{};o.box_min=w.origin();o.box_max=o.box_min+w.size;
  o.dims=(w.size*10).array().round().cast<int>();o.horizon_s=H;o.resolution=.1;
  o.robot_radius=.25;o.v_max=2;o.a_max=3;o.yaw_rate_max=1.57;o.range_max=7;o.sensor=mode;
  Client client(exe,dir);
  int seen=0,initial=0,clips=0;
  double t=0,L=0,t85=-1,t90=-1,t95=-1,auc=0,last=0,cov=0,cpu=0;
  std::vector<double> times,plans;
  // Read only the applied commands and post-step state. The reset callback
  // and the initial state are not samples for either finite difference.
  V prev_acc=V::Zero(),prev_cmd=V::Zero();
  int substeps=0,ticks=0;
  double jerk_integral=0,cmd_rate_sq=0,omega_xy_sq=0,yaw_rate_sq=0;
  std::string status="timeout";
  std::ofstream tape(dir/"coverage.jsonl");tape<<std::setprecision(14);
  auto snapshot=[&](){
    Json(Json::Obj{{"time",t},{"seen",seen},{"path",L},{"pos",f.pos},{"coverage",cov}}).write(tape);tape<<'\n';
  };
  for(int step=-1;step<=std::lround(H*50);step++) {
    o.pos=f.pos;o.quat=f.quat;o.vel=f.vel;o.acc=f.acc;o.omega=f.omega;
    o.step=std::max(0,step);o.sim_time=t;o.scan_id=o.step/5;
    o.scan_updated=step<0||(step>0&&step%5==0);
    o.rays=nullptr;o.delta=nullptr;o.ray_count=o.delta_count=0;
    if(o.scan_updated){
      scan.scan(f.pos,f.quat);o.rays=scan.packet.data();o.ray_count=scan.packet.size();
      o.delta_count=scan.changes.size();if(o.delta_count) o.delta=scan.changes.data();
      for(auto d:scan.changes) if(d.state==Evidence::Free) seen+=R.mask[d.id];
      if(step<0) initial=seen;
      auc+=(t-last)*cov;last=t;cov=double(seen)/R.count;
      if(t85<0&&100LL*seen>=85LL*R.count) t85=t;
      if(t90<0&&100LL*seen>=90LL*R.count) t90=t;
      if(t95<0&&100LL*seen>=95LL*R.count) t95=t;
      snapshot();
      if(t95>=0){status="success";break;}
    }
    if(t>=H) break;
    double ms=0;int replan=0;
    ControlSetpoint u{};
    try {u=client.call(o,ms,cpu,replan);}
    catch(const std::exception&){status="policy_failure";break;}
    times.push_back(ms);if(replan) plans.push_back(ms);
    if(ms>1000||cpu>H){status="budget";break;}
    if(step<0) continue;
    if(!u.valid||!u.des_pos.allFinite()||!u.des_vel.allFinite()||!u.des_acc.allFinite()||
       !std::isfinite(u.des_yaw)||!std::isfinite(u.des_yaw_dot)){status="invalid";break;}
    auto clip=[&](V v,double limit)->V{
      double n=v.stableNorm();if(n<=limit) return v;
      clips++;return v*(limit/n);
    };
    u.des_pos=f.pos+clip(u.des_pos-f.pos,.5);u.des_vel=clip(u.des_vel,2);u.des_acc=clip(u.des_acc,3);
    double dy=std::remainder(u.des_yaw-yaw,2*M_PI);
    clips+=std::abs(dy)>.0314||std::abs(u.des_yaw_dot)>1.57;
    yaw+=std::clamp(dy,-.0314,.0314);u.des_yaw=yaw;u.des_yaw_dot=std::clamp(u.des_yaw_dot,-1.57,1.57);
    flight.control(u,f);
    if(ticks>0) cmd_rate_sq+=((u.des_acc-prev_cmd)/.02).squaredNorm();
    prev_cmd=u.des_acc;
    ++ticks;
    for(int k=1;k<=10;k++){
      V from=f.pos;flight.step(f,.002);t=(10*step+k)/500.;
      if(!f.pos.allFinite()||!f.quat.coeffs().allFinite()){status="physics_failure";break;}
      if(substeps>0) jerk_integral+=(f.acc-prev_acc).squaredNorm()/.002;
      prev_acc=f.acc;
      omega_xy_sq+=f.omega.head<2>().squaredNorm();
      yaw_rate_sq+=f.omega.z()*f.omega.z();
      ++substeps;
      L+=(f.pos-from).norm();
      if(w.distance(from,f.pos,.250001)<=.250000001){status="collision";break;}
    }
    if(status!="timeout"){snapshot();break;}
  }
  bool safe=status=="timeout"||status=="success";
  auc=(auc+(H-last)*cov)/H;
  double gain=.001*(seen-initial);
  double jerk_rms=t>0?std::sqrt(jerk_integral/t):0;
  double cmd_acc_step_rms=ticks>1?std::sqrt(cmd_rate_sq/(ticks-1)):0;
  double omega_xy_rms=substeps?std::sqrt(omega_xy_sq/substeps):0;
  double yaw_rate_rms=substeps?std::sqrt(yaw_rate_sq/substeps):0;
  double base=score(safe,H,t90,t95,auc,cov);
  return Json::Obj{{"id",s["id"]},{"map_type",s["map_type"]},{"occupancy_hash",w.fingerprint},
      {"schema_version",1},{"policy",exe.filename().string()},{"mode",mode==ExplorationSensor::Depth?"depth":"lidar"},
      {"H",H},{"terminal",status},{"time",t},{"T85_s",nullable(t85)},{"T90_s",nullable(t90)},{"T95_s",nullable(t95)},
      {"safe90",safe&&t90>=0},{"safe95",safe&&t95>=0},{"C_terminal",cov},{"AUC",auc},{"L_m",L},
      {"reachable",R.count},{"seen",seen},{"initial",initial},{"V_m3",.001*seen},{"rate_m3_s",t>1e-6?Json(gain/t):Json()},
      {"yield_m3_m",L>1e-6?Json(gain/L):Json()},{"score",base},
      {"jerk_rms",jerk_rms},{"cmd_acc_step_rms",cmd_acc_step_rms},
      {"omega_xy_rms",omega_xy_rms},{"yaw_rate_rms",yaw_rate_rms},
      {"smooth_score",smooth_score(safe,base,jerk_rms,omega_xy_rms,yaw_rate_rms,cmd_acc_step_rms)},
      {"callback_p50_ms",percentile(times,.5)},{"callback_p95_ms",percentile(times,.95)},{"plan_count",int(plans.size())},
      {"plan_p50_ms",percentile(plans,.5)},{"plan_p95_ms",percentile(plans,.95)},{"cpu_s",cpu},{"clips",clips}};
}
}
int main(int argc,char** argv) try {
  using namespace sim;
  std::map<std::string,std::string> args;
  bool validateOnly=false;
  for(int i=1;i<argc;i++){
    std::string k=argv[i];
    if(k=="--self-test"){selfTest();return 0;}
    if(k=="--validate"){validateOnly=true;continue;}
    if(++i>=argc) throw std::runtime_error("Missing flag value");
    args[k]=argv[i];
  }
  std::ifstream in(args.at("--suite"));auto suite=Json::parse(in);
  if(validateOnly){
    std::cout<<std::setprecision(17);
    for(auto& s:suite["scenarios"].arr()){
      try {validate(s).write(std::cout);} catch(const std::exception& e){Json(Json::Obj{{"error",e.what()}}).write(std::cout);}
      std::cout<<std::endl;
    }
    return 0;
  }
  int jobs=args.count("--jobs")?std::stoi(args["--jobs"]):1;
  if(jobs<1||jobs>4||(args.count("--render-threads")&&args["--render-threads"]!="1")) throw std::runtime_error("Use 1-4 jobs, serial rendering");
  auto mode=args.at("--mode"),policy=args.at("--policy");
  if(mode!="depth"&&mode!="lidar") throw std::runtime_error("Bad mode");
  if(policy.rfind("hl_",0)==0&&policy!="hl_"+mode) throw std::runtime_error("Sensor mismatch");
  fs::path exe=fs::absolute(argv[0]).parent_path()/policy;
  if(access(exe.c_str(),X_OK)) throw std::runtime_error("Missing executable "+exe.string());
  fs::path out=args.at("--out-dir");
  fs::create_directories(out);
  std::vector<fs::path> dirs;int active=0;
  auto join=[&](){int st; if(wait(&st)<0||st) throw std::runtime_error("Episode failed");--active;};
  for(auto& s:suite["scenarios"].arr()){
    if(args.count("--id")&&args["--id"]!=s["id"].str()) continue;
    auto dir=out/s["id"].str();
    if(!fs::create_directory(dir)) throw std::runtime_error("Output exists "+dir.string());
    dirs.push_back(dir);
    if(active==jobs) join();
    pid_t p=fork();if(p<0) throw std::runtime_error("fork failed");
    if(!p){
      auto result=episode(s,mode=="lidar"?ExplorationSensor::Lidar:ExplorationSensor::Depth,exe,dir);
      result.save((dir/"result.json").string(),16);_exit(0);
    }
    active++;
  }
  while(active) join();
  if(dirs.empty()) throw std::runtime_error("No scenarios");
  std::ofstream rows(out/"episodes.jsonl");rows<<std::setprecision(16);
  int crashes=0,invalid=0,fail=0;double mean=0;
  std::map<std::string,double> means{{"jerk_rms",0},{"cmd_acc_step_rms",0},
      {"omega_xy_rms",0},{"yaw_rate_rms",0},{"smooth_score",0}};
  for(auto& dir:dirs){
    std::ifstream f(dir/"result.json");auto r=Json::parse(f);r.write(rows);rows<<'\n';
    auto status=r["terminal"].str();crashes+=status=="collision";invalid+=status=="invalid";
    fail+=status!="timeout"&&status!="success";mean+=r["score"].num()/dirs.size();
    for(auto& [key,value]:means) value+=r[key].num()/dirs.size();
  }
  Json::Obj totals{{"episodes",int(dirs.size())},{"collisions",crashes},{"invalid",invalid},{"failures",fail},{"mean_score",mean}};
  for(auto& [key,value]:means) totals.emplace("mean_"+key,value);
  Json summary(std::move(totals));
  summary.save((out/"summary.json").string());summary.write(std::cout);std::cout<<std::endl;
  return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
