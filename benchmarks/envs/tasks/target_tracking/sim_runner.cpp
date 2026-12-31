#include "replay.hpp"
#include <chrono>
#include <atomic>
#include <thread>
#include <iostream>
#include <mutex>
#include <numeric>
namespace target_tracking {
void selfTest(Path);
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t){return std::chrono::duration<double,std::milli>(Clock::now()-t).count();}
struct Options{
 Path suite,out,worker;
 std::string policy="hl_lidar",save="0",name;
 int jobs=1,limit=0,stride=1;
};
struct Times{
 std::vector<double> all,plans,loop;
 double reset=0;
 void add(const Times&t){
  all.insert(all.end(),t.all.begin(),t.all.end());plans.insert(plans.end(),t.plans.begin(),t.plans.end());
  loop.insert(loop.end(),t.loop.begin(),t.loop.end());reset+=t.reset;
 }
 Obj summary()const{
  return {{"calls",int(all.size())},{"p50_ms",percentile(all,.5)},{"p95_ms",percentile(all,.95)},{"max_ms",percentile(all,1)},
   {"over20_pct",100.*std::count_if(all.begin(),all.end(),[](double v){return v>20;})/std::max<size_t>(1,all.size())},
   {"plan_p50_ms",percentile(plans,.5)},{"plan_p95_ms",percentile(plans,.95)},
   {"loop_p50_ms",percentile(loop,.5)},{"loop_p95_ms",percentile(loop,.95)},{"reset_total_ms",reset}};
 }
};
Obj run(const Options&opt,const Json&s,std::shared_ptr<const World> w,bool save,Times&times){
 auto t=std::make_shared<Tape>(loadTape(s,opt.suite.parent_path()));
 V start=rotate(s["start"].vec(),s["rotation_quarters"].num());
 Episode ep;ep.reset(w,t,start,s["noise_seed"].num(),save);
 if(!ep.view.visible()||std::abs(ep.view.range-3)>1e-6)throw std::runtime_error("spawn");
 Replay replay;int attempts=0,ok=0,old=0,brake=0,corridors=0,iters=0,capped=0;
 std::array<int,6> stages{};std::map<int,int> codes;
 auto begin=Clock::now();
 try{
  Remote client(opt.worker);Diagnostics d;
  client.call(ep.obs,ep.delta,d,true);times.reset=elapsed(begin);
  while(!ep.done()){
   auto tick=Clock::now();
   auto u=client.call(ep.obs,ep.obs.step?ep.delta:std::vector<int>{},d);
   bool clipped=false;auto valid=u;double yaw=ep.commanded;
   bool good=constrain(valid,ep.state.pos,yaw,clipped);
   double ms=elapsed(tick);times.all.push_back(ms);
   if(d.attempt){times.plans.push_back(ms);++stages.at(d.stage);}
   attempts+=d.attempt;ok+=d.success;old+=d.continued;brake+=d.brake;
   if(d.stage>=3)++codes[d.code];
   corridors+=d.corridors;iters+=d.iterations;capped+=d.iterations==128;
   if(save)replay.capture(ep,d,ms,good?&u:nullptr);
   ep.step(u);times.loop.push_back(elapsed(tick));
  }
 }catch(const std::exception&ex){
  std::cerr<<s["id"].str()<<" "<<ex.what()<<std::endl;ep.stats.end="worker";
 }
 Obj r=ep.stats.result();
 for(auto k:{"id","group_id","family","density","map_type","map_size","voxel_hash","target_tape_hash","target_speed_m_s","d_des","target_radius","robot_radius","rotation_quarters","sensing_radius"})r[k]=s[k];
 r["schema_version"]="tt2";r["task"]="target_tracking";r["policy"]=opt.policy;r["suite"]=opt.name;r["sensor_mode"]="lidar";
 r["base_map_id"]=s["group_id"];r["start"]=start;r["goal"]=t->front();
 r["replans"]=attempts;r["plan_success"]=ok;r["continued"]=old;r["brake"]=brake;
 r["search_fail"]=stages[1];r["corridor_fail"]=stages[2];r["opt_fail"]=stages[3];r["check_fail"]=stages[4];
 r["corridors"]=corridors;r["iterations"]=iters;r["iteration_cap"]=capped;r["timing"]=times.summary();
 Obj counts;for(auto&[code,n]:codes)counts[std::to_string(code)]=n;r["solver_codes"]=counts;
 std::string file=save?"trajectories/"+s["id"].str()+".json":"";
 r["trajectory_file"]=file;
 if(save){replay.capture(ep,{},0,nullptr,true);replay.save(ep,r,opt.out/file);}
 return r;
}
int mainImpl(int argc,char**argv){
 Options o;o.worker=Path(argv[0]).parent_path()/"policy_worker";
 if(argc==2&&std::string(argv[1])=="--self-test"){selfTest(o.worker.parent_path()/"hover_worker");return 0;}
 for(int i=1;i<argc;i+=2){
  if(i+1>=argc)throw std::runtime_error("missing value");
  std::string k=argv[i],v=argv[i+1];
  if(k=="--suite")o.suite=v;else if(k=="--out-dir")o.out=v;
  else if(k=="--jobs")o.jobs=stoi(v);else if(k=="--limit")o.limit=stoi(v);
  else if(k=="--stride")o.stride=stoi(v);else if(k=="--policy")o.policy=v;
  else if(k=="--worker")o.worker=v;else if(k=="--save-trajectories")o.save=v;
  else if(k!="--mode"||v!="lidar")throw std::runtime_error("bad argument "+k);
 }
 Json::require(o.jobs>=1&&o.jobs<=4&&o.stride>=1&&o.limit>=0&&!o.out.empty()&&std::filesystem::exists(o.worker));
 if(o.worker.filename()=="policy_worker")Json::require(o.policy=="hl_lidar");
 else Json::require(o.worker.filename()==o.policy);
 Json::require(o.save=="0"||o.save=="1"||o.save=="selected");
 auto suite=readJson(o.suite);o.name=suite["suite"].str();
 const auto&cases=suite["scenarios"].arr();Json::require(!cases.empty());
 std::vector<size_t> ids;
 for(size_t j=0;j<cases.size()&&(!o.limit||int(ids.size())<o.limit);j+=o.stride)ids.push_back(j);
 std::filesystem::create_directories(o.out);
 if(o.save!="0")std::filesystem::create_directories(o.out/"trajectories");
 Json::Arr results(ids.size());std::vector<Times> times(ids.size());
 std::atomic<size_t> next{0};std::mutex log;std::exception_ptr failure;
 std::vector<std::thread> pool;
 auto worker=[&]{
  try{
   for(;;){
    size_t i=next.fetch_add(3);if(i>=ids.size())break;
    std::shared_ptr<const World> world;
    for(size_t j=i;j<std::min(i+3,ids.size());j++){
     const auto&s=cases[ids[j]];
     if(!world||world->fingerprint!=s["voxel_hash"].str())world=std::make_shared<World>(makeWorld(s));
     results[j]=run(o,s,world,o.save=="1"||(o.save=="selected"&&ids[j]<15&&ids[j]%3==1),times[j]);
     std::lock_guard<std::mutex> guard(log);
     std::cout<<j+1<<'/'<<ids.size()<<" "<<s["id"].str()<<" "<<results[j]["termination"].str()<<" plans="<<results[j]["plan_success"].num()<<"/"<<results[j]["replans"].num()<<std::endl;
    }
   }
  }catch(...){std::lock_guard<std::mutex> guard(log);failure=std::current_exception();next=ids.size();}
 };
 for(int j=1;j<o.jobs;j++)pool.emplace_back(worker);
 worker();for(auto&th:pool)th.join();if(failure)std::rethrow_exception(failure);
 Times total;for(auto&t:times)total.add(t);
 Obj aggregate=total.summary();
 for(auto key:{"success","strict_success","uninterrupted_success","legacy_success","blocked","los_events","los_recovered","visibility","range_band","range_rmse","center_deg","collision","jerk_rms","invalid","failure","score"}){
  double sum=0;int n=0;
  for(auto&r:results)if(r[key].data.index()!=0){sum+=r[key].num();++n;}
  aggregate[key]=n?Json(sum/n):Json();
 }
 int events=0,recovered=0;
 for(const auto& row:results){events+=row["los_events"].num();recovered+=row["los_recovered"].num();}
 aggregate["los_recovery"]=events?Json(double(recovered)/events):Json();
 aggregate["episodes"]=int(ids.size());Json(aggregate).write(std::cout);std::cout<<std::endl;
 Obj summary{{"task","target_tracking"},{"suite",o.name},{"policy",o.policy},{"sensor_mode","lidar"},{"jobs",o.jobs},{"aggregate",aggregate},{"episodes",std::move(results)}};
 Json(std::move(summary)).save(o.out/"summary.json",15);
 if(o.jobs==1){
  std::ofstream out(o.out/"latencies_ms.bin",std::ios::binary);
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out.write(reinterpret_cast<const char*>(total.all.data()),total.all.size()*sizeof(double));
  out.close();
 }
 return 0;
}
}
int main(int argc,char**argv){
 try{return target_tracking::mainImpl(argc,argv);}
 catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
