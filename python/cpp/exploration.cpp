#include "lab.hpp"
#include <numeric>
#include <random>
#include "autonomous_exploration/layouts.hpp"
#include "autonomous_exploration/sensor.hpp"
#include "autonomous_exploration/hl_exp_lidar_compact.hpp"
#define ExplorationPolicy PerfExplorer
#include "autonomous_exploration/hl_exp_lidar_perf.hpp"
#undef ExplorationPolicy
#define ExplorationPolicy DepthExplorer
#include "autonomous_exploration/hl_exp_depth_perf.hpp"
#undef ExplorationPolicy
#define ExplorationPolicy CompactDepthExplorer
#include "autonomous_exploration/hl_exp_depth_compact.hpp"
#undef ExplorationPolicy
namespace lab {
// Reproduce the exploration benchmark geometry on an integer grid.
// NumPy RandomState's raw uint32 stream is std::mt19937 with scalar seeding.
// Its bounded draws and shuffle here are the benchmark's own algorithms.
namespace maps {
struct Draw {
  std::mt19937 mt;
  int operator()(int n) {
    constexpr uint64_t span=1ull<<32;
    uint32_t x;
    do { x=mt(); } while (x>=span-span%n);
    return x%n;
  }
  template<class T> void shuffle(std::vector<T>& a) {
    for(int i=int(a.size())-1;i>0;--i) std::swap(a[i],a[(*this)(i+1)]);
  }
  std::vector<int> permutation(int n) {
    std::vector<int> v(n);
    std::iota(v.begin(),v.end(),0);
    shuffle(v);
    return v;
  }
};
using Edge=std::pair<int,int>;
std::vector<Edge> graph(Draw& r,int n,int loops,int leaves) {
  std::vector<Edge> edges;
  for(int i=0;i<n*n;++i) for(int j:{i+1,i+n})
    if(j<n*n && (j==i+n || j%n)) edges.emplace_back(i,j);
  for(;;) {
    std::vector<int> stack{r(n*n)}, seen(n*n), degree(n*n);
    seen[stack[0]]=1;
    std::vector<Edge> tree,extra;
    while(!stack.empty()) {
      int i=stack.back(),choices[4],count=0;
      for(int j:{i+1,i-1,i+n,i-n})
        if(j>=0 && j<n*n && !seen[j] && (std::abs(i-j)==n || i/n==j/n)) choices[count++]=j;
      if(!count) {stack.pop_back();continue;}
      int j=choices[r(count)];
      seen[j]=1;
      tree.emplace_back(std::min(i,j),std::max(i,j));
      stack.push_back(j);
    }
    for(auto e:edges) if(std::find(tree.begin(),tree.end(),e)==tree.end()) extra.push_back(e);
    r.shuffle(extra);
    tree.insert(tree.end(),extra.begin(),extra.begin()+loops);
    for(auto [a,b]:tree) {++degree[a];++degree[b];}
    if(std::count(degree.begin(),degree.end(),1)>=leaves) {
      r.shuffle(tree);
      return tree;
    }
  }
}

Json generate(const Json& request,int seed) {
  const auto family=request["map_type"].str();
  struct Spec {const char* name;int x,y,z,horizon;};
  constexpr Spec specs[]={{"rooms",20,20,4,180},{"office",30,24,4,270},
    {"pillar_hall",40,40,6,360},{"maze3d",30,30,6,420},{"cave",40,40,6,480}};
  int index=0;
  while(index<5 && family!=specs[index].name) ++index;
  if(index==5) throw std::runtime_error("Unknown exploration map");
  auto spec=specs[index];
  int X=spec.x*10,Y=spec.y*10,Z=spec.z*10;
  Draw r{std::mt19937(seed)};
  Json::Arr geometry;
  std::vector<I> witnesses;
  I start;
  auto primitive=[&](int kind,I a,I b,int radius) {
    geometry.emplace_back(Json::Arr{kind,V(a.cast<double>()),V(b.cast<double>()),radius});
  };
  auto box=[&](int x,int y,int z,int l,int w,int h,int value=1) {
    primitive(0,{x,y,z},{x+l,y+w,z+h},value);
  };
  if(family=="rooms" || family=="maze3d") {
    bool maze=family=="maze3d";
    int n=maze?10:4, pitch=X/n;
    for(int i=1;i<n;++i) {
      box(i*pitch-1,0,0,2,Y,Z);
      box(0,i*pitch-1,0,X,2,Z);
    }
    int k=0;
    for(auto [i,j]:graph(r,n,maze?4:2,maze?8:3)) {
      int x=i%n*pitch,y=i/n*pitch;
      int offset=maze?15:15+20*r(2),sill=maze?18*(k%3):0;
      int w=maze?14:12,h=maze?21:24;
      if(j==i+1) box(x+pitch-1,y+offset-w/2,sill,2,w,h,0);
      else box(x+offset-w/2,y+pitch-1,sill,w,2,h,0);
      ++k;
    }
    for(int i=0;i<n*n;++i) {
      int x=i%n*pitch,y=i/n*pitch;
      witnesses.emplace_back(x+pitch/2,y+pitch/2,12);
      if(!maze && (i+i/n)%2==0) box(x+17,y+6,0,16,4,20);
    }
    start=witnesses[r(witnesses.size())];
  } else if(family=="office") {
    for(int y:{104,134}) box(0,y,0,X,2,Z);
    for(int side=0;side<2;++side) {
      int y=135*side;
      for(int j=1;j<6;++j) box(j*50-1,y,0,2,105,Z);
      for(int j=0;j<6;++j) {
        int x=j*50, entrance=10+29*r(2);
        box(x+entrance-5,104+30*side,0,11,2,22,0);
        auto furniture=[&](int a,int b,int l,int w,int h) {
          box(x+a,y+(side?b:105-b-w),0,l,w,h);
        };
        furniture(entrance==10?3:18,22,29,2,20);
        furniture(entrance==10?30:18,24,2,15,20);
        furniture(5,57,15,8,8);
        furniture(29,82,15,8,8);
        witnesses.emplace_back(x+24,y+52,12);
      }
    }
    auto order=r.permutation(10);
    for(int i=0;i<3;++i) {
      int k=order[i];
      box((k%5+1)*50-1,k/5*135+40,0,2,11,22,0);
    }
    start={25+r(6)*50,120,12};
  } else if(family=="pillar_hall") {
    auto order=r.permutation(64);
    for(int k=0;k<48;++k) {
      int i=order[k],x=i%8*50+19+r(13),y=i/8*50+19+r(13);
      int h=k%2?20+r(21):Z;
      primitive(1,{x,y,0},{x,y,h},4+r(6));
    }
    for(int k=0;k<4;++k) box(60+200*(k%2),100+200*(k/2),k%2?15:0,80,3,k%2?45:40);
    for(int x:{50,150,250,350}) for(int y:{50,150,250,350}) witnesses.emplace_back(x,y,12);
    start=witnesses[r(witnesses.size())];
  } else {
    for(int i=0;i<25;++i) {
      I p{53+i%5*70+r(15),53+i/5*70+r(15),16+r(3)*14};
      witnesses.push_back(p);
      primitive(2,p,p,18+r(7));
    }
    for(auto [i,j]:graph(r,5,3,4)) {
      I a=witnesses[i],b=witnesses[j],mid=(a+b)/2;
      mid[j==i+1]+=r(23)-11;
      int radius=10+r(4);
      primitive(2,a,mid,radius);
      primitive(2,mid,b,radius);
    }
    start=witnesses[r(witnesses.size())];
  }
  // The three published dev_rot seeds per family draw a final quarter turn.
  int base=200000+index*1000, rot=seed>=base && seed<base+3 ? 1+r(3) : 0;
  if(rot%2) std::swap(spec.x,spec.y);
  auto world=[&](I p) {
    int a=X,b=Y;
    for(int i=0;i<rot;++i) {
      p=I(b-1-p.y(),p.x(),p.z());
      std::swap(a,b);
    }
    return V((p.x()+.5-a/2)/10,(p.y()+.5-b/2)/10,(p.z()+.5)/10);
  };
  Json::Arr checks;
  for(auto p:witnesses) checks.emplace_back(world(p));
  Json::Obj row{{"geometry",std::move(geometry)},{"witnesses",std::move(checks)},
    {"start",world(start)},{"start_yaw",std::remainder((r(4)+rot)*M_PI/2,2*M_PI)},
    {"seed",seed},{"map_type",family},{"map_size",Json::Arr{spec.x,spec.y,spec.z}},
    {"rotation_quarters",rot},{"max_time_s",spec.horizon},{"policy",request["policy"]}};
  for(auto key:{"occupancy_hash","reachable"}) if(request.has(key)) row[key]=request[key];
  return row;
}
struct Reject {};
} // namespace maps

struct Explorer : Session {
  World w;
  FlightState f;
  Flight flight;
  Reachable reachable;
  Scanner scan;
  std::unique_ptr<IExplorationPolicy> policy;
  ExplorationObservation o{};
  int seen=0;
  double yaw, jerkIntegral=0;
  V prevAcc=V::Zero();
  std::vector<unsigned char> rendered;
  Explorer(const Json& j):w(layout(j)),f(initial(j["start"].vec(),V::Zero(),j["start_yaw"].num())),
      flight(f),reachable(w,f.pos),scan(w,j["policy"].num()>=2?ExplorationSensor::Depth:ExplorationSensor::Lidar),
      yaw(j["start_yaw"].num()) {
    if(j.has("reachable") && reachable.count!=j["reachable"].num())throw std::runtime_error("Reachable volume mismatch");
    if(w.distance(f.pos,f.pos,1.)<.75-1e-9) throw maps::Reject{};
    const auto& grid=w.layers[0];
    for(const auto& p:j["witnesses"].arr()) {
      I i=w.toGrid(p.vec()).array().floor().cast<int>();
      if(!grid.inside(i.x(),i.y(),i.z()) || !reachable.mask[grid.index(i.x(),i.y(),i.z())])
        throw maps::Reject{};
    }
    if(j["map_type"].str()=="cave") cavern();
    else describe(w);
    o.box_min=w.origin(); o.box_max=o.box_min+w.size;
    o.dims=(w.size*10).array().round().cast<int>();
    o.horizon_s=j["max_time_s"].num(); o.resolution=.1; o.robot_radius=.25;
    o.v_max=2;o.a_max=3;o.yaw_rate_max=1.57;o.range_max=7;
    o.sensor=j["policy"].num()>=2?ExplorationSensor::Depth:ExplorationSensor::Lidar;
    if(j["policy"].num()==3)policy=std::make_unique<CompactDepthExplorer>();
    else if(j["policy"].num()==2)policy=std::make_unique<DepthExplorer>();
    else if(j["policy"].num()==1)policy=std::make_unique<PerfExplorer>();
    else policy=std::make_unique<ExplorationPolicy>();
    rendered.resize(o.dims.x()*o.dims.y()+o.dims.prod());
    observe(true);
    if(seen*4>reachable.count) throw maps::Reject{};
    // Both sensor suites must start below the benchmark's coverage cap.
    Scanner other(w,o.sensor==ExplorationSensor::Depth?ExplorationSensor::Lidar:ExplorationSensor::Depth);
    other.scan(f.pos,f.quat);
    int initialSeen=0;
    for(auto d:other.changes) initialSeen+=reachable.mask[d.id];
    if(initialSeen*4>reachable.count) throw maps::Reject{};
    policy->reset(o);
  }
  // Send only occupied-to-free faces. Solid rock and the six exterior faces
  // would obscure the tunnels. Back-face culling opens the roof from above.
  void cavern() {
    point(16,w.size);
    const auto& g=w.layers[1];
    for(int z=0;z<g.z;z++)for(int y=0;y<g.y;y++)for(int x=0;x<g.x;x++){
      if(g.at(x,y,z))continue;
      for(int axis=0;axis<3;axis++)for(int sign:{-1,1}){
        I q(x,y,z);q[axis]-=sign;
        if(!g.at(q.x(),q.y(),q.z()))continue;
        V p=w.origin()+.2*V(x+.5,y+.5,z+.5);
        p[axis]-=.1*sign;
        geometry.insert(geometry.end(),{float(p.x()),float(p.y()),float(p.z()),float(sign*(axis+1))});
      }
    }
  }
  void observe(bool update) {
    o.pos=f.pos;o.vel=f.vel;o.acc=f.acc;o.omega=f.omega;o.quat=f.quat;
    o.step=f.step;o.sim_time=f.sim_time;o.scan_id=f.step/5;o.scan_updated=update;
    o.rays=nullptr;o.ray_count=0;o.delta=nullptr;o.delta_count=0;
    if(!update)return;
    scan.scan(f.pos,f.quat);
    o.rays=scan.packet.data();o.ray_count=scan.packet.size();
    o.delta=scan.changes.data();o.delta_count=scan.changes.size();
    const auto& g=w.layers[0];
    for(auto d:scan.changes) {
      bool free=d.state==Evidence::Free;
      if(free)seen+=reachable.mask[d.id];
      // Deduplicate the display at 40 cm. Coverage and policy still use every 10 cm cell.
      int x=d.id%g.x/4*4,y=d.id/g.x%g.y/4*4,z=d.id/g.x/g.y/4*4;
      int id=free?g.index(x,y,0):g.x*g.y+g.index(x,y,z);
      if(rendered[id])continue;
      rendered[id]=1;
      delta.insert(delta.end(),{float(w.origin().x()+x*.1+.2),float(w.origin().y()+y*.1+.2),
                                free?0.f:float(z*.1+.2)});
    }
    if(100LL*seen>=95LL*reachable.count)done=1;
  }
  void tick() override {
    observe(f.step>0 && f.step%5==0);
    if(done)return;
    if(f.sim_time>=o.horizon_s) {done=3;return;}
    auto u=compute([&]{return policy->compute(o);}); validate(u);
    auto cap=[](V v,double m)->V{return v/std::max(1.,v.stableNorm()/m);};
    u.des_pos=f.pos+cap(u.des_pos-f.pos,.5);
    u.des_vel=cap(u.des_vel,2);u.des_acc=cap(u.des_acc,3);
    yaw+=std::clamp(std::remainder(u.des_yaw-yaw,2*M_PI),-.0314,.0314);
    u.des_yaw=yaw;u.des_yaw_dot=std::clamp(u.des_yaw_dot,-1.57,1.57);
    flight.control(u,f);
    for(int i=1;i<=10;++i) {
      V prev=f.pos;flight.step(f,.002);f.sim_time=(10*f.step+i)/500.;
      // Match the benchmark's consecutive post-step samples at 500 Hz.
      if(f.step || i>1) jerkIntegral+=(f.acc-prevAcc).squaredNorm()/.002;
      prevAcc=f.acc;
      if(w.distance(prev,f.pos,.250001)<=.250000001){done=2;break;}
    }
    ++f.step;
  }
  void snapshot() override {
    vehicle(f,w);
    frame[20]=f.sim_time>0?sqrt(jerkIntegral/f.sim_time):0;
    frame[15]=100.*seen/reachable.count;frame[19]=reachable.count;
  }
};
Instance explore(const Json& j){
  double seed=j["seed"].num();
  if(!(seed>=0 && seed<=999999 && std::floor(seed)==seed)) throw std::runtime_error("Invalid map seed");
  for(int retry=0;retry<128;++retry) {
    try {
      if(j.has("geometry")) return std::make_unique<Explorer>(j);
      return std::make_unique<Explorer>(maps::generate(j,int(seed)+retry));
    } catch(const maps::Reject&) {
      if(j.has("geometry")) break;
    }
  }
  throw std::runtime_error("No reachable exploration layout");
}
}
