#include "layouts.hpp"
#include "sensor.hpp"
#include <iostream>
#include <random>
namespace sim {
static void check(bool ok) { if(!ok) throw std::runtime_error("Self-test failed"); }
void selfTest() {
  World w(V(4,4,4)); w.build();
  const V p=w.center(w.layers[0].index(8,20,20));
  check(Reachable(w,p).count==39304);
  for(int gap:{0,4,8}) {
    for(int z=0;z<40;z++) for(int y=0;y<40;y++)
      w.layers[0].bits[w.layers[0].index(20,y,z)]=y<20-gap/2||y>=20+gap/2;
    w.build(); Reachable r(w,p);
    const auto& g=w.layers[0];
    check(bool(r.mask[g.index(31,20,20)])==(gap==8));
    std::vector<uint8_t> mask(g.bits.size());
    std::vector<int> queue{g.index(8,20,20)}; mask[queue[0]]=1;
    for(size_t k=0;k<queue.size();k++) for(int d:{1,-1,40,-40,1600,-1600}){
      int i=queue[k]+d;
      if(!mask[i]&&w.distance(w.center(queue[k]),w.center(i),.250001)>.250000001){
        mask[i]=1;queue.push_back(i);
      }
    }
    check(r.mask==mask);
    if(gap==0) for(auto m:{ExplorationSensor::Depth,ExplorationSensor::Lidar}){
      Scanner a(w,m),b(w,m);
      a.scan(p,Eigen::Quaterniond::Identity()); b.scan(p,Eigen::Quaterniond::Identity());
      check(a.packet.size()==(m==ExplorationSensor::Depth?14400:5220));
      check(a.changes.size()==b.changes.size());
      for(size_t k=0;k<a.changes.size();k++){
        auto v=a.changes[k];
        check(v.id%40<=20 && (v.state==Evidence::Occupied)==(v.id%40==20));
        check(v.id==b.changes[k].id && v.state==b.changes[k].state && (!k||v.id>a.changes[k-1].id));
      }
      a.scan(p,Eigen::Quaterniond::Identity());check(a.changes.empty());
      std::mt19937 rng(110);
      for(int j=0;j<10000;j++){
        V dir;
        for(int i=0;i<3;i++) dir[i]=int(rng()%2001)-1000;
        if(!dir.squaredNorm()) continue;
        dir.normalize();
        double t=7;bool hit=false;
        for(int i=0;i<3;i++) if(dir[i]!=0) {
          double bound=i==0&&dir[i]>0?0:w.origin()[i]+(dir[i]>0?4:0);
          double x=(bound-p[i])/dir[i];
          if(x<t){ t=x;hit=i==0&&dir.x()>0; }
        }
        auto ray=a.cast(p,dir);
        check(std::abs(ray.range_m-t)<1e-8 && (ray.hit==hit||std::abs((p+t*dir).x())<1e-8));
      }
    }
  }
  World q(V(10,4,4)); q.fill(80,20,20); q.build();
  Scanner scanner(q,ExplorationSensor::Depth);
  check(scanner.cast(V(-3,.05,2.05),V::UnitX()).hit);
  scanner.changes.clear();scanner.cast(q.center(q.layers[0].index(4,4,4)),V::Ones().normalized());
  for(auto v:scanner.changes) check(v.id%100==v.id/100%40 && v.id%100==v.id/4000);
  check(score(false,10,6,8,.7,.95)==0);
  check(std::abs(score(true,10,-1,-1,.4,.4)-6)<1e-10);
  check(std::abs(score(true,10,6,8,.7,.95)-76.75)<1e-10);
  // Safe score = max(0, base - 14*c((jerk-3)/14) - 6*c((xy-.30)/1)
  //                  - 4*c((yaw-.85)/.70) - 4*c((cmd-4)/16)), c=clamp to [0,1].
  // For unsafe outcomes the score is zero, regardless of the inputs.
  const double base=score(true,10,6,8,.7,.95);
  check(smooth_score(false,base,0,0,0,0)==0);
  check(smooth_score(true,base,3,.30,.85,4)==base);
  check(smooth_score(true,100,0,0,0,0)==100);
  check(std::abs(smooth_score(true,base,10,0,0,0)-(base-7))<1e-10);
  check(std::abs(smooth_score(true,base,0,.80,0,0)-(base-3))<1e-10);
  check(std::abs(smooth_score(true,base,0,0,1.20,0)-(base-2))<1e-10);
  check(std::abs(smooth_score(true,base,0,0,0,12)-(base-2))<1e-10);
  check(smooth_score(true,base,50,5,2,120)==base-28);
  check(smooth_score(true,6,50,5,2,120)==0);
  std::cout<<"PASS smooth score thresholds, slopes, caps and failures\n";
  std::cout<<"PASS swept BFS, walls, slits, dense rays, ties, repeats, scores 0/6/76.75\n";
}
}
