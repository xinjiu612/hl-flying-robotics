#include "sensor.hpp"

namespace sim {
Scanner::Scanner(const World& w, ExplorationSensor m)
    : world(w), mode(m), observed(w.layers[0].bits.size()) {
  if (mode == ExplorationSensor::Lidar) {
    for (int i=0; i<180; ++i) for (int j=-14; j<=14; ++j) {
      double a=i*M_PI/90, b=j*M_PI/72;
      dirs.emplace_back(cos(a)*cos(b),sin(a)*cos(b),sin(b));
    }
  } else {
    for (int v=0; v<90; ++v) for (int u=0; u<160; ++u)
      dirs.push_back(V(1,(80-u)/80.,(45-v)/80.).normalized());
  }
  packet.reserve(dirs.size());
}

ExplorationRay Scanner::cast(V origin,V dir) {
  const auto &g=world.layers[0];
  constexpr double eps=1e-10;
  V p=world.toGrid(origin), next, stride;
  I cell, step;
  for(int k=0;k<3;k++) {
    if(std::abs(p[k]-std::round(p[k]))<eps) p[k]=std::round(p[k]);
    cell[k]=std::floor(p[k]);
    step[k]=dir[k]<0?-1:1;
    if(std::abs(dir[k])<1e-15) { next[k]=stride[k]=1e100; continue; }
    if(dir[k]<0 && p[k]==cell[k]) --cell[k];
    stride[k]=1/std::abs(dir[k]);
    next[k]=(cell[k]+(step[k]>0)-p[k])/dir[k];
  }
  double t=0;
  while (g.inside(cell.x(),cell.y(),cell.z()) && t<=70+eps) {
    // The dense demo is bounded to 150 million cells by World.
    const auto id=static_cast<std::uint32_t>(g.index(cell.x(),cell.y(),cell.z()));
    bool hit=g.bits[id]!=0;
    double end=std::min({next.x(),next.y(),next.z()});
    if ((hit || std::min(end,70.)>t) && observed[id]==Evidence::Unknown) {
      observed[id]=hit?Evidence::Occupied:Evidence::Free;
      changes.push_back({id,observed[id]});
    }
    if (hit) return {dir,std::min(7.,.1*t),true};
    if (end>70+eps) return {dir,7,false};
    for(int k=0;k<3;k++) if(next[k]<=end+eps) {
      cell[k]+=step[k]; next[k]+=stride[k];
    }
    t=end;
  }
  return {dir,std::min(7.,.1*t),false};
}

void Scanner::scan(V origin,Eigen::Quaterniond attitude) {
  changes.clear(); packet.clear();
  auto R=attitude.toRotationMatrix();
  for (const auto& d:dirs) packet.push_back(cast(origin, mode==ExplorationSensor::Depth?V(R*d):d));
  std::sort(changes.begin(),changes.end(),[](const auto&a,const auto&b){return a.id<b.id;});
}
}
