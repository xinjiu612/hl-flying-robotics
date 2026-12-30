#pragma once
#include <hl_common/types.hpp>
namespace hl {
// Arc-length sampling keeps the target speed independent of local curvature.
class Route {
  std::vector<double> length{0};
public:
  std::vector<V> samples;
  explicit Route(const std::string& family) {
    for(int i=0;i<=1600;++i) {
      double t=i*(2*M_PI/1600),r=12,z=2;
      if(family=="slalom") r+=1.1*(1-cos(5*t));
      else if(family=="cover_turn") r+=1.8*(1-cos(3*t));
      else if(family=="wall_escape") r+=1.3*(1-cos(2*t))+.55*(1-cos(6*t));
      else if(family=="undulation") z+=.9*sin(3*t);
      else if(family=="curved_walk") r+=.8*(1-cos(2*t));
      else if(family=="interactive" || family=="agile_evader") {
        samples.emplace_back(3.*i/1600,0,2);
        continue;
      } else throw std::invalid_argument("unknown family "+family);
      V p(r*sin(t),-r*cos(t),z);
      if(i) length.push_back(length.back()+(p-samples.back()).norm());
      samples.push_back(p);
    }
  }
  V at(double distance) const {
    if(length.size()==1) return samples.back();
    double s=std::fmod(distance,length.back());
    size_t i=std::upper_bound(length.begin(),length.end(),s)-length.begin();
    return samples[i-1]+(samples[i]-samples[i-1])*((s-length[i-1])/(length[i]-length[i-1]));
  }
};
}
