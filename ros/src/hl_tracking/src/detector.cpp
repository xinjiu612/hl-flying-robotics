#include "detector.hpp"
namespace target_tracking {
Packet Detector::deliver(Packet p){auto& slot=queue.at(p.tick%2);std::swap(slot,p);return p;}
Packet Detector::capture(int k,const View& f,V q){
 bool drop=rng()/4294967296.<.02;
 for(int i=0;i<3;++i)q[i]+=noise(rng); // Eigen 3.3 lacks range iterators
 captured=f.visible()&&f.x<=20&&!drop;
 return deliver({k,captured,captured?q:V::Zero()});
}
}
