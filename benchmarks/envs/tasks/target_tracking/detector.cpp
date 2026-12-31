#include "detector.hpp"
namespace target_tracking {
Packet Detector::deliver(Packet p){auto& slot=queue.at(p.tick%2);std::swap(slot,p);return p;}
Packet Detector::capture(int k,const View& f,V q){
 bool drop=rng()/4294967296.<.02;
 for(double& x:q)x+=noise(rng);
 captured=f.visible()&&f.x<=20&&!drop;
 return deliver({k,captured,captured?q:V::Zero()});
}
}
