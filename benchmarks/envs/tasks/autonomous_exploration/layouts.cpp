#include "layouts.hpp"
#include "sensor.hpp"
#include "world/perlinnoise.hpp"
namespace sim {
// Geometry primitives are half-open integer boxes, vertical cylinders or
// swept spherical cuts in grid coordinates, before the raster rotation.
World layout(const Json& s) {
  V size=s["map_size"].vec();
  int rot=s["rotation_quarters"].num();
  if(rot%2) std::swap(size.x(),size.y());
  World w(size);
  auto &g=w.layers.front();
  if(s["map_type"].str()=="cave") std::fill(g.bits.begin(),g.bits.end(),1);
  PerlinNoise noise;
  double offset=int(s["seed"].num())%1009;
  for(const auto& op:s["geometry"].arr()) {
    const auto &f=op.arr();
    int kind=f.at(0).num();
    V a=f.at(1).vec(), b=f.at(2).vec();
    double r=f.at(3).num();
    I lo=(a.cwiseMin(b).array()-r-2).floor().cast<int>().max(0);
    I hi=(a.cwiseMax(b).array()+r+2).ceil().cast<int>().min(I(g.x,g.y,g.z).array());
    if(kind==0) {lo=a.cast<int>();hi=b.cast<int>();}
    if(kind==1) {lo.z()=a.z();hi.z()=b.z();}
    if(lo.minCoeff()<0||hi.x()>g.x||hi.y()>g.y||hi.z()>g.z||kind<0||kind>2)
      throw std::runtime_error("Bad primitive");
    V d=b-a;
    for(int z=lo.z();z<hi.z();z++) for(int y=lo.y();y<hi.y();y++)
      for(int x=lo.x();x<hi.x();x++) {
        V p=V(x+.5,y+.5,z+.5)-a;
        if(kind==1 && p.head<2>().squaredNorm()>r*r) continue;
        if(kind==2) {
          double t=std::clamp(p.dot(d)/std::max(1.,d.squaredNorm()),0.,1.);
          double dist=(p-t*d).norm();
          if(dist>r+2 || (dist>r-2 && dist>r+4*noise.noise(x*.08+offset,y*.08,z*.08)-2)) continue;
        }
        g.bits[g.index(x,y,z)]=kind==2?0:kind==1||r!=0;
      }
  }
  for(int k=0;k<rot;k++){
    Layer r(g.y,g.x,g.z);
    for(int z=0;z<g.z;z++) for(int y=0;y<g.y;y++) for(int x=0;x<g.x;x++)
      r.bits[r.index(g.y-1-y,x,z)]=g.bits[g.index(x,y,z)];
    g=std::move(r);
    std::swap(w.size.x(),w.size.y());
  }
  w.build();
  if(s.has("occupancy_hash") && w.fingerprint!=s["occupancy_hash"].str())
    throw std::runtime_error("Raster hash mismatch");
  return w;
}
Json validate(const Json& s) {
  auto w=layout(s);
  auto start=s["start"].vec();
  double clearance=w.distance(start,start,1.);
  if(clearance<.75-1e-9) throw std::runtime_error("Start clearance");
  Reachable R(w,start);
  const auto& g=w.layers[0];
  for(const auto& j:s["witnesses"].arr()){
    I i=w.toGrid(j.vec()).array().floor().cast<int>();
    if(!g.inside(i.x(),i.y(),i.z()) || !R.mask[g.index(i.x(),i.y(),i.z())])
      throw std::runtime_error("Disconnected witness");
  }
  Json::Obj o{{"occupancy_hash",w.fingerprint},{"reachable",R.count},{"clearance",clearance}};
  for(auto m:{ExplorationSensor::Depth,ExplorationSensor::Lidar}) {
    Scanner sc(w,m);
    sc.scan(start,Eigen::Quaterniond(Eigen::AngleAxisd(s["start_yaw"].num(),V::UnitZ())));
    int seen=0;
    for(auto c:sc.changes) seen+=R.mask[c.id];
    if(seen*4>R.count) throw std::runtime_error("Excess initial coverage");
    o[m==ExplorationSensor::Depth?"depth_initial":"lidar_initial"]=double(seen)/R.count;
  }
  return o;
}
}
