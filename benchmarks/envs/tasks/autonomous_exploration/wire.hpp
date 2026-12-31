#pragma once
#include "interface.hpp"
#include <sys/socket.h>
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
#include <unistd.h>
#include <cstring>
#include <vector>
#include <stdexcept>
namespace sim {
// Local stream. Only explicitly selected scalar fields cross the process boundary.
struct Wire {
  std::vector<char> data;
  size_t cursor=0;
  bool reading=false;
  template<class T> void scalar(T& x) {
    static_assert(std::is_arithmetic_v<T>);
    if(reading) {
      if(cursor+sizeof(T)>data.size()) throw std::runtime_error("Short packet");
      std::memcpy(&x,data.data()+cursor,sizeof(T)); cursor+=sizeof(T);
    } else {
      auto p=reinterpret_cast<const char*>(&x); data.insert(data.end(),p,p+sizeof(T));
    }
  }
  template<class T> void vec(T& v) {for(int i=0;i<v.size();i++) scalar(v[i]);}
  void header(ExplorationObservation& o) {
    uint32_t version=1; scalar(version);
    if(version!=1) throw std::runtime_error("Version mismatch");
    vec(o.pos);vec(o.vel);vec(o.acc);vec(o.quat.coeffs());vec(o.omega);
    vec(o.box_min);vec(o.box_max);vec(o.dims);scalar(o.sim_time);scalar(o.horizon_s);
    scalar(o.resolution);scalar(o.robot_radius);scalar(o.v_max);scalar(o.a_max);
    scalar(o.yaw_rate_max);scalar(o.range_max);scalar(o.step);scalar(o.scan_id);
    uint8_t m=uint8_t(o.sensor),s=o.scan_updated;scalar(m);scalar(s);
    o.sensor=ExplorationSensor(m);o.scan_updated=s;
    scalar(o.ray_count);scalar(o.delta_count);
    if(m>1||o.ray_count>14400||o.delta_count>2100000) throw std::runtime_error("Bad packet");
  }
  void ray(ExplorationRay& r) {vec(r.unit_world);scalar(r.range_m);uint8_t h=r.hit;scalar(h);r.hit=h;}
  void delta(VoxelDelta& d){scalar(d.id);uint8_t s=uint8_t(d.state);scalar(s);d.state=Evidence(s);}
  void result(ControlSetpoint& u,double& ms,double& cpu,int& replan){
    vec(u.des_pos);vec(u.des_vel);vec(u.des_acc);scalar(u.des_yaw);scalar(u.des_yaw_dot);
    uint8_t v=u.valid;scalar(v);u.valid=v;scalar(ms);scalar(cpu);scalar(replan);
  }
  void transfer(int fd) {
    uint32_t n=data.size();
    auto io=[&](void* p,size_t len) {
      while(len){
        ssize_t k=reading?recv(fd,p,len,0):send(fd,p,len,MSG_NOSIGNAL);
        if(k<=0) throw std::runtime_error("Policy socket closed or timed out");
        p=static_cast<char*>(p)+k;len-=k;
      }
    };
    io(&n,sizeof(n));
    if(n>16000000) throw std::runtime_error("Oversize packet");
    if(reading) data.resize(n);
    io(data.data(),n);
  }
};
}
