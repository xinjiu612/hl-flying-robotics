#include <csignal>
#include "ipc.hpp"
#include <spawn.h>
#include <sys/socket.h>
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
#include <sys/wait.h>
#include <unistd.h>
#include <cstring>
namespace target_tracking {
namespace {
using U=uint32_t;
constexpr U magic=0x54540101;
void check(bool b){if(!b) throw std::runtime_error("policy transport");}
struct Wire {
 std::vector<unsigned char> buf;
 size_t pos=0;
 template<class T> void put(T x){
  static_assert(std::is_same_v<T,double>||std::is_same_v<T,U>);
  size_t i=buf.size();buf.resize(i+sizeof(T));std::memcpy(buf.data()+i,&x,sizeof(T));
 }
 void vec(V v){for(double x:v)put(x);}
 template<class T> T take(){
  T x;check(pos+sizeof(T)<=buf.size());std::memcpy(&x,buf.data()+pos,sizeof(T));pos+=sizeof(T);return x;
 }
 double num(){return take<double>();}
 U u(){return take<U>();}
 V v(){return {num(),num(),num()};}
 void sendTo(int fd,U tag,U tick){
  U h[]={magic,tag,tick,U(buf.size())};
  check(send(fd,h,sizeof h,MSG_NOSIGNAL)==sizeof h);
  for(size_t i=0;i<buf.size();){
   auto n=send(fd,buf.data()+i,buf.size()-i,MSG_NOSIGNAL);check(n>0);i+=n;
  }
 }
 U receive(int fd,int tick){
  U h[4];auto n=recv(fd,h,sizeof h,MSG_WAITALL);
  if(n==0)return 0;
  check(n==sizeof h&&h[0]==magic&&h[2]==U(tick)&&h[3]<=65536);
  buf.resize(h[3]);check(recv(fd,buf.data(),h[3],MSG_WAITALL)==ssize_t(h[3]));return h[1];
 }
};
}
Remote::Remote(std::filesystem::path file){
 int f[2];check(socketpair(AF_UNIX,SOCK_STREAM,0,f)==0);
 posix_spawn_file_actions_t act;
 posix_spawn_file_actions_init(&act);
 posix_spawn_file_actions_adddup2(&act,f[1],3);
 posix_spawnattr_t attr;
 posix_spawnattr_init(&attr);
#ifdef __APPLE__
 posix_spawnattr_setflags(&attr,POSIX_SPAWN_CLOEXEC_DEFAULT);
#elif defined(__GLIBC__) && __GLIBC_PREREQ(2, 34)
 posix_spawn_file_actions_addclosefrom_np(&act,4);
#else
 if(f[0]!=3) posix_spawn_file_actions_addclose(&act,f[0]);
 if(f[1]!=3) posix_spawn_file_actions_addclose(&act,f[1]);
#endif
 char* args[]={const_cast<char*>(file.c_str()),nullptr};
 char* env[]={nullptr};
 int r=posix_spawn(&pid,args[0],&act,&attr,args,env);
 posix_spawnattr_destroy(&attr);
 posix_spawn_file_actions_destroy(&act);close(f[1]);
 if(r){close(f[0]);throw std::runtime_error("cannot start policy");}
 fd=f[0];timeval timeout{5,0};
 setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof timeout);
 setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof timeout);
}
Remote::~Remote(){
 close(fd);
 if(pid>0){kill(pid,SIGKILL);while(waitpid(pid,nullptr,0)<0&&errno==EINTR){}}
}
ControlSetpoint Remote::call(const TrackingObservation&o,const std::vector<int>& delta,Diagnostics&d,bool reset){
 Wire w;w.buf.reserve(650+4*delta.size());
 if(reset){w.vec(o.map->getMapSize());w.put(o.map->getResolution());}
 w.vec(o.pos);w.vec(o.vel);w.vec(o.acc);w.vec(o.omega);
 for(double x:o.quat.coeffs())w.put(x);
 const auto&e=o.estimate;w.put(U(e.valid));w.put(U(e.updated));w.put(e.last_hit_s);w.put(e.age_s);
 w.vec(e.pos);w.vec(e.vel);for(auto&v:e.forecast)w.vec(v);
 w.put(U(delta.size()));for(int i:delta)w.put(U(i));
 w.sendTo(fd,reset?1:2,o.step);
 Wire a;check(a.receive(fd,o.step)==3);
 ControlSetpoint c{a.v(),a.v(),a.v(),a.num(),a.num(),bool(a.u())};
 d={int(a.u()),int(a.u()),int(a.u()),int(a.u()),int(a.u()),int(a.u()),int(a.u()),int(a.u())};
 check(a.pos==a.buf.size());return c;
}
int serve(ITrackingPolicy& policy,Diagnostics& d){
 GridMap map;Idx dims;int k=0;bool init=false;
 for(;;){
  Wire w;U tag=w.receive(3,k);if(!tag)return 0;
  check(tag==(init?2u:1u));
  TrackingObservation o;
  if(!init){V size=w.v();double res=w.num();map.configure(size,res,.25);dims=(size/res).array().ceil().cast<int>();}
  o.map=&map;o.sensing_radius=7;o.step=k;o.sim_time=k*.02;
  o.pos=w.v();o.vel=w.v();o.acc=w.v();o.omega=w.v();
  for(double&x:o.quat.coeffs())x=w.num();
  auto&e=o.estimate;e.valid=w.u();e.updated=w.u();e.last_hit_s=w.num();e.age_s=w.num();
  e.pos=w.v();e.vel=w.v();for(auto&v:e.forecast)v=w.v();
  int prev=-1;
  for(U n=w.u();n>0;--n){
   int i=w.u();check(i>prev&&i<dims.prod());prev=i;
   map.inflateMap({i/dims.z()/dims.y(),i/dims.z()%dims.y(),i%dims.z()});
  }
  check(w.pos==w.buf.size());d={};
  ControlSetpoint c{o.pos,V::Zero(),V::Zero(),0,0,true};
  if(!init){policy.reset(o);init=true;}else{c=policy.compute(o);++k;}
  Wire a;a.vec(c.des_pos);a.vec(c.des_vel);a.vec(c.des_acc);a.put(c.des_yaw);a.put(c.des_yaw_dot);a.put(U(c.valid));
  for(int i:{d.attempt,d.success,d.continued,d.brake,d.stage,d.corridors,d.iterations,d.code})a.put(U(i));
  a.sendTo(3,3,o.step);
 }
}
}
