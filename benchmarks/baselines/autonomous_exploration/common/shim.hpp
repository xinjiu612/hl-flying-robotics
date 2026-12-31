#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <map>
#include <vector>
#include <memory>
#include <list>
#include <string>
#include <iostream>
#include <fstream>
#include <cmath>
#include <chrono>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>
#include <fcntl.h>
namespace ros {
struct Time {
  double t;
  Time(double x=0):t(x){}
  static inline double now_s=0;
  static Time now(){return Time(now_s);}
  double toSec() const{return t;}
  Time operator-(Time b)const{return t-b.t;}
  Time operator+(Time b)const{return t+b.t;}
  bool operator>(Time b)const{return t>b.t;}
  bool operator<(Time b)const{return t<b.t;}
};
using Duration=Time;
struct NodeHandle{
  std::map<std::string,std::string> config;
  template<class T,class U> void param(const std::string& key,T& v,U initial)const{
    v=initial;
    auto it=config.find(key);
    if(it==config.end())return;
    if constexpr(std::is_same_v<T,bool>)v=it->second=="true"||it->second=="1";
    else if constexpr(std::is_same_v<T,std::string>)v=it->second;
    else {std::istringstream input(it->second);if(!(input>>v)) throw std::runtime_error(key);}
  }
  template<class T> bool getParam(const std::string& key,T& v)const{
    if(!config.count(key)) return false;
    param(key,v,T{});return true;
  }
};
struct Publisher{template<class T>void publish(const T&){}};
struct Subscriber{};struct Timer{};struct TimerEvent{};
inline bool ok(){return true;}
}
#define ROS_ERROR(...)
#define ROS_ERROR_COND(...)
#define ROS_INFO(...)
#define ROS_INFO_STREAM(...)
#define ROS_INFO_STREAM_THROTTLE(...)
#define ROS_INFO_THROTTLE(...)
#define ROS_WARN(...)
#define ROS_WARN_STREAM(...)
#define ROS_WARN_THROTTLE(...)
#define ROS_ASSERT(x) do {if(!(x))throw std::runtime_error(#x);} while(0)
namespace geometry_msgs{using PoseStampedConstPtr=void*;}
namespace visualization_msgs{using MarkerConstPtr=void*;}
namespace bspline{struct Bspline{};}
namespace pcl {
struct PointXYZ{
  float x=0,y=0,z=0;
  PointXYZ()=default;
  PointXYZ(float a,float b,float c):x(a),y(b),z(c){}
  Eigen::Vector3f getVector3fMap()const{return {x,y,z};}
};
template<class T> struct PointCloud {
  using Ptr=std::shared_ptr<PointCloud<T>>;
  using ConstPtr=std::shared_ptr<const PointCloud<T>>;
  std::vector<T> points;
  unsigned width=0,height=1;bool is_dense=true;
  auto begin(){return points.begin();}auto end(){return points.end();}
  auto begin()const{return points.begin();}auto end()const{return points.end();}
  void clear(){points.clear();width=0;}
  size_t size()const{return points.size();}
  bool empty()const{return points.empty();}
  void push_back(const T& p){points.push_back(p);width=points.size();}
  void resize(size_t n){points.resize(n);width=n;}
  void reserve(size_t n){points.reserve(n);}
  T& operator[](size_t i){return points[i];}
  const T& operator[](size_t i)const{return points[i];}
};
template<class T> struct VoxelGrid{
  typename PointCloud<T>::ConstPtr input;
  float ix,iy,iz;
  void setInputCloud(typename PointCloud<T>::ConstPtr p){input=p;}
  void setLeafSize(float x,float y,float z){ix=1/x;iy=1/y;iz=1/z;}
  void filter(PointCloud<T>& out){
    struct Sum{float x=0,y=0,z=0;int n=0;};
    std::map<std::tuple<int,int,int>,Sum> buckets;
    for(auto& p:*input){
      auto& s=buckets[{std::floor(p.z*iz),std::floor(p.y*iy),std::floor(p.x*ix)}];
      s.x+=p.x;s.y+=p.y;s.z+=p.z;++s.n;
    }
    out.clear();
    for(auto& item:buckets){auto& s=item.second;out.push_back(T(s.x/s.n,s.y/s.n,s.z/s.n));}
  }
};
template<class T>struct KdTreeFLANN {};
}
int solveTSPLKH(const char*);
inline void isolatedSolve(const char* cfg){
  std::ifstream in(cfg);
  std::string line,path;
  while(std::getline(in,line))if(line.find("OUTPUT_TOUR_FILE")!=std::string::npos){
    std::istringstream f(line.substr(line.find('=')+1));f>>path;
  }
  if(path.empty())throw std::runtime_error("Missing tour file");
  unlink(path.c_str());
  pid_t pid=fork();
  if(pid<0)throw std::runtime_error("Cannot start LKH");
  if(!pid){alarm(1);int null=open("/dev/null",O_WRONLY);dup2(null,1);_exit(solveTSPLKH(cfg));}
  int status=0;
  if(waitpid(pid,&status,0)<0||status||access(path.c_str(),R_OK))throw std::runtime_error("LKH failed");
  std::ifstream tour(path);
  int n=0;
  while(std::getline(tour,line)&&line!="TOUR_SECTION"){
    if(line.find("DIMENSION")==0)n=std::stoi(line.substr(line.find(':')+1));
  }
  if(n<1)throw std::runtime_error("Missing tour dimension");
  std::vector<bool> seen(n+1);
  for(int k=0;k<n;k++){
    int i;
    if(!(tour>>i)||i<1||i>n||seen[i])throw std::runtime_error("Bad tour permutation");
    seen[i]=true;
  }
  int end;if(!(tour>>end)||end!=-1)throw std::runtime_error("Unterminated tour");
}
