#include <bits/stdc++.h>
#include <sys/resource.h>
#include "interface.hpp"
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#ifdef POLICY
#include POLICY
#include <quadrotor_msgs/PositionCommand.h>
ExplorationPolicy policy;
#endif
using namespace std;using V=Eigen::Vector3d;using I=Eigen::Vector3i;using Q=Eigen::Quaterniond;
template<class T> V vec(const T&m){return {m.x,m.y,m.z};}
template<class T> void setv(T&m,V v){m.x=v.x();m.y=v.y();m.z=v.z();}
using Od=nav_msgs::Odometry;
deque<Od::ConstPtr> history;
mutex poseLock,deltaLock;
atomic<double> epoch{0};atomic<int> scans{0};
uint64_t *seen;
uint64_t cells;
vector<sim::ExplorationRay> current_rays,pending_rays;
uint32_t highest_id=0;
static long peak_kib(){struct rusage u{};getrusage(RUSAGE_SELF,&u);return u.ru_maxrss;}
vector<sim::VoxelDelta> changes,received;
sim::ExplorationObservation o{};
int covered=0;
ofstream traj,scanlog,times;
double res;bool depth;
ros::Publisher commands;
V pos;Q att;
Q quat(const Od&m){auto q=m.pose.pose.orientation;return Q(q.w,q.x,q.y,q.z).normalized();}
void odom(const Od::ConstPtr&m){
 lock_guard<mutex>lock(poseLock);
 history.push_back(m);if(history.size()>3000)history.pop_front();
#ifndef POLICY
 auto q=quat(*m);
 traj<<m->header.stamp.toSec()<<" "<<vec(m->pose.pose.position).transpose()<<" "<<vec(m->twist.twist.linear).transpose()<<" "<<q.coeffs().transpose()<<" "<<vec(m->twist.twist.angular).transpose()<<"\n";
#endif
}
double lag;
bool pose(ros::Time stamp){
 lock_guard<mutex>lock(poseLock);
 if(history.empty())return false;
 auto best=history.back();lag=1e10;
 for(auto i=history.rbegin();i!=history.rend();i++){
  double dt=abs(((*i)->header.stamp-stamp).toSec());
  if(dt>lag)break;
  best=*i;lag=dt;if(!dt)break;
 }
 pos=vec(best->pose.pose.position);att=quat(*best);return lag<.05;
}
inline void touch(uint64_t id,bool hit){
#ifdef POLICY
 assert(id<cells);
 uint64_t &word=seen[id>>6], bit=uint64_t(1)<<(id&63);
 if(!(word&bit)){
  word|=bit;
  highest_id=max(highest_id,uint32_t(id));
  received.push_back({unsigned(id),hit?sim::Evidence::Occupied:sim::Evidence::Free});
 }
#else
 if(!hit&&grid[id]==1){grid[id]=3;++covered;}
#endif
}
inline void ray(V p,V w,bool hit){
 V q=p+w;
 if((p.array()<0).any()||(p.array()>=o.dims.cast<double>().array()).any()){
  double enter=0,leave=1;
  for(int k=0;k<3;k++){
   if(abs(w[k])<1e-13){if(p[k]<0||p[k]>=o.dims[k])return;continue;}
   double a=-p[k]/w[k],b=(o.dims[k]-p[k])/w[k];
   enter=max(enter,min(a,b));leave=min(leave,max(a,b));
  }
  if(enter>=leave)return;
  p+=w*(enter+1e-10);w=q-p;
 }
 I target=q.array().floor().cast<int>(),i=p.array().floor().cast<int>(),step;
 V next,inc;
 for(int k=0;k<3;k++){
  step[k]=w[k]<0?-1:1;
  inc[k]=abs(w[k])<1e-13?1e30:1./abs(w[k]);
  next[k]=abs(i[k]+(step[k]>0)-p[k])*inc[k];
 }
 auto d=o.dims;uint64_t x=d.x(),xy=x*d.y();
 for(;;){
  if((i.array()<0).any()||(i.array()>=d.array()).any())return;
  uint64_t id=uint64_t(i[0])+i[1]*x+i[2]*xy;
  if(i==target){touch(id,hit);return;}
  double end=min({next[0],next[1],next[2]});
  if(end>1.+1e-9)return;
  if(end>1e-12)touch(id,false);
  for(int k=0;k<3;k++)if(next[k]<=end+1e-11)i[k]+=step[k],next[k]+=inc[k];
 }
}
void done(ros::Time t,int points){
#ifdef POLICY
 lock_guard<mutex>lock(deltaLock);
 changes.insert(changes.end(),received.begin(),received.end());received.clear();
 pending_rays.insert(pending_rays.end(),current_rays.begin(),current_rays.end());current_rays.clear();
#endif
 ++scans;scanlog<<t.toSec()<<" "<<covered<<" "<<points<<" "<<lag<<" "<<ros::Time::now().toSec()<<endl;
 if(scans==3)ofstream(
#ifdef POLICY
 "hl_ready"
#else
 "eval_ready"
#endif
 )<<t.toSec()<<endl;
}
bool beginScan(ros::Time t){
 if(!pose(t))return false;
#ifndef POLICY
 if(!epoch||t.toSec()<epoch){if(++scans==3)ofstream("eval_ready")<<setprecision(17)<<t.toSec()<<endl;return false;}
#endif
 return true;
}
void imageCb(const sensor_msgs::Image::ConstPtr&m){
 if(m->encoding!="32FC1"||!beginScan(m->header.stamp))return;
 V p=(pos-o.box_min)/res;
 auto R=att.toRotationMatrix();
 int points=0;
 for(unsigned v=2;v<m->height-2;v+=2){
  auto row=(const float*)(&m->data[v*m->step]);
  for(unsigned u=2;u<m->width-2;u+=2){
   V b(1.,(321.046-u)/387.229,(243.449-v)/387.229);
   double z=row[u];bool hit=z>.001&&z*b.norm()<=5.;
   if(hit)points++;
   ray(p,R*b*((hit?z:5./b.norm())/res),hit);
  }
 }
 done(m->header.stamp,points);
}
void cloudCb(const sensor_msgs::PointCloud2::ConstPtr&m){
 if(!m->width||m->header.frame_id!="world"||!beginScan(m->header.stamp))return;
 V p=(pos-o.box_min)/res;
 sensor_msgs::PointCloud2ConstIterator<float>x(*m,"x"),y(*m,"y"),z(*m,"z");
 int n=0;
 for(;x!=x.end();++x,++y,++z){
  V delta=V(*x,*y,*z)-pos;
  if(!delta.allFinite()||delta.squaredNorm()<.0001)continue;
  const double r=delta.norm();
  current_rays.push_back({delta/r,r,true});
  ray(p,delta/res,true);n++;
 }
 done(m->header.stamp,n);
}
void go(const geometry_msgs::PoseStamped::ConstPtr&m){
 if(!epoch){epoch=m->header.stamp.toSec();ofstream(
#ifdef POLICY
 "hl_epoch"
#else
 "epoch"
#endif
 )<<setprecision(17)<<epoch.load()<<endl;}
}
#ifdef POLICY
void control(){
 Od::ConstPtr m;
 {lock_guard<mutex>lock(poseLock);if(history.empty())return;m=history.back();}
 o.pos=vec(m->pose.pose.position);o.vel=vec(m->twist.twist.linear);o.quat=quat(*m);o.omega=vec(m->twist.twist.angular);o.acc.setZero();
 o.sim_time=ros::Time::now().toSec()-epoch;
 vector<sim::VoxelDelta> batch;
 vector<sim::ExplorationRay> returns;
 {lock_guard<mutex>lock(deltaLock);batch.swap(changes);returns.swap(pending_rays);o.scan_id=scans;}
 sort(batch.begin(),batch.end(),[](auto&a,auto&b){return a.id<b.id;});
 o.delta=batch.data();o.delta_count=batch.size();o.rays=returns.data();o.ray_count=returns.size();o.scan_updated=!returns.empty()||!batch.empty();
 if(!o.step){policy.reset(o);o.delta_count=0;o.ray_count=0;o.scan_updated=false;}

 auto t=chrono::steady_clock::now();
 auto c=policy.compute(o);
 double ms=chrono::duration<double,milli>(chrono::steady_clock::now()-t).count();
 times<<o.step<<" "<<o.sim_time<<" "<<ms<<" "<<batch.size()<<" "<<policy.replanned()<<" "<<returns.size()<<" "<<(batch.empty()?0:batch.back().id)<<endl;
 if(!c.valid||!c.des_pos.allFinite())throw runtime_error("invalid command");
 quadrotor_msgs::PositionCommand cmd;
 cmd.header.stamp=ros::Time::now();cmd.header.frame_id="world";
 cmd.trajectory_id=1;cmd.trajectory_flag=cmd.TRAJECTORY_STATUS_READY;
 if(depth){cmd.kx={5.7,5.7,6.2};cmd.kv={3.4,3.4,4.0};}
 setv(cmd.position,c.des_pos);setv(cmd.velocity,c.des_vel);setv(cmd.acceleration,c.des_acc);
 cmd.yaw=c.des_yaw;cmd.yaw_dot=c.des_yaw_dot;commands.publish(cmd);o.step++;
}
#endif
int main(int argc,char**argv){
 string root=string(argv[1])+"/";
 ifstream cfg(root+"params");V start;
 for(V*p:{&o.box_min,&o.box_max,&start})for(int k=0;k<3;k++)cfg>>(*p)[k];
 cfg>>res>>o.range_max>>o.v_max;depth=res<.15;
#ifdef POLICY
 if(depth||argc<3)return 2;
 res=.1;o.range_max=stod(argv[2]);
 bool preflight=argc==4&&string(argv[3])=="preflight";
 if(!preflight)ros::init(argc,argv,"frozen_hl");
 if(!preflight){times.open("latency");times<<setprecision(12);scanlog.open("hl_scans");}
#else
 ros::init(argc,argv,"independent_monitor");traj.open("odom");traj<<setprecision(17);scanlog.open("scans");
#endif
 scanlog<<setprecision(17);
 for(int k=0;k<3;k++)o.dims[k]=ceil((o.box_max[k]-o.box_min[k])/res-1e-8);
 int64_t size=o.dims.cast<int64_t>().prod();
 if(size<=0||uint64_t(size)>uint64_t(UINT32_MAX)+1)return 42;
 cells=size;
 seen=(uint64_t*)calloc((cells+63)/64,sizeof(uint64_t));
 if(!seen)return 3;
#ifndef POLICY
 if(!ifstream(root+"mask",ios::binary).read((char*)grid.data(),size))return 2;
 cerr<<"denominator "<<count(grid.begin(),grid.end(),1)<<endl;
#endif
 o.horizon_s=180;o.resolution=res;o.robot_radius=.2;o.a_max=depth?2:0;o.yaw_rate_max=depth?M_PI/3:4;
 o.sensor=depth?sim::ExplorationSensor::Depth:sim::ExplorationSensor::Lidar;
 cerr<<"box_min "<<o.box_min.transpose()<<" box_max "<<o.box_max.transpose()<<" dims "<<o.dims.transpose()<<" cells "<<cells<<" v_max "<<o.v_max<<" yaw_rate_max "<<o.yaw_rate_max<<" range_max "<<o.range_max<<" resolution "<<o.resolution<<endl;
 if(preflight){
  o.pos=start;o.vel.setZero();o.quat=Q::Identity();
  // Offline boundary-only probe in its own process. No ROS connection or rays.
  for(uint64_t id:{uint64_t(0),uint64_t(INT_MAX),uint64_t(INT_MAX)+1,cells-1}){
   if(id>=cells)continue;
   auto x=uint64_t(o.dims.x()),y=uint64_t(o.dims.y());
   assert(id%x+x*(id/x%y)+x*y*(id/x/y)==id);
   touch(id,true);touch(id,false);
  }
  assert(received.size()==4&&received.back().id==cells-1);
  o.delta=received.data();o.delta_count=received.size();policy.reset(o);
  o.delta_count=0;auto c=policy.compute(o);assert(c.valid&&c.des_pos.allFinite());
  cerr<<"preflight OK max id "<<highest_id<<" peak_KiB "<<peak_kib()<<endl;return 0;
 }
 ros::NodeHandle nh;
 auto sub=nh.subscribe(depth?"/state_ukf/odom":"/quad_0/lidar_slam/odom",2000,odom,ros::TransportHints().tcpNoDelay());
 auto trig=nh.subscribe("/move_base_simple/goal",5,go);
 auto cam=depth?nh.subscribe("/pcl_render_node/depth",50,imageCb):nh.subscribe("/quad0_pcl_render_node/cloud",50,cloudCb);
#ifdef POLICY
 commands=nh.advertise<quadrotor_msgs::PositionCommand>("/planning/pos_cmd",10);
#endif
 ros::AsyncSpinner spinner(3);spinner.start();ros::Rate hz(50);
 while(ros::ok()){
#ifdef POLICY
 if(epoch)control();
#endif
 hz.sleep();
 }
 spinner.stop();
 cerr<<"highest_id "<<highest_id<<" peak_KiB "<<peak_kib()<<endl;
}
