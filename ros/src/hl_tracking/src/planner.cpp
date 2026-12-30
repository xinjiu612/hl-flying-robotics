#include "interface.hpp"
#include <hl_common/types.hpp>
#include <hl_common/TrackEstimate.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <std_msgs/Float32.h>
#include <chrono>

#define TrackingSeed TrackPerf
#include "policies/tracking_perf.hpp"
#undef TrackingSeed
#define TrackingSeed TrackCompact
#include "policies/tracking_compact.hpp"
#undef TrackingSeed

using namespace hl;
using Cmd=quadrotor_msgs::PositionCommand;
using Estimate=hl_common::TrackEstimate;
using Odom=nav_msgs::Odometry;
class Planner {
  ros::NodeHandle n{"~"};
  ros::Subscriber measurements,odom;
  ros::Publisher command,timing;
  Odom::ConstPtr state;
  std::unique_ptr<target_tracking::ITrackingPolicy> policy;
  GridMap grid;
  target_tracking::TrackingObservation o;
  double yaw=0;
  int count=0;

  void estimate(const Estimate::ConstPtr& m) {
    if(!state || (ros::Time::now()-state->header.stamp).toSec()>.2) return;
    o.pos=vec(state->pose.pose.position); o.vel=vec(state->twist.twist.linear);
    auto q=state->pose.pose.orientation;
    o.quat=Q(q.w,q.x,q.y,q.z).normalized();
    o.omega=vec(state->twist.twist.angular);
    o.sim_time=m->tick*.02;
    auto& e=o.estimate;
    e.valid=m->valid; e.updated=m->updated; e.age_s=m->age_s;
    e.last_hit_s=e.valid?o.sim_time-e.age_s:-1;
    e.pos=vec(m->position); e.vel=vec(m->velocity);
    for(int i=0;i<16;++i) e.forecast[i]=e.pos+.2*i*e.vel;
    for(const auto& hit:m->lidar_hits) {
      V center=vec(hit);
      if(grid.isInMap(center)) grid.inflateMap(grid.index(center));
    }
    o.step=count++;
    if(!o.step) policy->reset(o);
    auto start=std::chrono::steady_clock::now();
    auto c=policy->compute(o);
    std_msgs::Float32 us;
    us.data=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
    timing.publish(us);
    if(!c.des_acc.allFinite() || !std::isfinite(c.des_yaw)) throw std::runtime_error("invalid tracking output");
    Cmd out;
    out.header.stamp=ros::Time::now(); out.header.frame_id="world";
    out.trajectory_flag=Cmd::TRAJECTORY_STATUS_READY;
    set(out.position,c.des_pos); set(out.velocity,c.des_vel);
    set(out.acceleration,c.des_acc/std::max(1.,c.des_acc.norm()/o.a_max));
    double delta=std::clamp(std::remainder(c.des_yaw-yaw,2*M_PI),-.04,.04);
    out.yaw=yaw=std::remainder(yaw+delta,2*M_PI);
    out.yaw_dot=delta/.02;
    command.publish(out);
  }
public:
  Planner() {
    auto name=n.param<std::string>("policy","tracking_perf");
    if(name=="tracking_perf") policy=std::make_unique<TrackPerf>();
    else if(name=="tracking_compact") policy=std::make_unique<TrackCompact>();
    else throw std::invalid_argument("unknown policy "+name);
    grid.configure(Bounds(n).size,.15,.25);
    o.map=&grid;
    o.sensing_radius=7.;
    auto hints=ros::TransportHints().tcpNoDelay();
    command=n.advertise<Cmd>("/planning/pos_cmd",1);
    timing=n.advertise<std_msgs::Float32>("/hl_tracking/compute_us",5);
    odom=n.subscribe<Odom>("/odom_world",1,[this](const Odom::ConstPtr& m){state=m;});
    measurements=n.subscribe("/hl_tracking/estimate",1,&Planner::estimate,this,hints);
  }
};
int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_tracking_planner");
  try {Planner planner;ros::spin();}
  catch(const std::exception& e) {ROS_FATAL("%s",e.what());return 1;}
}
