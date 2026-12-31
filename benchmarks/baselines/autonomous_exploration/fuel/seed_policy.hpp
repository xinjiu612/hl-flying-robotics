#pragma once
#include "interface.hpp"
#include "shim.hpp"
#include <exploration_manager/fast_exploration_manager.h>
#include <plan_manage/planner_manager.h>
#include <plan_env/sdf_map.h>
#include <plan_env/raycast.h>
#include <active_perception/frontier_finder.h>

class ExplorationPolicy final : public sim::IExplorationPolicy {
  using V=Eigen::Vector3d;
  using Obs=sim::ExplorationObservation;
  fast_planner::FastExplorationManager manager;
  std::shared_ptr<fast_planner::SDFMap> map;
  bool active=false,planned=false;
  double start=0,next=0,initial_yaw=0;
  sim::ControlSetpoint cmd;
  void integrate(const Obs& o){
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.reserve(o.ray_count);
    for(unsigned i=0;i<o.ray_count;i++){
      const auto& r=o.rays[i];
      const double x=(int(i%160)-80)/80., y=(int(i/160)-45)/80.;
      // Convert optical camera (right, down, forward) into world via FLU.
      double depth=(r.range_m+(r.hit?.00001:.001))/std::sqrt(1+x*x+y*y);
      V p=o.pos+o.quat*V(depth,-x*depth,-y*depth);
      cloud.points.emplace_back(p.x(),p.y(),p.z());
    }
    map->inputPointCloud(cloud,cloud.size(),o.pos);
    map->clearAndInflateLocalMap();
    map->updateESDF3d();
  }
public:
  std::string name()const override{return "fuel";}
  int replanned()const{return planned;}
  void reset(const Obs& o)override {
    if(o.sensor!=sim::ExplorationSensor::Depth)throw std::runtime_error("Requires depth");
    std::cout.setstate(std::ios::failbit);
    ros::NodeHandle nh;
    #include "params.hpp"
    for(int i=0;i<3;i++)nh.config[std::string("sdf_map/map_size_")+"xyz"[i]]=std::to_string(o.box_max[i]-o.box_min[i]);
    for(int i=0;i<3;i++){
      nh.config[std::string("sdf_map/box_min_")+"xyz"[i]]=std::to_string(o.box_min[i]+.4);
      nh.config[std::string("sdf_map/box_max_")+"xyz"[i]]=std::to_string(o.box_max[i]-.4);
    }
    manager.initialize(nh);
    // Separate the final path search budget from graph edge estimates.
    manager.planner_manager_->path_finder_->max_search_time_=.08;
    map=manager.planner_manager_->edt_environment_->sdf_map_;
    integrate(o);
    auto R=o.quat.toRotationMatrix();
    initial_yaw=atan2(R(1,0),R(0,0));
    cmd={o.pos,V::Zero(),V::Zero(),initial_yaw,0,true};
  }
  sim::ControlSetpoint compute(const Obs& o) override {
    ros::Time::now_s=o.sim_time;
    if(o.scan_updated)integrate(o);
    // Gather the initial map before the exploration trigger. The camera
    // turns through the simulator, with every scan, tick and cost charged.
    constexpr double sweep=4.5;
    if(o.sim_time<sweep+.5){
      cmd.des_yaw=initial_yaw+2*M_PI*std::min(1.,o.sim_time/sweep);
      cmd.des_yaw_dot=o.sim_time<sweep?2*M_PI/sweep:0.;
      return cmd;
    }
    auto& planner=*manager.planner_manager_;
    auto& tr=planner.local_data_;
    double t=o.sim_time-start,d=0;
    planned=false;
    // The safety timer is independent of normal replan throttling.
    bool unsafe=active && o.scan_updated && !planner.checkTrajCollision(d);
    if(unsafe || (o.sim_time>=next && (!active || tr.duration_-t<.5 || t>1.5 ||
       (t>.5 && manager.frontier_finder_->isFrontierCovered())))) {
      planned=true;
      auto R=o.quat.toRotationMatrix();
      V pos=o.pos,vel=o.vel,acc=V::Zero(),yaw(atan2(R(1,0),R(0,0)),0,0);
      if(active){
        // No publication delay. All six boundary values use the same tick.
        double u=std::clamp(t,0.,tr.duration_);
        pos=tr.position_traj_.evaluateDeBoorT(u);
        vel=tr.velocity_traj_.evaluateDeBoorT(u);
        acc=tr.acceleration_traj_.evaluateDeBoorT(u);
        yaw={std::remainder(tr.yaw_traj_.evaluateDeBoorT(u)[0],2*M_PI),
             tr.yawdot_traj_.evaluateDeBoorT(u)[0],tr.yawdotdot_traj_.evaluateDeBoorT(u)[0]};
      }
      auto status=manager.planExploreMotion(pos,vel,acc,yaw);
      active=status==fast_planner::SUCCEED;
      if(active){
        start=o.sim_time;t=0;tr.start_time_=ros::Time(start);next=start+.2;
      }else{
        next=o.sim_time+.5;cmd={o.pos,V::Zero(),V::Zero(),yaw[0],0,true};
      }
    }
    if(active) {
      t=std::clamp(t,0.,tr.duration_);
      cmd={tr.position_traj_.evaluateDeBoorT(t),tr.velocity_traj_.evaluateDeBoorT(t),
        tr.acceleration_traj_.evaluateDeBoorT(t),tr.yaw_traj_.evaluateDeBoorT(t)[0],
        tr.yawdot_traj_.evaluateDeBoorT(t)[0],true};
    }
    return cmd;
  }
};
// Disabled non-exploration modules. Their unique_ptr members are always null.
namespace fast_planner {
VisibilityUtil::~VisibilityUtil()=default;
HeadingPlanner::~HeadingPlanner()=default;
TopologyPRM::~TopologyPRM()=default;
}
