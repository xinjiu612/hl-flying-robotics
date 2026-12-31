#pragma once
#include "interface.hpp"
#include "compat.hpp"
#include <epic_planner/fast_exploration_manager.h>
#include <epic_planner/expl_data.h>
namespace fast_planner {
class Adapter final:public sim::IExplorationPolicy{
  using Obs=sim::ExplorationObservation;
  using V=Eigen::Vector3d;
  LIOInterface::Ptr lio=std::make_shared<LIOInterface>();
  ParallelBubbleAstar::Ptr astar=std::make_shared<ParallelBubbleAstar>();
  TopoGraph::Ptr graph=std::make_shared<TopoGraph>();
  FastPlannerManager::Ptr planner_manager_=std::make_shared<FastPlannerManager>();
  FrontierManager::Ptr frontiers=std::make_shared<FrontierManager>();
  FastExplorationManager::Ptr expl_manager_=std::make_shared<FastExplorationManager>();
  std::unique_ptr<FSMData> fd_=std::make_unique<FSMData>();
  std::unique_ptr<FSMParam> fp_=std::make_unique<FSMParam>();
  bool planned=false,active=false;
  sim::ControlSetpoint cmd;
  #include "call.hpp"
  void ingest(const Obs& o){
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.reserve(o.ray_count);
    for(unsigned i=0;i<o.ray_count;i++){
      const auto &r=o.rays[i];
      if(!r.hit)continue;
      V p=o.pos+r.range_m*r.unit_world;
      cloud.push_back({float(p.x()),float(p.y()),float(p.z())});
    }
    auto R=o.quat.toRotationMatrix();
    fd_->odom_pos_=o.pos.cast<float>();fd_->odom_vel_=o.vel.cast<float>();
    fd_->odom_yaw_=atan2(R(1,0),R(0,0));
    lio->integrate(cloud,fd_->odom_pos_,fd_->odom_vel_);
    auto& tr=planner_manager_->local_data_;
    tr.curr_pos_=o.pos;tr.curr_vel_=o.vel;tr.curr_yaw_=fd_->odom_yaw_;
    graph->odom_node_->center_=fd_->odom_pos_;
    if(cloud.empty())return;
    std::vector<ClusterInfo::Ptr> clusters;std::vector<int> removed;
    frontiers->updateFrontierClusters(clusters,removed);
    for(auto& c:clusters)c->odom_id_=int(graph->history_odom_nodes_.size())-1;
  }
  void refresh(const Obs& o){
    if(lio->ld_->first_map_flag_)return;
    graph->getRegionsToUpdate();graph->updateSkeleton();
    graph->updateOdomNode(fd_->odom_pos_,fd_->odom_yaw_);graph->updateHistoricalOdoms();
    auto& tr=planner_manager_->local_data_;
    double ct=0,age=o.sim_time-tr.start_time_.toSec();
    if(active&&tr.traj_id_>1&&age<.5&&tr.duration_-age>.5&&planner_manager_->checkTrajCollision(ct))return;
    planned=true;fd_->static_state_=!active;
    int res=START_FAIL;
    if(!graph->odom_node_->neighbors_.empty()){
      res=expl_manager_->planGlobalPath(o.pos,o.vel);
      if(res==SUCCEED) res=callExplorationPlanner();
    }
    if(res==SUCCEED) active=true;
    else if(res==START_FAIL && lio->getDisToOcc(o.pos)<planner_manager_->gcopter_config_->dilateRadiusSoft){
      active=planner_manager_->flyToSafeRegion(true);
    }else if(res==FAIL) active=false;
    if(!active)cmd={o.pos,V::Zero(),V::Zero(),fd_->odom_yaw_,0,true};
  }
public:
  std::string name()const override{return "epic";}
  int replanned()const{return planned;}
  void reset(const Obs& o)override{
    if(o.sensor!=sim::ExplorationSensor::Lidar)throw std::runtime_error("Requires lidar");
    std::cout.setstate(std::ios::failbit);
    ros::NodeHandle nh;
    #include "params.hpp"
    auto encode=[](V p){std::ostringstream os;os<<p.transpose();return os.str();};
    nh.config["box_0/down"]=encode(o.box_min+V(.65,.65,.45));nh.config["box_0/up"]=encode(o.box_max-V(.65,.65,.45));
    lio->init(nh);graph->init(nh,lio,astar);astar->init(nh,lio);
    planner_manager_->initPlanModules(nh,astar,graph);
    frontiers->init(nh,lio,graph);expl_manager_->initialize(nh,frontiers,planner_manager_);
    fp_->replan_time_=0;fd_->static_state_=true;
    ingest(o);
    cmd={o.pos,V::Zero(),V::Zero(),fd_->odom_yaw_,0,true};
  }
  sim::ControlSetpoint compute(const Obs& o)override{
    ros::Time::now_s=o.sim_time;planned=false;
    if(o.scan_updated)ingest(o);
    double ct=0;
    bool unsafe=active&&(!planner_manager_->checkTrajCollision(ct)||!planner_manager_->checkTrajVelocity());
    if(unsafe&&ct<.4)active=false;
    if(o.step%10==0||unsafe)refresh(o);
    if(active){
      auto& tr=planner_manager_->local_data_;
      double t=std::clamp(o.sim_time-tr.start_time_.toSec(),0.,tr.duration_);
      auto& pos=tr.minco_traj_;auto& yaw=tr.minco_yaw_traj_;
      double ty=std::min(t,yaw.getTotalDuration());
      cmd={pos.getPos(t),pos.getVel(t),pos.getAcc(t),yaw.getPos(ty)[0],yaw.getVel(ty)[0],true};
      if(t>=tr.duration_)active=false;
    }
    return cmd;
  }
};
}
using ExplorationPolicy=fast_planner::Adapter;
