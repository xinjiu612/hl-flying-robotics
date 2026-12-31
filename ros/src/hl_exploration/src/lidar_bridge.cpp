#include "lidar_scan.hpp"
#include <hl_common/types.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <deque>
#include <mutex>

namespace {
using Odometry = nav_msgs::Odometry;
using Command = quadrotor_msgs::PositionCommand;
using hl::V;

// Connect a running EPIC simulator to a frozen policy. No truth map is read.
class LidarBridge {
  ros::NodeHandle nh{"~"};
  sim::ExplorationObservation obs=sim::lidarProfile(nh.param<std::string>("map","cave"));
  std::unique_ptr<sim::IExplorationPolicy> policy=sim::lidarPolicy(
      nh.param<std::string>("policy","lidar_perf"));
  sim::LidarScan scan{obs.dims};
  std::deque<Odometry::ConstPtr> history;
  std::mutex lock;
  ros::Time start, lastScan;
  std::uint32_t scans=0;
  std::vector<sim::VoxelDelta> pending;
  std::vector<sim::ExplorationRay> rays;
  ros::Publisher commands=nh.advertise<Command>("command",10);
  ros::Subscriber odomSub, cloudSub, triggerSub;

  void odom(const Odometry::ConstPtr& m) {
    std::lock_guard<std::mutex> guard(lock);
    history.push_back(m);
    if (history.size()>600) history.pop_front();
  }
  void trigger(const geometry_msgs::PoseStamped::ConstPtr&) {
    std::lock_guard<std::mutex> guard(lock);
    if (start.isZero()) start=ros::Time::now();
  }
  void cloud(const hl::Cloud::ConstPtr& m) {
    if (!m->width || !m->height || m->header.frame_id!="world" || m->is_bigendian ||
        m->point_step<12 || m->row_step!=std::uint64_t(m->width)*m->point_step ||
        m->data.size()!=std::uint64_t(m->height)*m->row_step) return;
    for (const char* key:{"x","y","z"}) {
      const auto it=std::find_if(m->fields.begin(),m->fields.end(),
                                 [key](const auto& f){return f.name==key;});
      if (it==m->fields.end() || it->datatype!=sensor_msgs::PointField::FLOAT32 ||
          it->offset>m->point_step-4 || it->offset%4 || m->point_step%4) return;
    }
    V origin;
    {
      std::lock_guard<std::mutex> guard(lock);
      if (history.empty() || m->header.stamp<=lastScan) return;
      auto error=[&](const auto& item){return std::abs((item->header.stamp-m->header.stamp).toSec());};
      const auto nearest=std::min_element(history.begin(),history.end(),
                                         [&](const auto& a,const auto& b){return error(a)<error(b);});
      if (error(*nearest)>.05) return;
      origin=hl::vec((*nearest)->pose.pose.position);
    }
    if (!origin.allFinite()) return;
    const V p=(origin-obs.box_min)/obs.resolution;
    std::vector<sim::ExplorationRay> returns;
    sensor_msgs::PointCloud2ConstIterator<float> x(*m,"x"),y(*m,"y"),z(*m,"z");
    for (; x!=x.end(); ++x,++y,++z) {
      V offset=V(*x,*y,*z)-origin;
      double length=offset.norm();
      if (!std::isfinite(length) || length<.01 || length>1000) continue;
      returns.push_back({offset/length,length,true});
      scan.carve(p,offset/obs.resolution);
    }
    if (returns.empty()) return;
    std::lock_guard<std::mutex> guard(lock);
    pending.insert(pending.end(),scan.changes.begin(),scan.changes.end());
    scan.changes.clear();
    // Before the trigger only the most recent raw scan is needed.
    if (start.isZero()) rays.clear();
    rays.insert(rays.end(),returns.begin(),returns.end());
    lastScan=m->header.stamp;
    ++scans;
  }

public:
  LidarBridge() {
    odomSub=nh.subscribe("odom",100,&LidarBridge::odom,this,ros::TransportHints().tcpNoDelay());
    cloudSub=nh.subscribe("cloud",4,&LidarBridge::cloud,this);
    triggerSub=nh.subscribe("trigger",1,&LidarBridge::trigger,this);
    ROS_INFO_STREAM("LiDAR grid "<<obs.dims.transpose()<<", waiting for scans and 2D Nav Goal");
  }
  void tick() {
    Odometry::ConstPtr m;
    std::vector<sim::VoxelDelta> changes;
    std::vector<sim::ExplorationRay> returns;
    const ros::Time now=ros::Time::now();
    {
      std::lock_guard<std::mutex> guard(lock);
      if (start.isZero() || history.empty() || !scans || now<start) return;
      m=history.back();
      if ((now-m->header.stamp).toSec()>.25 || (now-lastScan).toSec()>.5) return;
      obs.sim_time=(now-start).toSec();
      obs.scan_updated=obs.scan_id!=scans;
      obs.scan_id=scans;
      pending.swap(changes);
      rays.swap(returns);
    }
    obs.pos=hl::vec(m->pose.pose.position);
    obs.vel=hl::vec(m->twist.twist.linear);
    obs.omega=hl::vec(m->twist.twist.angular);
    obs.acc.setZero();
    const auto& q=m->pose.pose.orientation;
    obs.quat=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized();
    if (!obs.pos.allFinite() || !obs.vel.allFinite() || !obs.omega.allFinite() ||
        !obs.quat.coeffs().allFinite() ||
        obs.quat.norm()<.9) throw std::runtime_error("Invalid LiDAR odometry");
    std::sort(changes.begin(),changes.end(),[](auto a,auto b){return a.id<b.id;});
    obs.delta=changes.data(); obs.delta_count=changes.size();
    obs.rays=returns.data(); obs.ray_count=returns.size();
    if (!obs.step) {
      policy->reset(obs);
      obs.delta_count=obs.ray_count=0;
      obs.scan_updated=false;
    }
    const auto u=policy->compute(obs);
    ++obs.step;
    obs.delta=nullptr; obs.rays=nullptr;
    if (!u.valid || !u.des_pos.allFinite() || !u.des_vel.allFinite() || !u.des_acc.allFinite() ||
        !std::isfinite(u.des_yaw+u.des_yaw_dot)) throw std::runtime_error("Invalid policy command");
    Command cmd;
    cmd.header.stamp=now; cmd.header.frame_id="world";
    cmd.trajectory_id=1; cmd.trajectory_flag=Command::TRAJECTORY_STATUS_READY;
    hl::set(cmd.position,u.des_pos); hl::set(cmd.velocity,u.des_vel); hl::set(cmd.acceleration,u.des_acc);
    cmd.yaw=u.des_yaw; cmd.yaw_dot=u.des_yaw_dot;
    commands.publish(cmd);
  }
};
} // namespace

int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_lidar_bridge");
  try {
    LidarBridge bridge;
    ros::AsyncSpinner spinner(3);
    spinner.start();
    ros::Rate rate(50);
    while (ros::ok()) { bridge.tick(); rate.sleep(); }
  } catch (const std::exception& error) {
    ROS_FATAL("%s",error.what());
    return 1;
  }
}
