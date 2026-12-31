#include "episode.hpp"
#include <hl_common/markers.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <std_srvs/Empty.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <chrono>
#include <thread>

namespace {
using sim::Episode;
using sim::V;
using hl::Marker;
using Clock=std::chrono::steady_clock;

uint32_t parseSeed(const std::string& s) {
  size_t start=(!s.empty() && (s[0]=='-' || s[0]=='+')) ? 1 : 0;
  if (start==s.size() || s.find_first_not_of("0123456789",start)!=std::string::npos)
    throw std::invalid_argument("seed must be a decimal integer");
  uint32_t seed=0;
  for (size_t i=start; i<s.size(); ++i) seed=10*seed+(s[i]-'0');
  return s[0]=='-' ? 0u-seed : seed;
}

// Expose only the solid surface. In caves the rock behind it can fill
// millions of voxels and would obscure the interior.
std::vector<V> surface(const sim::World& w) {
  const auto& g=w.layers.front();
  std::vector<V> points;
  for (int z=0; z<g.z; ++z) for (int y=0; y<g.y; ++y) for (int x=0; x<g.x; ++x) {
    const auto i=g.index(x,y,z);
    if (!g.bits[i] || (x+y+z)%3) continue;
    if ((x && !g.bits[i-1]) || (x+1<g.x && !g.bits[i+1]) ||
        (y && !g.bits[i-g.x]) || (y+1<g.y && !g.bits[i+g.x]) ||
        (z && !g.bits[i-g.x*g.y]) || (z+1<g.z && !g.bits[i+g.x*g.y]))
      points.push_back(w.center(i));
  }
  return points;
}

Marker fieldOfView(const Episode& e, ros::Time now) {
  auto m=hl::marker("sensor",0,Marker::LINE_LIST,.04,hl::color(1,.72,.14,.9),now);
  m.pose.position=hl::point(e.state.pos);
  auto line=[&](V a,V b) { m.points.push_back(hl::point(a)); m.points.push_back(hl::point(b)); };
  if (e.mode==sim::ExplorationSensor::Depth) {
    hl::attitude(m.pose.orientation,e.state.quat);
    const V corners[]={{2,2,1.125},{2,-2,1.125},{2,-2,-1.125},{2,2,-1.125}};
    for (int i=0; i<4; ++i) {
      line(V::Zero(),corners[i]);
      line(corners[i],corners[(i+1)%4]);
    }
  } else {
    // LiDAR rays are world-aligned in the reference sensor.
    auto ring=[](int i)->V { return {1.55*cos(i*M_PI/36),1.55*sin(i*M_PI/36),0}; };
    for (int i=0; i<72; ++i) line(ring(i),ring(i+1));
  }
  return m;
}

// Match the configured Orbit view. Shift its reference along the viewing
// axis for larger worlds, without transforming any map, flight or sensor data.
constexpr double pitch=1.08, azimuth=.18;
double viewScale(const Episode& e) { return e.world.size.head<2>().maxCoeff()/20.; }

class Demo {
  tf2_ros::StaticTransformBroadcaster view;
  void frameView(const Episode& e) {
    geometry_msgs::TransformStamped tf;
    tf.header.frame_id="world";
    tf.header.stamp=ros::Time::now();
    tf.child_frame_id="exploration_view";
    tf.transform.rotation.w=1;
    double offset=38*(viewScale(e)-1);
    hl::set(tf.transform.translation, {offset*cos(pitch)*cos(azimuth),
        offset*cos(pitch)*sin(azimuth),offset*sin(pitch)});
    view.sendTransform(tf);
  }

  ros::NodeHandle nh{"~"};
  ros::Publisher odom=nh.advertise<nav_msgs::Odometry>("odom",1,true);
  ros::Publisher world_odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1,true);
  ros::Publisher truth=nh.advertise<hl::Cloud>("truth_map",1,true);
  ros::Publisher obstacles=nh.advertise<hl::Cloud>("discovered_obstacles",1,true);
  ros::Publisher free_space=nh.advertise<hl::Cloud>("discovered_free",1,true);
  ros::Publisher path_pub=nh.advertise<nav_msgs::Path>("path_history",1,true);
  ros::Publisher fov=nh.advertise<Marker>("fov_frustum",1,true);
  ros::Publisher hud=nh.advertise<Marker>("hud_text",1,true);
  ros::Publisher status=nh.advertise<std_msgs::String>("status",1,true);
  ros::ServiceServer reset_service;
  ros::Subscriber goal,reset_topic;
  std::string policy=nh.param<std::string>("policy","lidar_perf");
  std::string family=nh.param<std::string>("map_type","rooms");
  uint32_t seed=parseSeed(nh.param<std::string>("seed","100000"));
  int rotation=nh.param("rotation_quarters",0);
  double scale=nh.param("realtime_scale",1.);
  bool ghost=nh.param("show_truth_ghost",true), restart=false;
  nav_msgs::Path path;
  std::vector<V> hits,free_points;

  bool reset(std_srvs::Empty::Request&,std_srvs::Empty::Response&) {
    restart=true;
    return true;
  }

  void record(const Episode& e, const nav_msgs::Odometry& msg) {
    geometry_msgs::PoseStamped p;
    p.header=msg.header;
    p.pose=msg.pose.pose;
    path.poses.push_back(p);
    if (e.status=="collision") return;
    const auto& grid=e.world.layers[0];
    for (auto d : e.scanner->changes) {
      if (d.state==sim::Evidence::Occupied) hits.push_back(e.world.center(d.id));
      else if ((d.id%grid.x)%4==0 && (d.id/grid.x%grid.y)%4==0 && (d.id/grid.x/grid.y)%4==0)
        free_points.push_back(e.world.center(d.id));
    }
  }

  void telemetry(const Episode& e, ros::Time now) {
    double clearance=e.world.distance(e.state.pos,e.state.pos)-.25;
    bool collision=e.status=="collision";
    Json result=Json::Obj{
      {"policy",policy},{"map_type",family},{"seed",double(seed)},{"rotation_quarters",rotation},
      {"occupancy_hash",e.world.fingerprint},{"retry",e.retry},{"terminal",e.status},
      {"step",e.state.step},{"scans",e.scans},{"rays",int(e.scanner->packet.size())},
      {"time",e.state.sim_time},{"seen",e.seen},{"reachable",e.reachable->count},
      {"coverage",e.coverage()},{"T90_s",e.t90},{"T95_s",e.t95},{"length_m",e.length},
      {"jerk_rms",e.jerkRms()},{"omega_xy_rms",e.omegaXYRms()},
      {"collisions",int(collision)},{"clearance_m",clearance},{"compute_ms",e.compute_ms}};
    std::ostringstream out;
    out<<std::setprecision(15);
    result.write(out);
    std_msgs::String msg;
    msg.data=out.str();
    status.publish(msg);
    if (e.finished()) ROS_INFO_STREAM("Exploration result "<<msg.data);

    auto m=hl::marker("coverage",0,Marker::TEXT_VIEW_FACING,.93*viewScale(e),
        collision ? hl::color(1,.24,.17) : hl::color(.91,.98,1),now);
    double back=12*viewScale(e);
    m.pose.position=hl::point({-back*cos(azimuth),-back*sin(azimuth),6*viewScale(e)});
    std::ostringstream text;
    text<<std::fixed<<std::setprecision(1)<<policy<<"  |  "<<family<<"  #"<<seed
        <<"\nCoverage "<<100*e.coverage()<<"% / 95%   |   "<<e.state.sim_time<<" s   |   "<<e.length<<" m"
        <<"\nT90 ";
    if (e.t90<0) text<<"--"; else text<<e.t90<<" s";
    text<<"   T95 ";
    if (e.t95<0) text<<"--"; else text<<e.t95<<" s";
    text<<"   |   "<<e.status<<"\n"<<(collision?"COLLISION ":"Clearance ")
        <<std::setprecision(3)<<clearance<<" m   |   peak "<<e.compute_ms<<" ms";
    m.text=text.str();
    hud.publish(m);
  }

  void runEpisode() {
    Episode e(policy,family,seed,rotation);
    ROS_INFO_STREAM("Generated "<<family<<" seed="<<seed<<" rotation="<<rotation
                    <<" hash="<<e.world.fingerprint<<" reachable="<<e.reachable->count);
    frameView(e);
    hits.clear(); free_points.clear(); path.poses.clear();
    if (ghost) truth.publish(hl::cloud(surface(e.world),ros::Time::now()));
    auto start=Clock::now(), next_cloud=start;
    while (ros::ok() && !restart) {
      auto now=ros::Time::now();
      nav_msgs::Odometry msg;
      msg.header.stamp=now; msg.header.frame_id="world"; msg.child_frame_id="quadrotor";
      msg.pose.pose.position=hl::point(e.state.pos);
      hl::attitude(msg.pose.pose.orientation,e.state.quat);
      hl::set(msg.twist.twist.linear,e.state.vel);
      hl::set(msg.twist.twist.angular,e.state.omega);
      odom.publish(msg);
      world_odom.publish(msg);
      if (e.state.step%5==0 || e.finished()) {
        record(e,msg);
        telemetry(e,now);
        fov.publish(fieldOfView(e,now));
        // Throttle only the large display snapshots, never the sensor or controller.
        if (Clock::now()>=next_cloud || e.finished()) {
          path.header=msg.header;
          path_pub.publish(path);
          obstacles.publish(hl::cloud(hits,now));
          free_space.publish(hl::cloud(free_points,now));
          next_cloud=Clock::now()+std::chrono::milliseconds(200);
        }
      }
      if (e.finished()) {
        // Keep final observations and the non-latched EGO mesh visible for late RViz joins.
        while (ros::ok() && !restart) {
          ros::spinOnce();
          msg.header.stamp=ros::Time::now();
          odom.publish(msg); world_odom.publish(msg);
          ros::WallDuration(.1).sleep();
        }
        break;
      }
      ros::spinOnce();
      if (restart || !ros::ok()) break;
      e.advance();
      if (scale>0) {
        auto due=start+std::chrono::duration<double>(e.state.sim_time/scale);
        while (ros::ok() && !restart && Clock::now()<due) {
          std::this_thread::sleep_until(std::min<decltype(due)>(due,Clock::now()+std::chrono::milliseconds(20)));
          ros::spinOnce();
        }
      }
    }
  }
public:
  void run() {
    if (!std::isfinite(scale) || scale<0) throw std::invalid_argument("Invalid realtime_scale");
    reset_service=nh.advertiseService("reset",&Demo::reset,this);
    reset_topic=nh.subscribe<std_msgs::Empty>("reset",1,[this](const std_msgs::Empty::ConstPtr&){restart=true;});
    goal=nh.subscribe<geometry_msgs::PoseStamped>("/move_base_simple/goal",1,
        [this](const geometry_msgs::PoseStamped::ConstPtr&){restart=true;});
    while (ros::ok()) {
      restart=false;
      runEpisode();
      ++seed;
    }
  }
};
} // namespace

int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_exploration");
  try { Demo().run(); }
  catch (const std::exception& e) { ROS_FATAL_STREAM(e.what()); return 1; }
  return 0;
}
