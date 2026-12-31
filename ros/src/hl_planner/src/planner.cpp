#include <hl_planner/policies/interface.hpp>
#include <hl_common/CheckGoal.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/Float32.h>
#include <visualization_msgs/Marker.h>
#include <deque>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <cstring>

using namespace hl;
using Odom=nav_msgs::Odometry;
using Pose=geometry_msgs::PoseStamped;
using Cmd=quadrotor_msgs::PositionCommand;
using Marker=visualization_msgs::Marker;
using Float=std_msgs::Float32;
using Image=sensor_msgs::Image;

class Planner {
  ros::NodeHandle n{"~"};
  Bounds bounds{n};
  GridMap grid{bounds};
  std::string name=n.param<std::string>("policy","lidar_perf");
  std::unique_ptr<IControlPolicy> policy=makePolicy(name);
  bool depthMode=name.find("depth")!=std::string::npos;
  bool dynamicPolicy=name.rfind("dynamic_",0)==0;
  std::vector<V> scan;
  bool moving=n.param("dynamic_obstacles",false);
  bool checkSim=n.param("check_sim_goal",false);
  double goalZ=n.param("goal_z",2.), tolerance=n.param("goal_tolerance",.5);
  Observation o;
  std::deque<Odom::ConstPtr> history;
  std::vector<float> pixels=std::vector<float>(160*90,20.f);
  ros::Time lastSensor;
  V p=V::Zero(), v=V::Zero(), hold=V::Zero();
  Q q=Q::Identity();
  double yaw=0.,clearance=NAN,usec=0.;
  bool active=false, reset=false, capture=false, reached=false;
  unsigned id=0,ticks=0;
  ros::Subscriber odomSub,lidarSub,depthSub,goalSub,clearSub;
  ros::Publisher cmdPub,mapPub,goalPub,pathPub,arrowPub,hudPub,timePub;
  ros::ServiceClient validity;
  ros::Timer timer;
  nav_msgs::Path path;

  static Q attitude(const Odom& m) {
    auto r=m.pose.pose.orientation;
    return Q(r.w,r.x,r.y,r.z).normalized();
  }
  static double heading(const Q& rot) {
    V axis=rot*V::UnitX();
    return std::atan2(axis.y(),axis.x());
  }
  void odom(const Odom::ConstPtr& msg) {
    V pos=vec(msg->pose.pose.position), vel=vec(msg->twist.twist.linear);
    Q rot=attitude(*msg);
    if(!pos.allFinite() || !vel.allFinite() || !rot.coeffs().allFinite() || rot.norm()<.9) return;
    p=pos; v=vel; q=rot;
    if (history.empty()) {hold=p; yaw=heading(q);}
    history.push_back(msg);
    if(history.size()>150) history.pop_front();
  }
  bool align(const ros::Time& stamp) {
    if(history.empty() || (dynamicPolicy && stamp<=lastSensor)) return false;
    auto nearest=std::min_element(history.begin(),history.end(),[&](const auto& a,const auto& b){
      return std::abs((a->header.stamp-stamp).toSec()) < std::abs((b->header.stamp-stamp).toSec());
    });
    const Odom& m=**nearest;
    if(std::abs((m.header.stamp-stamp).toSec())>.05) return false;
    o.pos=vec(m.pose.pose.position); o.vel=vec(m.twist.twist.linear); o.quat=attitude(m);
    o.acc.setZero();
    if(nearest!=history.begin()) {
      const Odom& prior=**std::prev(nearest);
      double dt=(m.header.stamp-prior.header.stamp).toSec();
      if(dt>.001 && dt<.05) o.acc=(o.vel-vec(prior.twist.twist.linear))/dt;
    }
    return true;
  }
  void lidar(const Cloud::ConstPtr& msg) {
    if(depthMode || msg->header.frame_id!="world") return;
    if(dynamicPolicy && !align(msg->header.stamp)) return;
    if(moving || dynamicPolicy) grid.clear();
    scan.clear();
    if(msg->width && msg->height) {
      if (msg->is_bigendian || msg->point_step<12 ||
          msg->data.size()!=size_t(msg->width)*msg->height*msg->point_step) return;
      for (const char* key:{"x","y","z"}) {
        auto it=std::find_if(msg->fields.begin(),msg->fields.end(),[key](const auto& f){return f.name==key;});
        if (it==msg->fields.end() || it->datatype!=sensor_msgs::PointField::FLOAT32 ||
            it->offset>msg->point_step-4 || it->offset%4 || msg->point_step%4) {
          ROS_WARN_THROTTLE(2,"Invalid XYZ field in lidar_cloud"); return;
        }
      }
      try {
        sensor_msgs::PointCloud2ConstIterator<float> x(*msg,"x"), y(*msg,"y"), z(*msg,"z");
        for(;x!=x.end();++x,++y,++z) {
          V hit(*x,*y,*z);
          if(!hit.allFinite()) continue;
          if(dynamicPolicy) scan.push_back(hit);
          grid.insert(hit); // display and external goal validation only for HL-Dyn
        }
      } catch(const std::runtime_error& e) { ROS_WARN_THROTTLE(2,"%s",e.what()); return; }
    }
    lastSensor=msg->header.stamp;
    if(dynamicPolicy) {
      o.scan_hits=scan.empty()?nullptr:scan.data();
      o.scan_hit_count=scan.size();
      tick();
    }
  }
  void depth(const Image::ConstPtr& msg) {
    if(!depthMode || history.empty()) return;
    if(msg->width!=160 || msg->height!=90 || msg->encoding!="32FC1" || msg->is_bigendian ||
       msg->step<640 || msg->data.size()<size_t(msg->step)*90) {
      ROS_WARN_THROTTLE(2,"Expected little-endian FLU 160x90 32FC1"); return;
    }
    if(!align(msg->header.stamp)) return;
    if(moving || dynamicPolicy) grid.clear();
    for(int r=0;r<90;++r) {
      std::memcpy(pixels.data()+160*r,msg->data.data()+msg->step*r,640);
      for(int c=0;c<160;++c) {
        float& d=pixels[160*r+c];
        if(!(d>0 && d<20)) { if(!dynamicPolicy) d=20; }
        else if(!(r%3) && !(c%3))
          grid.insert(o.pos+o.quat*V(d,d*(80-c)/80.,d*(45-r)/80.));
      }
    }
    lastSensor=msg->header.stamp; o.depth_updated=true;
    if(dynamicPolicy) tick();
  }
  void goal(const Pose::ConstPtr& msg) {
    V g=vec(msg->pose.position);
    if(!g.allFinite() || (!msg->header.frame_id.empty() && msg->header.frame_id!="world")) {
      ROS_WARN("Goal must be finite in the world frame"); return;
    }
    if(std::abs(g.z())<1e-6) g.z()=goalZ;
    V safe=bounds.clamp(g,.85);
    if((safe-g).norm()>1e-5) ROS_WARN_STREAM("Clamped goal to "<<safe.transpose());
    if(checkSim) {
      hl_common::CheckGoal check;
      check.request.point=point(safe);
      if(!validity.call(check)) {ROS_WARN("World not ready. Retry this goal."); return;}
      if(!check.response.clear) {ROS_WARN("Goal inside or too close to an obstacle. Keeping previous target.");return;}
    } else if(grid.isInflatedOccupied(safe)) {
      ROS_WARN("Goal in a perceived obstacle. Keeping previous target."); return;
    }
    ++id; o.goal=safe; o.step=0; active=reset=true; capture=reached=false;
    ROS_INFO_STREAM("Goal "<<id<<" accepted: "<<o.goal.transpose());
  }
  void onClearance(const Float::ConstPtr& m) {clearance=m->data;}

  Marker marker(int type,int index,double r,double g,double b,double scale) {
    Marker m; m.header.frame_id="world"; m.header.stamp=ros::Time::now();
    m.id=index; m.ns="hl"; m.type=type; m.pose.orientation.w=1;
    m.color.r=r; m.color.g=g; m.color.b=b; m.color.a=1;
    m.scale.x=m.scale.y=m.scale.z=scale;
    return m;
  }
  void visuals(const Cmd& cmd) {
    if(id) {
      auto target=marker(Marker::SPHERE,0,1,.36,.09,.48);
      target.pose.position=point(o.goal); goalPub.publish(target);
      auto ring=marker(Marker::LINE_STRIP,1,1,.78,.12,.055);
      for(int i=0;i<=64;++i) {
        double a=i*M_PI/32;
        ring.points.push_back(point(o.goal+V(.62*cos(a),0,.62*sin(a))));
      }
      goalPub.publish(ring);
    }
    auto arrow=marker(Marker::ARROW,2,.25,1,.57,.09);
    arrow.points={point(p),point(p+.55*vec(cmd.velocity))};
    arrow.scale.y=.2; arrow.scale.z=.27;
    if(vec(cmd.velocity).norm()<.05) arrow.action=Marker::DELETE;
    arrowPub.publish(arrow);
    auto hud=marker(Marker::TEXT_VIEW_FACING,3,.98,1,1,.78);
    hud.pose.position=point(p+V(0,0,3.45));
    std::ostringstream s;
    s<<name<<"  |  "<<(active?"FLYING":reached?"REACHED":"HOVER")
     <<std::fixed<<std::setprecision(2)<<"\n"<<v.norm()<<" m/s    goal "<<(id?(o.goal-p).norm():0.)<<" m"
     <<"\nclear ";
    if(std::isfinite(clearance)) s<<clearance<<" m"; else s<<"--";
    s<<"    "<<std::setprecision(0)<<usec<<" µs";
    hud.text=s.str(); hudPub.publish(hud);
    Pose pose; pose.header=cmd.header; pose.pose=history.back()->pose.pose;
    if(path.poses.empty() || (vec(path.poses.back().pose.position)-p).norm()>.05) {
      path.poses.push_back(pose);
      if(path.poses.size()>5000) path.poses.erase(path.poses.begin(),path.poses.begin()+500);
      path.header=cmd.header; pathPub.publish(path);
    }
    if(ticks%25==0 && mapPub.getNumSubscribers())
      mapPub.publish(cloud(grid.observed(),cmd.header.stamp));
  }

  // Bound braking distance against the six limits even for the depth policies,
  // whose native search extent is larger than the simulated world.
  void guard(V& a) const {
    for(int k=0;k<3;++k) for(double sign:{-1.,1.}) {
      double d=sign>0 ? bounds.high[k]-p[k] : p[k]-bounds.low[k];
      double closing=std::max(0.,sign*v[k]);
      if(d<.4+closing*.21+closing*closing/(1.45*o.a_max))
        a[k]=-sign*std::min(o.a_max,closing*6+std::max(0.,.5-d)*8);
    }
    if(a.norm()>o.a_max) a*=o.a_max/a.norm();
  }

  void onTimer(const ros::TimerEvent&) {
    // HL-Dyn tracks motion between successive sensor frames. Never feed a
    // scan twice. The timer retains command publication during sensor loss.
    if(!dynamicPolicy || (ros::Time::now()-lastSensor).toSec()>.04) tick();
  }
  void tick() {
    if(history.empty()) return;
    ros::Time now=ros::Time::now();
    if((now-history.back()->header.stamp).toSec()>.25) {
      ROS_WARN_THROTTLE(1,"Stale odometry, suspending commands");return;
    }
    double dist=(o.goal-p).norm();
    // The dynamic benchmark ends on entry to the goal ball. Hand off to
    // position hold before a fly-through policy accelerates away again.
    // Only capture if a quarter-second coast still ends inside the ball.
    const bool settling=dynamicPolicy && v.norm()<2.5 &&
                        (p+.25*v-o.goal).norm()<=tolerance;
    if(active && dist<=std::max(.48,tolerance) && (v.norm()<.65 || settling)) capture=true;
    if(capture && active && dist<=std::min(.2,tolerance) && v.norm()<.2) {
      active=false; reached=true; hold=o.goal;
      ROS_INFO("Goal %u reached. Holding position.",id);
    }
    ControlSetpoint c{hold,V::Zero(),V::Zero(),yaw};
    if(active && capture) c.position=o.goal;
    if(active && !capture) {
      bool stale=lastSensor.isZero() || (now-lastSensor).toSec()>(dynamicPolicy?.04:.22);
      if(!dynamicPolicy && (!depthMode || !o.depth_updated)) {o.pos=p;o.vel=v;o.quat=q;}
      double course=std::atan2(o.goal.y()-p.y(),o.goal.x()-p.x());
      bool turn=depthMode && reset && std::abs(std::remainder(course-heading(q),2*M_PI))>.35;
      if(stale || turn || !bounds.inside(o.pos) || !bounds.inside(p)) {
        if(stale) ROS_WARN_THROTTLE(1,"Waiting for fresh sensor data");
        c={p,v,-4*v,turn?course:yaw}; reset=true; o.step=0;
      } else {
        o.sim_time=o.step*.02;
        if(reset) {policy->reset(o); reset=false;}
        auto t=std::chrono::steady_clock::now();
        c=policy->compute(o);
        usec=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-t).count();
        Float timing; timing.data=usec; timePub.publish(timing);
        ++o.step;
        // The benchmark ends on entering the goal ball at any speed.
        // Limit closing speed on aligned approaches so SO(3) can settle.
        if(dynamicPolicy && dist>1e-6) {
          V axis=(o.goal-p)/dist;
          double closing=v.dot(axis);
          double brake=.8*o.a_max;
          double limit=std::sqrt(2*brake*std::max(0.,dist-.12));
          if(closing>0 && (v-closing*axis).norm()<1.2 && dist<4.) {
            double along=c.acceleration.dot(axis);
            double cap=(limit-closing)/.16-closing*brake/std::max(.5,limit);
            c.acceleration+=std::min(0.,cap-along)*axis;
          }
        }
      }
      guard(c.acceleration);
    }
    if(!active) usec=0;
    o.depth_updated=false;
    Cmd cmd;
    cmd.header.stamp=now; cmd.header.frame_id="world";
    cmd.trajectory_id=id;
    cmd.trajectory_flag=reached?Cmd::TRAJECTORY_STATUS_COMPLETED:Cmd::TRAJECTORY_STATUS_READY;
    set(cmd.position,c.position); set(cmd.velocity,c.velocity); set(cmd.acceleration,c.acceleration);
    // EGO cuts thrust for large attitude errors. Slew the reference across
    // wraparound, including a 180-degree mid-flight reversal.
    double delta=std::clamp(std::remainder(c.yaw-yaw,2*M_PI),-.042,.042);
    cmd.yaw=yaw=std::remainder(yaw+delta,2*M_PI); cmd.yaw_dot=delta/.02;
    cmdPub.publish(cmd);
    if(++ticks%5==0) visuals(cmd);
  }
public:
  Planner() {
    o.map=dynamicPolicy?nullptr:&grid; o.depth_data=pixels.data();
    o.v_max=n.param("v_max",4.); o.a_max=n.param("a_max",5.);
    o.sensing_radius=n.param("sensing_radius",7.);
    if(!std::isfinite(o.v_max+o.a_max+o.sensing_radius+goalZ+tolerance) ||
       !(o.v_max>0 && o.a_max>0 && o.sensing_radius>0 && tolerance>0 && tolerance<=.5))
      throw std::invalid_argument("positive limits required, goal_tolerance must be <= 0.5");
    if(checkSim) validity=n.serviceClient<hl_common::CheckGoal>("/hl_sim/check_goal");
    auto hints=ros::TransportHints().tcpNoDelay();
    odomSub=n.subscribe("/odom_world",30,&Planner::odom,this,hints);
    if(depthMode) depthSub=n.subscribe("/hl_sim/depth_image",1,&Planner::depth,this,hints);
    else lidarSub=n.subscribe("/hl_sim/lidar_cloud",1,&Planner::lidar,this,hints);
    clearSub=n.subscribe("/hl_sim/min_clearance",1,&Planner::onClearance,this);
    goalSub=n.subscribe("/move_base_simple/goal",1,&Planner::goal,this,hints);
    cmdPub=n.advertise<Cmd>("/planning/pos_cmd",1);
    mapPub=n.advertise<Cloud>("local_map",1,true);
    goalPub=n.advertise<Marker>("goal_marker",4);
    pathPub=n.advertise<nav_msgs::Path>("path_history",1,true);
    arrowPub=n.advertise<Marker>("cmd_vel_arrow",1);
    hudPub=n.advertise<Marker>("hud_text",1);
    timePub=n.advertise<Float>("compute_us",10);
    timer=n.createTimer(ros::Duration(.02),&Planner::onTimer,this);
    ROS_INFO("Loaded frozen %s",name.c_str());
  }
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_planner");
  try {Planner planner; ros::spin();}
  catch(const std::exception& e) {ROS_FATAL("%s",e.what());return 1;}
}
