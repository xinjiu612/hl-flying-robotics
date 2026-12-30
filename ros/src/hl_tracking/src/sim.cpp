#include <geometry_msgs/PoseStamped.h>
#include "estimator.hpp"
#include "evader.hpp"
#include <hl_common/TrackEstimate.h>
#include <hl_common/route.hpp>
#include <hl_common/markers.hpp>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32.h>

using namespace hl;
using Float=std_msgs::Float32;
using Odom=nav_msgs::Odometry;
using Goal=geometry_msgs::PoseStamped;
using Estimate=hl_common::TrackEstimate;

class Tracking {
  ros::NodeHandle n{"~"};
  Bounds box{n};
  std::string family=n.param<std::string>("target_mode","agile_evader");
  bool interactive=family=="interactive", agile=family=="agile_evader";
  double speed=n.param("target_speed",3.),distance=3.,actual=0,cost=0,margin=INFINITY;
  Route route{family};
  V p=V::Zero(),target=route.at(distance);
  Q rotation=Q::Identity();
  Evader navigator{box,unsigned(n.param("seed",42)),speed,n.param<std::string>("map_type","auto")=="walls"};
  sim::World world{box.size};
  target_tracking::Estimator filter;
  target_tracking::Detector detector{unsigned(n.param("seed",42))};
  int tick=0,visible=0;
  bool ready=false,localized=false,collision=false;
  ros::Publisher estimate,ball,path,flight,frustum,sight,hud;
  ros::Subscriber map,odom,goal,compute,clearance;
  ros::Timer timer;
  Marker trail=marker("target",0,Marker::LINE_STRIP,.085,color(1,.48,.08),ros::Time());
  Marker flown=marker("aircraft",0,Marker::LINE_STRIP,.065,color(.22,.95,1),ros::Time());

  void load(const Cloud::ConstPtr& cloud) {
    if(ready) return;
    if(cloud->width) {
      sensor_msgs::PointCloud2ConstIterator<float> it(*cloud,"x");
      for(;it!=it.end();++it) {
        V q(it[0],it[1],it[2]);
        I i=world.toGrid(q).cast<int>();
        world.fill(i.x(),i.y(),i.z());
      }
    }
    world.build(); ready=true;
  }
  void lead(const Goal::ConstPtr& m) {
    V g=vec(m->pose.position);
    if(!ready || !g.allFinite() || (!m->header.frame_id.empty() && m->header.frame_id!="world")
       || !navigator.click(world,target,g)) {
      ROS_WARN("Target goal blocked or unreachable. Choose a free point."); return;
    }
    ROS_INFO("Target goal accepted %.2f %.2f",g.x(),g.y());
  }
  void draw(const target_tracking::View& view) {
    auto now=ros::Time::now();
    auto dot=marker("lead",0,Marker::SPHERE,.48,color(1,.7,.02),now);
    dot.pose.position=point(target); ball.publish(dot);
    auto line=marker("vision",0,Marker::LINE_LIST,.065,!view.los?color(1,.08,.06):
                     view.fov?color(.18,1,.25):color(1,.63,.06),now);
    line.points={point(p),point(target)}; sight.publish(line);
    auto f=marker("camera",0,Marker::LINE_LIST,.027,color(.38,.82,1,.68),now);
    f.pose.position=point(p); attitude(f.pose.orientation,rotation);
    V corners[]={{4,4,2.25},{4,-4,2.25},{4,-4,-2.25},{4,4,-2.25}};
    for(int i=0;i<4;++i) {
      f.points.push_back(point(V::Zero())); f.points.push_back(point(corners[i]));
      f.points.push_back(point(corners[i])); f.points.push_back(point(corners[(i+1)%4]));
    }
    frustum.publish(f);
    if(tick%5) return;
    auto append=[now](Marker& m,ros::Publisher& pub,V x) {
      m.header.stamp=now;
      if(m.points.empty() || (vec(m.points.back())-x).norm()>.03) m.points.push_back(point(x));
      if(m.points.size()>700) m.points.erase(m.points.begin(),m.points.begin()+100);
      if(m.points.size()>1) pub.publish(m);
    };
    append(trail,path,target); append(flown,flight,p);
    auto label=marker("stats",0,Marker::TEXT_VIEW_FACING,.83,color(.98,1,1),now);
    label.pose.position=point({0,0,8});
    std::ostringstream s;
    s<<family<<"    "<<(collision?"COLLISION":"CLEAR")<<std::fixed<<std::setprecision(1)
     <<"\nVisible "<<100.*visible/tick<<"%    range "<<std::setprecision(2)<<view.range
     <<" m\nTarget "<<actual<<" m/s    "<<cost<<" µs";
    label.text=s.str(); hud.publish(label);
  }
  void step(const ros::TimerEvent&) {
    if(!ready || !localized || !estimate.getNumSubscribers()) return;
    V before=target;
    if(agile || interactive) target=navigator.step(world,target,agile);
    else {distance+=.02*speed; target=route.at(distance);}
    actual=(target-before).norm()/.02;
    auto view=target_tracking::project(world,p,rotation,target);
    auto e=filter.update(tick,detector.capture(tick,view,target));
    Estimate m;
    m.tick=tick++; m.valid=e.valid; m.updated=e.updated; m.age_s=e.age_s;
    set(m.position,e.pos); set(m.velocity,e.vel);
    scan(world,p,[&](const V& q){m.lidar_hits.push_back(point(q));});
    estimate.publish(m);
    visible+=view.visible();
    if(margin<=0 || view.range<=.45) collision=true;
    draw(view);
  }
public:
  Tracking() {
    if(!(speed>0 && speed<=6)) throw std::invalid_argument("target_speed must be in (0,6]");
    estimate=n.advertise<Estimate>("estimate",2);
    ball=n.advertise<Marker>("target_marker",1);
    path=n.advertise<Marker>("target_path",1);
    flight=n.advertise<Marker>("flight_path",1);
    frustum=n.advertise<Marker>("fov_frustum",1);
    sight=n.advertise<Marker>("sightline",1);
    hud=n.advertise<Marker>("hud_text",1);
    map=n.subscribe("/hl_sim/global_map",1,&Tracking::load,this);
    if(interactive) goal=n.subscribe("/move_base_simple/goal",1,&Tracking::lead,this);
    odom=n.subscribe<Odom>("/odom_world",1,[this](const Odom::ConstPtr& m){
      p=vec(m->pose.pose.position);
      auto q=m->pose.pose.orientation;
      rotation=Q(q.w,q.x,q.y,q.z).normalized(); localized=true;
    });
    compute=n.subscribe<Float>("compute_us",1,[this](const Float::ConstPtr& m){cost=m->data;});
    clearance=n.subscribe<Float>("/hl_sim/min_clearance",5,[this](const Float::ConstPtr& m){margin=m->data;});
    timer=n.createTimer(ros::Duration(.02),&Tracking::step,this);
  }
};
int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_tracking");
  try {Tracking sim;ros::spin();}
  catch(const std::exception& e) {ROS_FATAL("%s",e.what());return 1;}
}
