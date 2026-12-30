#include <random>
#include <tf2_ros/static_transform_broadcaster.h>
#include "race.hpp"
#include <hl_common/markers.hpp>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <chrono>
#include <functional>

#define Policy GeneralPerf
#include "policies/racing_perf.hpp"
#undef Policy
#define Policy GeneralCompact
#include "policies/racing_compact.hpp"
#undef Policy
using namespace hl;
using Array=visualization_msgs::MarkerArray;
using namespace std::chrono;

class Race {
  ros::NodeHandle n{"~"};
  std::string policy=n.param<std::string>("policy","racing_perf");
  std::string track=n.param<std::string>("track_type","official");
  int seed=n.param("track_seed",42);
  double viewScale=1, hudOffset=26;
  int laps=n.param("laps",3);
  bool stress=n.param("stress",false),loop=n.param("loop_demo",true);
  double scale=n.param("realtime_scale",1.);
  racing::Course course;
  racing::State state;
  std::function<racing::Action(const racing::Observation&)> actor;
  int tick=0,passed=0,total=0;
  double peak=0,cost=0,margin=1;
  std::string result;
  ros::Time restart;
  Marker ribbon;
  tf2_ros::StaticTransformBroadcaster trackFrame;
  Q view=Q::Identity();
  V center=V::Zero();
  ros::Publisher locator;
  ros::Publisher gates,odom,trail,hud,status,timing;
  ros::Subscriber reset;
  ros::Timer timer;

  // NED world -> ENU world, and FRD body -> FLU body.
  static V enu(racing::V p) {return {p.y(),p.x(),-p.z()};}
  static std_msgs::ColorRGBA heat(double speed) {
    double t=std::clamp(speed*3/25,0.,3.);
    if(t<=1) return color(.05,.3+.7*t,1-t);
    if(t<=2) return color(t-1,1,0);
    return color(1,3-t,0);
  }
  Json read(const std::string& key) {
    std::ifstream file(n.param<std::string>(key,""));
    if(!file) throw std::runtime_error("Missing "+key);
    return Json::parse(file);
  }
  Json generated(const std::string& key) {
    std::istringstream stream(n.param<std::string>(key,""));
    return Json::parse(stream);
  }
  void frames() {
    Array a;
    const auto now=ros::Time::now();
    int count=course.gates.size(),next=passed%count;
    auto line=marker("centerline",0,Marker::LINE_STRIP,.07,color(.35,.75,1,.5),now);
    for(int i=0;i<count;++i) {
      const auto& g=course.gates[i];
      auto c=passed==total ? color(.64,.72,.78,.28) :
             i==next ? color(.2,1,.12) : i==(next+1)%count ? color(0,.94,1) :
             i<next ? color(.64,.72,.78,.28) : color(.2,.5,.86,.72);
      line.points.push_back(point(enu(g.x)));
      auto label=marker("gate_index",i,Marker::TEXT_VIEW_FACING,1.1*viewScale,
                        i==next && passed<total ? c : color(.88,.95,1),now);
      label.text=std::to_string(i+1);
      label.pose.position=point(enu(g.x)+V(0,0,1.65+.55*viewScale));
      a.markers.push_back(label);
      Q rot(Eigen::AngleAxisd(M_PI/2-g.yaw,V::UnitZ()));
      // A 2.7 m outer square surrounding the judge's 0.65 m opening.
      for(int k=0;k<4;++k) {
        auto m=marker("frames",4*i+k,Marker::CUBE,.5,c,now);
        bool side=k<2;
        V offset=(side?V::UnitY():V::UnitZ())*(k%2?-.8375:.8375);
        m.pose.position=point(enu(g.x)+rot*offset);
        attitude(m.pose.orientation,rot);
        m.scale.y=side?1.025:.65; m.scale.z=side?2.7:1.025;
        a.markers.push_back(m);
      }
    }
    line.points.push_back(line.points.front());
    a.markers.push_back(line);
    gates.publish(a);
  }
  void begin() {
    if(policy=="racing_perf") actor=racing::GeneralPerf{};
    else if(policy=="racing_compact") actor=racing::GeneralCompact{};
    else throw std::invalid_argument("unknown policy "+policy);
    state=course.start;
    tick=passed=0; peak=cost=0; margin=1; result.clear();
    ribbon=marker("speed",0,Marker::LINE_STRIP,.17,color(1,1,1),ros::Time::now());
    ribbon.points.push_back(point(enu(state.x))); ribbon.colors.push_back(heat(0));
    auto clear=ribbon; clear.action=Marker::DELETE; trail.publish(clear);
    frames();
    std_msgs::String msg; msg.data="running"; status.publish(msg);
  }
  void publish() {
    const auto now=ros::Time::now();
    nav_msgs::Odometry m;
    m.header.frame_id="world"; m.header.stamp=now; m.child_frame_id="racer";
    m.pose.pose.position=point(enu(state.x));
    const Q world(0,M_SQRT1_2,M_SQRT1_2,0),body(0,1,0,0);
    Q orientation=(world*state.q.cast<double>()*body).normalized();
    attitude(m.pose.pose.orientation,orientation);
    set(m.twist.twist.linear,orientation.conjugate()*enu(state.v));
    set(m.twist.twist.angular,body*state.rates.cast<double>());
    odom.publish(m);
    // Keep a small halo around the mesh at the full-course zoom level.
    auto halo=marker("locator",0,Marker::LINE_STRIP,.115,color(1,.75,.12),now);
    for(int j=0;j<=32;++j) {
      double a=j*M_PI/16;
      halo.points.push_back(point(enu(state.x)+V(1.25*cos(a),1.25*sin(a),0)));
    }
    locator.publish(halo);
    ribbon.points.push_back(m.pose.pose.position);
    ribbon.colors.push_back(heat(state.v.norm()));
    if(tick%5 && result.empty()) return;
    ribbon.header.stamp=now; trail.publish(ribbon);
    auto label=marker("timing",0,Marker::TEXT_VIEW_FACING,1.55*viewScale,color(.93,1,1),now);
    label.pose.position=point(center+view*V(-hudOffset,0,6));
    std::ostringstream s;
    s<<policy<<"    "<<track<<"    "<<(result.empty()?"RACING":result)<<"    Stress "<<(stress?"ON":"OFF")
     <<"\nLap "<<std::min(laps,1+passed/int(course.gates.size()))<<"/"<<laps
     <<"    Gate "<<passed<<"/"<<total<<std::fixed<<std::setprecision(2)<<"    "<<tick*.01<<" s"
     <<"\n"<<state.v.norm()<<" m/s    peak "<<peak<<" m/s    "<<cost<<" µs";
    label.text=s.str(); hud.publish(label);
  }
  void step(const ros::TimerEvent&) {
    if(!result.empty()) {
      if(loop && ros::Time::now()>=restart) begin();
      return;
    }
    const auto i=passed%course.gates.size();
    auto obs=racing::observe(state,course,i);
    auto start=steady_clock::now();
    auto u=actor(obs);
    cost=duration<double,std::micro>(steady_clock::now()-start).count();
    std_msgs::Float32 c; c.data=cost; timing.publish(c);
    for(float v:u) if(!std::isfinite(v)||std::abs(v)>1) throw std::runtime_error("invalid action");
    auto next=racing::advance(state,u,course.params);
    auto verdict=racing::judge(course,i,state,next);
    ++tick;
    if(verdict.pass) {++passed; margin=std::min(margin,double(verdict.margin)); frames();}
    if(!verdict.failure && tick<course.steps) state=next;
    peak=std::max(peak,double(state.v.norm()));
    if(verdict.failure) result=verdict.failure;
    else if(passed==total) result="finish";
    else if(tick>=course.steps) result="timeout";
    publish();
    if(!result.empty()) {
      std::ostringstream s;
      s<<result<<" gates="<<passed<<" time="<<tick*.01<<" peak="<<peak<<" min_margin="<<margin;
      std_msgs::String msg; msg.data=s.str(); status.publish(msg);
      ROS_INFO_STREAM(msg.data);
      restart=ros::Time::now()+ros::Duration(2);
      if(!loop) {ros::WallDuration(.25).sleep(); ros::shutdown();}
    }
  }
public:
  Race() {
    if(laps<1 || laps>100 || !(scale>0 && scale<=10)) throw std::invalid_argument("invalid laps or scale");
    auto type=track;
    if(type=="random") {
      auto row=generated("generated");
      course=racing::load(row);
      track=row["family"].str()+" #"+std::to_string(seed);
    } else {
      course=racing::load(read("track")["scenarios"].arr().at(0));
    }
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> unit(-1,1);
    if(type=="rotated") {
      auto yaw=n.param<std::string>("track_yaw_deg","auto");
      float angle=yaw=="auto"?unit(rng)*racing::pi:std::stof(yaw)*racing::pi/180;
      if(!std::isfinite(angle)) throw std::invalid_argument("invalid track_yaw_deg");
      course.rotation=angle;
      racing::Q r(Eigen::AngleAxisf(angle,racing::V::UnitZ()));
      course.start.x=r*course.start.x; course.start.v=r*course.start.v;
      course.start.q=r*course.start.q;
      for(auto& g:course.gates) g=racing::Gate(r*g.x,g.yaw+angle);
    } else if(type=="perturbed") {
      for(auto& g:course.gates) {
        racing::V jitter;
        jitter.x()=.1f*unit(rng); jitter.y()=.1f*unit(rng); jitter.z()=.045f*unit(rng);
        g=racing::Gate(g.x+jitter,g.yaw+.035f*unit(rng));
      }
    } else if(type!="official" && type!="random") throw std::invalid_argument("unknown track_type "+type);
    course.fit();
    ROS_INFO_STREAM(track<<" gates="<<course.gates.size()<<" first gate NED "<<course.gates.front().x.transpose());
    if(stress) {
      auto p=generated("perturbation");
      ROS_INFO_STREAM("Stress seed="<<n.param("stress_seed",43000)<<" mass="<<p["mass"].num()
                      <<" wind="<<p["wind"].vec().transpose());
      course.params={float(p["mass"].num()),float(p["thrust"].num()),float(p["lag"].num()),
                     float(p["drag"].num()),p["wind"].vec().cast<float>()};
    }
    course.laps=laps;
    course.steps=std::max(course.steps,(type=="random" ? 4000 : 1500)*laps);
    total=laps*course.gates.size();
    // The display frame turns with the course. All published geometry
    // and odometry remain in the ROS ENU world frame.
    view=Q(Eigen::AngleAxisd(-course.rotation,V::UnitZ()));
    V lo=view.conjugate()*enu(course.start.x), hi=lo;
    for(const auto& gate:course.gates) {
      V p=view.conjugate()*enu(gate.x);
      lo=lo.cwiseMin(p); hi=hi.cwiseMax(p);
    }
    center=view*V((hi.x()+lo.x())/2,(hi.y()+lo.y())/2,0);
    // Match the Orbit pitch and distance in RViz. Shift its target along
    // the camera axis to leave room for the horizon, labels and timing.
    viewScale=std::max({.68,(hi.y()-lo.y()+10)/89.,(hi.x()-lo.x()+22)/72.});
    hudOffset=(hi.x()-lo.x())/2+12*viewScale;
    geometry_msgs::TransformStamped tf;
    tf.header.stamp=ros::Time::now(); tf.header.frame_id="world";
    tf.child_frame_id="track_view";
    set(tf.transform.translation,center);
    attitude(tf.transform.rotation,view);
    auto camera=tf;
    camera.child_frame_id="track_camera";
    set(camera.transform.translation,center+view*V(cos(.98),0,sin(.98))*(88*(viewScale-1)));
    trackFrame.sendTransform(std::vector<geometry_msgs::TransformStamped>{tf,camera});
    locator=n.advertise<Marker>("locator",1);
    gates=n.advertise<Array>("gates",1,true);
    trail=n.advertise<Marker>("traj_ribbon",1,true);
    hud=n.advertise<Marker>("hud_text",1,true);
    odom=n.advertise<nav_msgs::Odometry>("odom",3);
    status=n.advertise<std_msgs::String>("status",1,true);
    timing=n.advertise<std_msgs::Float32>("compute_us",10);
    reset=n.subscribe<std_msgs::Empty>("reset",1,[this](const std_msgs::Empty::ConstPtr&){begin();});
    begin();
    timer=n.createTimer(ros::Duration(.01/scale),&Race::step,this);
  }
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_racing");
  try {Race race; ros::spin();}
  catch(const std::exception& e) {ROS_FATAL("%s",e.what());return 1;}
}
