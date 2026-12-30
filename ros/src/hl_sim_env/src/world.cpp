#include "moving.hpp"
#include <hl_common/route.hpp>
#include <hl_common/types.hpp>
#include <hl_common/CheckGoal.h>
#include <sensor_msgs/Image.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32.h>
#include <random_forest.hpp>
#include <perlinnoise.hpp>
#include <maze.hpp>
#include <cstring>
#include <random>

using namespace hl;

class World {
  ros::NodeHandle n{"~"};
  Bounds bounds{n};
  Moving moving{n,bounds};
  I dim=(bounds.size*10).array().round().cast<int>();
  std::vector<uint8_t> voxels=std::vector<uint8_t>(dim.prod());
  std::vector<V> surface, beams;
  V position=V::Zero(), previous=V::Zero();
  bool started=false;
  Q orientation=Q::Identity();
  ros::Time stamp;
  double range=n.param("sensing_radius",7.);
  ros::Publisher global, ego, lidar, depth, margin;
  ros::ServiceServer check;
  ros::Subscriber odom;
  ros::Timer timer;

  int index(int x,int y,int z) const {return (z*dim.y()+y)*dim.x()+x;}
  bool inside(int x,int y,int z) const {
    return unsigned(x)<unsigned(dim.x()) && unsigned(y)<unsigned(dim.y()) &&
           unsigned(z)<unsigned(dim.z());
  }
  bool occupied(int x,int y,int z) const {
    return inside(x,y,z) && voxels[index(x,y,z)];
  }
  V center(int x,int y,int z) const {return bounds.low+.1*V(x+.5,y+.5,z+.5);}

  void generate() {
    auto type=n.param<std::string>("map_type","forest");
    if(type=="auto" && n.hasParam("tracking_family")) {
      auto f=n.param<std::string>("tracking_family","");
      type=f=="wall_escape"?"walls":f=="undulation"?"perlin":f=="cover_turn"?"pillars":"forest";
    }
    double density=n.param("density",1.);
    int seed=n.param("seed",42);
    V start=readVec(n,"start_pos",V(0,0,2));
    if (!bounds.inside(start,.5) || !(density>=0 && density<=3) || !(range>0 && range<=20))
      throw std::invalid_argument("invalid start_pos, density or sensing_radius");
    auto put=[&](double x,double y,double z) {
      I i=((V(x,y,z)-bounds.low)*10).array().floor().cast<int>();
      if (inside(i.x(),i.y(),i.z())) voxels[index(i.x(),i.y(),i.z())]=1;
    };
    if (type=="forest" || type=="pillars") {
      map_generator::RandomMapGenerateCylinder(bounds.size,start,seed,density,type=="pillars",put);
    } else if (type=="perlin") {
      // mockamap perlin3D with a single sampling pass and quantile selection.
      PerlinNoise noise(seed);
      std::vector<float> values(voxels.size());
      for (int z=0;z<dim.z();++z)
        for (int y=0;y<dim.y();++y)
          for (int x=0;x<dim.x();++x)
            values[index(x,y,z)]=noise.noise(.037*x,.037*y,.026*z);
      auto sorted=values;
      size_t cutoff=(sorted.size()-1)*(1-.10*density);
      std::nth_element(sorted.begin(),sorted.begin()+cutoff,sorted.end());
      for (size_t i=0;i<values.size();++i) voxels[i]=values[i]>sorted[cutoff];
    } else if (type=="maze") {
      std::srand(seed);
      int pitch=std::max(16,int(28/std::max(.1,density)));
      Eigen::MatrixXi maze=Eigen::MatrixXi::Zero((dim.x()+pitch-1)/pitch,(dim.y()+pitch-1)/pitch);
      mocka::recursiveDivision(0,maze.rows()-1,0,maze.cols()-1,maze);
      for(int x=0;x<dim.x();++x) for(int y=0;y<dim.y();++y)
        if (maze(x/pitch,y/pitch) && density>0)
          for(int z=0;z<dim.z()-1;++z) voxels[index(x,y,z)]=1;
    } else if (type=="walls") {
      std::mt19937 gen(seed);
      std::uniform_real_distribution<double> opening(-.32*bounds.size.y(),.32*bounds.size.y());
      for(double x=bounds.low.x()+4; density>0 && x<bounds.high.x()-1;x+=6/density) {
        double gap=opening(gen);
        for(int y=0;y<dim.y();++y) {
          double py=center(0,y,0).y();
          if(std::abs(py-gap)<1.7 || std::abs(py)>bounds.high.y()-2) continue;
          for(int k=0;k<4;++k) for(int z=0;z<dim.z()-1;++z) put(x+k*.1,py,(z+.5)*.1);
        }
      }
    } else if(type!="open") throw std::invalid_argument("unknown map_type: "+type);
    for (int y=0;y<dim.y();++y) for (int x=0;x<dim.x();++x)
      if ((center(x,y,0)-start).head<2>().norm()<1.8)
        for (int z=0;z<dim.z();++z) voxels[index(x,y,z)]=0;
    // Reserve a corridor only for the selected tracking route.
    if(n.hasParam("tracking_family")) {
      Route route(n.param<std::string>("tracking_family","slalom"));
      for(const auto& p:route.samples) {
        if(!bounds.inside(p,.7)) throw std::invalid_argument("tracking route outside map");
        I u=((p-bounds.low)*10).cast<int>();
        for(int y=u.y()-15;y<=u.y()+15;++y) for(int x=u.x()-15;x<=u.x()+15;++x)
          if((center(x,y,0)-p).head<2>().squaredNorm()<1.5*1.5)
            for(int z=u.z()-11;z<=u.z()+11;++z)
              if(inside(x,y,z)) voxels[index(x,y,z)]=0;
      }
    }
    for (int z=0;z<dim.z();++z) for (int y=0;y<dim.y();++y) for (int x=0;x<dim.x();++x)
      if (occupied(x,y,z) && !(occupied(x-1,y,z) && occupied(x+1,y,z) &&
          occupied(x,y-1,z) && occupied(x,y+1,z) && occupied(x,y,z-1) && occupied(x,y,z+1)))
        surface.push_back(center(x,y,z));
    ROS_INFO("Generated %s seed=%d with %zu surface voxels",type.c_str(),seed,surface.size());
  }

  // Amanatides-Woo traversal. For a pinhole ray the parameter is optical
  // depth along body X, so only LiDAR rays are unit length.
  double cast(const V& origin, const V& d, double limit) const {
    limit=moving.intersect(origin,d,limit);
    int c[3],step[3];
    double next[3],delta[3];
    for(int i=0;i<3;++i) {
      double a=(origin[i]-bounds.low[i])*10;
      c[i]=int(std::floor(a)); step[i]=d[i]>0?1:-1;
      delta[i]=.1/std::max(1e-15,std::abs(d[i]));
      next[i]=std::abs(c[i]+(step[i]>0)-a)*delta[i];
      if (std::abs(d[i])<1e-15) next[i]=1e30;
    }
    double t=0;
    while (inside(c[0],c[1],c[2])) {
      if (voxels[index(c[0],c[1],c[2])]) return t;
      int k=(next[0]<next[1]?0:1);
      if (next[2]<next[k]) k=2;
      t=next[k];
      if (t>=limit) break;
      c[k]+=step[k]; next[k]+=delta[k];
    }
    return limit;
  }

  // Exact distance to the union of occupied voxel boxes and world limits,
  // minus the 25 cm spherical body. Also handle points inside solid objects.
  double clearance(const V& p) const {
    double room=std::min((p-bounds.low).minCoeff(),(bounds.high-p).minCoeff());
    if (room<=0) return room-.25;
    I i=((p-bounds.low)*10).cast<int>();
    if (occupied(i.x(),i.y(),i.z())) return -.25;
    double best=room*room;
    for(const V& q:surface) {
      V d=((p-q).cwiseAbs().array()-.05).max(0.);
      best=std::min(best,d.squaredNorm());
    }
    return std::sqrt(best)-.25;
  }
  bool valid(hl_common::CheckGoal::Request& req,hl_common::CheckGoal::Response& res) {
    res.clear=vec(req.point).allFinite() && std::min(clearance(vec(req.point)),moving.clearance(vec(req.point)))>.16;
    return true;
  }
  void onOdom(const nav_msgs::Odometry::ConstPtr& msg) {
    position=vec(msg->pose.pose.position);
    auto q=msg->pose.pose.orientation;
    orientation=Q(q.w,q.x,q.y,q.z).normalized();
    stamp=msg->header.stamp;
  }
  void render(const ros::TimerEvent&) {
    if(stamp.isZero()) return;
    double traffic=started ? moving.advance(previous,position) : moving.clearance(position);
    previous=position; started=true;
    moving.update(stamp);
    std_msgs::Float32 m;
    double terrain=clearance(position);
    m.data=std::min(terrain,traffic); margin.publish(m);
    if (m.data<=0) ROS_ERROR_THROTTLE(.25,"COLLISION: static %.3f m, moving %.3f m",terrain,traffic);
    const Eigen::Matrix3d R=orientation.toRotationMatrix();
    std::vector<float> pixels(160*90);
    std::vector<V> returns(beams.size(),V::Zero());
    std::vector<uint8_t> hits(beams.size(),0);
    #pragma omp parallel for num_threads(4) schedule(static,128)
    for (int i=0;i<int(pixels.size()+beams.size());++i) {
      if (i<int(pixels.size())) {
        V ray=R*V(1.,(80-i%160)/80.,(45-i/160)/80.);
        pixels[i]=cast(position,ray,20.);
      } else {
        int j=i-pixels.size();
        const V& ray=beams[j];
        double t=cast(position,ray,range);
        if(t<range) { returns[j]=position+ray*t; hits[j]=1; }
      }
    }
    std::vector<V> points;
    points.reserve(returns.size());
    for(size_t i=0;i<hits.size();++i) if(hits[i]) points.push_back(returns[i]);
    lidar.publish(cloud(points,stamp));
    sensor_msgs::Image image;
    image.header.frame_id="base"; image.header.stamp=stamp;
    image.width=160; image.height=90; image.encoding="32FC1";
    image.step=160*sizeof(float); image.data.resize(image.step*image.height);
    std::memcpy(image.data.data(),pixels.data(),image.data.size());
    depth.publish(image);
  }

public:
  World() {
    generate();
    // World-level LiDAR, 180 bearings x 29 elevations in scan order.
    for(int h=0;h<360;h+=2) for(int line=-14;line<=14;++line) {
      double a=h*M_PI/180., e=line*2.5*M_PI/180.;
      V ray(cos(e)*cos(a),cos(e)*sin(a),sin(e));
      for(int i=0;i<3;++i) if(std::abs(ray[i])<1e-14) ray[i]=0;
      beams.push_back(ray);
    }
    ego=n.advertise<Cloud>("/map_generator/global_cloud",1,true);
    global=n.advertise<Cloud>("/hl_sim/global_map",1,true);
    auto map=cloud(surface,ros::Time::now());
    ego.publish(map); global.publish(map);
    lidar=n.advertise<Cloud>("/hl_sim/lidar_cloud",1);
    depth=n.advertise<sensor_msgs::Image>("/hl_sim/depth_image",1);
    margin=n.advertise<std_msgs::Float32>("/hl_sim/min_clearance",10);
    check=n.advertiseService("/hl_sim/check_goal",&World::valid,this);
    odom=n.subscribe("/odom_world",1,&World::onOdom,this,ros::TransportHints().tcpNoDelay());
    timer=n.createTimer(ros::Duration(.02),&World::render,this);
  }
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_sim_world");
  try { World world; ros::spin(); }
  catch(const std::exception& e) {ROS_FATAL("%s",e.what()); return 1;}
}
