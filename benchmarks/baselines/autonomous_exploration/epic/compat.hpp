#pragma once
#include "epic_shim.hpp"
#include <numeric>
#include <set>
#include <unordered_set>
#include <unordered_map>
#include <queue>
#include <mutex>
#include <thread>
namespace nav_msgs{using OdometryConstPtr=void*;}
namespace traj_utils{struct PolyTraj{};}
struct Visualizer{
  template<class... A>void init(A&&...){}
  template<class... A>void visualize(A&&...){}
  template<class... A>void visualizePolytope(A&&...){}
  template<class... A>void visualizeRoute(A&&...){}
};
struct GraphVisualizer{
  using Ptr=std::shared_ptr<GraphVisualizer>;
  void init(ros::NodeHandle&){}
};
namespace pcl {
inline float squaredEuclideanDistance(const PointXYZ&a,const PointXYZ&b){return (a.getVector3fMap()-b.getVector3fMap()).squaredNorm();}
inline float euclideanDistance(const PointXYZ&a,const PointXYZ&b){return std::sqrt(squaredEuclideanDistance(a,b));}
template<class T>struct KdTreeFLANN {
  typename PointCloud<T>::ConstPtr input;
  std::vector<int> order;
  void build(int l,int r,int ax){
    if(l>=r)return;
    int m=(l+r)/2;
    std::nth_element(order.begin()+l,order.begin()+m,order.begin()+r,[&](int i,int j){
      auto a=(*input)[i].getVector3fMap()[ax],b=(*input)[j].getVector3fMap()[ax];
      return a==b?i<j:a<b;
    });
    build(l,m,(ax+1)%3);build(m+1,r,(ax+1)%3);
  }
  void setInputCloud(typename PointCloud<T>::ConstPtr p){
    input=p;order.resize(input->size());std::iota(order.begin(),order.end(),0);build(0,order.size(),0);
  }
  int radiusSearch(int i,double r,std::vector<int>& ids,std::vector<float>& dist)const{
    return radiusSearch((*input)[i],r,ids,dist);
  }
  int radiusSearch(const T& x,double r,std::vector<int>& ids,std::vector<float>& dist)const{
    std::vector<std::pair<float,int>> pairs;
    auto walk=[&](auto&& self,int l,int h,int a)->void{
      if(l>=h)return;
      int m=(l+h)/2,i=order[m];
      Eigen::Vector3f v=x.getVector3fMap()-(*input)[i].getVector3fMap();
      float d=v.squaredNorm();
      if(d<=r*r)pairs.emplace_back(d,i);
      if(v[a]<=r)self(self,l,m,(a+1)%3);
      if(v[a]>=-r)self(self,m+1,h,(a+1)%3);
    };
    walk(walk,0,order.size(),0);std::sort(pairs.begin(),pairs.end());
    ids.clear();dist.clear();
    for(auto [d,i]:pairs){ids.push_back(i);dist.push_back(d);}
    return ids.size();
  }
};
namespace octree{
template<class T>struct OctreePointCloudSearch:KdTreeFLANN<T>{
  explicit OctreePointCloudSearch(float){}
  void setResolution(float){}
  void addPointsFromInputCloud(){}
  void boxSearch(Eigen::Vector3f lo,Eigen::Vector3f hi,std::vector<int>& ids)const{
    ids.clear();
    for(size_t i=0;i<this->input->size();i++){
      auto v=(*this->input)[i].getVector3fMap();
      if((v.array()>=lo.array()).all()&&(v.array()<=hi.array()).all())ids.push_back(i);
    }
  }
};
}
}
