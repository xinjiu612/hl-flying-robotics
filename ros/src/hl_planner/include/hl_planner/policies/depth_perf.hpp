#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace yopo_native {
class HLPolicy final : public IDepthPolicy {
  using V = Eigen::Vector3d;
  static constexpr int W=128, H=W*W, N=H*32;
  static constexpr int stride=256, plane=stride*stride;
  // Half-metre route lattice, with independent free-ray evidence.
  // Positive stamps are open and negative stamps are closed in this search.
  struct Node {
    float g;
    int parent, stamp;
    unsigned char seen;
  };
  struct Entry {
    int cell;
    float f;
    bool operator<(const Entry &b) const { return f>b.f; }
  };
  struct Offset { int delta; unsigned char d; };
  std::vector<Node> nodes;
  std::vector<unsigned char> clearance, columns;
  std::vector<Entry> open;
  std::vector<Offset> kernel;
  std::vector<V> route;
  int token, nextPlan;
  double yaw, spin;
  int survey, cooldown;
  V lookout;
  bool planar;
  V acc;

  static int cell(const V &p) {
    return int(64.5+2*p.x())+W*int(64.5+2*p.y())+H*int(.5+2*p.z());
  }
  static V point(int i) {
    return V((i%W-64)*.5,(i/W%W-64)*.5,i/H*.5);
  }
  // The quarter-metre grid stores truncated squared distances to hit cells.
  static int index(const V &p) {
    return int(128.5+4*p.x())+stride*int(128.5+4*p.y())+plane*int(4.5+4*p.z());
  }
  static int index(int i) {
    return 2*(i%W + stride*(i/W%W) + plane*(2+i/H));
  }
  int gap(const V &p) const {
    if (p.z()<.48 || p.z()>14.52 || std::abs(p.x())>29.52 || std::abs(p.y())>29.52) return 0;
    return clearance[index(p)];
  }
  void sense(const DepthObservation &o) {
    if (!o.depth_updated) return;
    // Count returns on common vertical planes. Only broad measured walls
    // justify considering large vertical excursions into a new room.
    int facing[2][602]={};
    Eigen::Matrix3d R=o.quat.toRotationMatrix();
    for (int y=o.step%4; y<90; y+=4) {
      V row=R.col(0)+(45-y)*.0125*R.col(2);
      for (int x=(o.step/4+y)%4; x<160; x+=4) {
        double depth=o.depth_data[160*y+x];
        V ray=row+(80-x)*.0125*R.col(1);
        V hit=o.pos+depth*ray;
        if (depth<19.99 && hit.z()>.08 && hit.z()<14.92 &&
            std::abs(hit.x())<30 && std::abs(hit.y())<30) {
          for(int k=0;k<2;++k)
            if(++facing[k][int(300.5+10*hit[k])]>190) planar=true;
          int i=index(hit);
          if (clearance[i]) {
            columns[cell(hit)%H]=1;
            for (auto k:kernel) {
              auto &d=clearance[i+k.delta];
              if (d>k.d) d=k.d;
            }
          }
        }
        if ((y/4+x/4+o.step)%4==0) {
          for(double t=.32; t<depth-.14 && t<14; t+=.39) {
            V q=o.pos+t*ray;
            if(q.z()<.1 || q.z()>14.9 || std::abs(q.x())>30 || std::abs(q.y())>30) break;
            nodes[cell(q)].seen=1;
          }
        }
      }
    }
    nodes[cell(o.pos)].seen=1;
  }
  void plan(const DepthObservation &o) {
    ++token;
    int start=cell(o.pos), end=cell(o.goal);
    // Preserve altitude between observed openings. The last approach
    // must resolve the full 3-D target, including its vertical component.
    bool cruise=planar && (o.goal-o.pos).head<2>().norm()>5;
    open.clear();
    open.push_back({start,0});
    nodes[start].g=0;
    nodes[start].stamp=token;
    int best=start;
    double bestDist=(o.goal-o.pos).norm();
    for (int count=0; !open.empty() && count<(survey && o.step>survey+200?125000:42000); ++count) {
      int i=open.front().cell;
      std::pop_heap(open.begin(),open.end());
      open.pop_back();
      if (nodes[i].stamp==-token) continue;
      nodes[i].stamp=-token;
      V u=point(i);
      double range=(u-o.goal).norm();
      if (range<bestDist) {bestDist=range; best=i;}
      if (i==end || (i%H==end%H && cruise)) {best=i; break;}
      for (int step : {1,-1,W,-W,W+1,W-1,1-W,-1-W,H,-H}) {
        int j=i+step;
        if (j<H || j>=30*H || j%W<6 || j%W>122 || (j/W%W)<6 || (j/W%W)>122) continue;
        Node &n=nodes[j];
        if (n.stamp==-token) continue;
        int d=clearance[index(j)];
        if (d<4 && j!=end) continue;
        bool vertical=std::abs(step)==H;
        if (!n.seen && columns[j%H] && (cruise?j%H!=end%H:j!=end)) continue;
        float length=vertical ? 1.6f : (std::abs(step)==1 || std::abs(step)==W ? 1.f : 1.415f);
        float cost=nodes[i].g+length*(1.f+(!n.seen?.26f:0.f)+(d<6?2.5f:d<9?.55f:d<13?.12f:0.f));
        if (n.stamp==token && cost>=n.g) continue;
        n.stamp=token;
        n.g=cost;
        n.parent=i;
        V delta=point(j)-point(end);
        float h=2.85*(delta.head<2>().norm()+(cruise?.05:1.35)*std::abs(delta.z()));
        open.push_back({j,cost+h});
        std::push_heap(open.begin(),open.end());
      }
    }
    V toward=(o.goal-o.pos).normalized();
    bool detour=best%H!=end%H || nodes[best].g>3.1*(o.goal-o.pos).norm()+3;
    bool wall=false;
    for(double t=1; t<10 && t<(o.goal-o.pos).norm(); t+=.25) {
      int c=cell(o.pos+t*toward)%H;
      for(int axis:{1,W}) {
        int span=0;
        for(int k=-9;k<=9;k++) {
          int j=c+axis*k;
          if(j>0 && j<H && columns[j]) ++span;
        }
        if(span>=15) wall=true;
      }
    }
    if ((best%H!=end%H || (wall && detour && o.pos.z()<4)) && o.step>=cooldown && planar) {
      // Take a higher panorama from a roomy, previously observed position.
      lookout=o.pos;
      double quality=0;
      for(int dx=-10;dx<=10;++dx) for(int dy=-10;dy<=10;++dy) {
        V q=o.pos+V(.5*dx,.5*dy,0);
        if(gap(q)<9 || !nodes[cell(q)].seen) continue;
        bool reach=true;
        for(int t=1;t<=24;t++) if(gap(o.pos+(q-o.pos)*(t/24.))<std::min(4,gap(o.pos))) reach=false;
        if(!reach) continue;
        double span=0;
        for(int x=-4;x<=4;x++) for(int y=-4;y<=4;y++) span+=gap(q+V(.65*x,.65*y,0));
        double score=span-20*(q-o.pos).norm()-6*(q-o.goal).norm();
        if(score>quality) {lookout=q; quality=score;}
      }
      lookout.z()=o.pos.z()<6?9.7:5.;
      survey=o.step+220;
      cooldown=survey+540;
    }
    route.clear();
    for(int i=best;i!=start && route.size()<300;i=nodes[i].parent)
      route.push_back(i==end?o.goal:point(i));
    std::reverse(route.begin(),route.end());
    nextPlan=o.step+22;
  }
  static V limit(const V &v,double max) {
    double speed=v.norm();
    return speed>max?v*(max/speed):v;
  }
public:
  std::string name() const override { return "hl_depth"; }
  void reset(const DepthObservation &o) override {
    nodes.assign(N,{});
    lookout.setZero();
    // A pop generates at most ten entries. Avoid vector growth transients.
    open.reserve(1250001);
    columns.assign(H,0);
    clearance.assign(72*plane,17);
    kernel.clear();
    for(int z=-4;z<=4;z++) for(int y=-4;y<=4;y++) for(int x=-4;x<=4;x++) {
      int d=x*x+y*y+z*z;
      if (d<=16) kernel.push_back({x+y*stride+z*plane,(unsigned char)d});
    }
    yaw=std::atan2(o.goal.y()-o.pos.y(),o.goal.x()-o.pos.x());
    token=nextPlan=survey=cooldown=0;
    spin=0;
    planar=false;
    acc.setZero();
    route.clear();
    open.clear();
  }
  ControlSetpoint compute(const DepthObservation &o) override {
    sense(o);
    if(o.step>=nextPlan && o.step>=survey) plan(o);
    // Project the current velocity through a short tracking delay. Among
    // visible shortcuts, prefer wider ones and brake at the end of known space.
    V base=o.pos+.24*o.vel+.01*acc;
    V target=base;
    double best=0, free=0;
    double vmax=o.v_max, a=o.a_max;
    for (int j=0;o.step>=survey && j<int(route.size()) && j<22;j++) {
      V offset=route[j]-base;
      double len=offset.norm();
      if(len<.12) continue;
      int worst=17, count=int(len*7)+1;
      double known=len;
      for(int i=1;i<=count;i++) {
        V p=base+offset*(double(i)/count);
        worst=std::min(worst,gap(p));
        if (worst<4 && worst<gap(base)) break;
        if((worst==0 || !nodes[cell(p)].seen) && known==len) known=len*i/count;
      }
      if(worst<4 && worst<gap(base)) continue;
      double score=(j+1.)*(worst<6?.14:worst<9?.55:1.);
      if(score>best) {
        target=route[j];
        best=score;
        free=known;
      }
    }
    bool scanning=o.step<survey;
    if(scanning) {
      target=lookout;
      free=4;
      for(int t=1;t<=24;t++)
        if(gap(base+(lookout-base)*(t/24.))<4) {target=base+(lookout-base)*((t-1)/24.);break;}
    }
    V diff=target-base;
    double dist=diff.norm();
    if(scanning && dist<.25 && o.vel.norm()<.2 && (lookout-base).norm()>1) survey=o.step;
    if(dist<.35 && !route.empty()) nextPlan=std::min(o.step+5,nextPlan);
    V aim=diff;
    if(aim.head<2>().norm()<.3 && !route.empty()) aim=route[std::min(5,int(route.size())-1)]-o.pos;
    double error=std::remainder(std::atan2(aim.y(),aim.x())-yaw,2*M_PI);
    if(aim.head<2>().norm()<.1) error=0;
    if(scanning) {
      V g=o.goal-o.pos;
      error=std::remainder(std::atan2(g.y(),g.x())-yaw,2*M_PI);
    }
    spin+=std::clamp((scanning && survey-o.step<140?2.2:std::clamp(error*4.,-1.8,1.8))-spin,-.14,.14);
    yaw+=spin*.02;
    double speed=std::min(vmax*.94,std::sqrt(1.08*a*std::min(free,dist)));
    if (!scanning && std::abs(error)>.7) speed=std::min(speed,.55);
    V velocity=limit(diff*2.6,speed);
    // Near a jamb, brake the closing velocity even during a yaw survey.
    V probe=o.pos+.35*o.vel;
    if(gap(probe)<4 || gap(o.pos)<4) {
      V away=V::Zero();
      for(int x=-2;x<=2;x++) for(int y=-2;y<=2;y++) for(int z=-2;z<=2;z++) {
        V offset=.25*V(x,y,z);
        if(gap(probe+offset)==0) away-=offset;
      }
      if(away.norm()>0) {
        away.normalize();
        velocity+=std::max(0.,.56-velocity.dot(away))*away;
        velocity=limit(velocity,1.3);
      }
    }
    V desired=limit((velocity-o.vel)*3.6,a*.73);
    acc+=.25*(desired-acc);
    return {o.pos,o.vel,acc,yaw,spin};
  }
};
}

