#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace dynamic_oa {
class LiDARPolicy final : public IDynamicLiDARPolicy {
  using V = Eigen::Vector2d;
  using Obs = DynamicLiDARObservation;
  struct Target {
    V p, v;
    int missed = 0;
    V lo,hi;
    double straight;
  };
  std::vector<Target> tracks;
  double yaw = 0., braking = 0.;

  // XY grid centered between launch and destination. Distances in metres.
  static constexpr int N = 512;
  static constexpr double R = .16;
  struct Cell {
    float gap = 1.5f, g = 0;
    int seen = -1000, traffic = -1000, search = 0, parent = -1;
  };
  V origin;
  std::vector<Cell> map;
  std::vector<V> route, trail;
  int cell(V p) const {
    p = (p-origin)/R;
    return std::clamp(int(p.x()+.5),10,N-11) + N*std::clamp(int(p.y()+.5),10,N-11);
  }
  V point(int n) const { return origin + R*V(n%N,n/N); }
  double distance(V p) const {
    p = (p-origin)/R;
    int x=std::clamp(int(p.x()),1,N-2), y=std::clamp(int(p.y()),1,N-2);
    const Cell *s = &map[x+y*N];
    double a=std::clamp(p.x()-x,0.,1.), b=std::clamp(p.y()-y,0.,1.);
    return (s[0].gap*(1-a)+s[1].gap*a)*(1-b) + (s[N].gap*(1-a)+s[N+1].gap*a)*b;
  }
  // Two recent observations of a cell are required to retain a surface.
  void mark(V h,int step) {
    int n=cell(h);
    auto &c=map[n];
    if(c.seen==step || c.gap<.055) return;
    if(step-c.seen>4) {c.seen=step;return;}
    c.seen=step;
    V d=point(n)-h;
    for(int j=-8;j<=8;++j) for(int i=-8;i<=8;++i) {
      auto &a=map[n+i+j*N];
      double x=d.x()+R*i,y=d.y()+R*j,l=x*x+y*y;
      if(l<a.gap*a.gap) a.gap=std::sqrt(l);
    }
  }

  // Keep the nearest return intersecting the flight slab at each bearing.
  void observe(const Obs &o,V p) {
    V h[180];
    bool hit[180]={};
    for(unsigned i=0;i<o.scan_hit_count;++i) {
      auto &x=o.scan_hits[i];
      if(std::abs(x.z()-o.pos.z())>.55) continue;
      V d=x.head<2>()-p;
      int j=(180+int(std::lround(std::atan2(d.y(),d.x())*90/M_PI)))%180;
      if(!hit[j] || d.squaredNorm()<(h[j]-p).squaredNorm()) {
        h[j]=x.head<2>();hit[j]=true;
      }
    }
    // A first-hit arc has a known center on the far side of its chord.
    std::vector<Target> found;
    for(int i=0;i<180;++i) {
      int j=(i+1)%180,k=(i+2)%180;
      if(!hit[i]||!hit[j]||!hit[k]) continue;
      V d=h[k]-h[i];
      double q=d.squaredNorm();
      if(q<1e-10||q>=.64) continue;
      V c=h[i]+.5*d+V(d.y(),-d.x())*std::sqrt(.16/q-.25);
      if(std::abs((c-h[j]).squaredNorm()-.16)>1e-6) continue;
      bool duplicate=false;
      for(auto &t:found) if((c-t.p).squaredNorm()<1e-6) duplicate=true;
      if(duplicate) continue;
      V v=V::Zero();
      double best=.1;
      Target *match=nullptr;
      for(auto &t:tracks) {
        double error=(t.p-c).norm();
        if(t.missed>=0&&error<best) {best=error;match=&t;}
      }
      // Keep both extremes of the observed patrol. On the return leg the
      // cylinder must revisit the far extreme before it can turn again.
      V lo=c,hi=c;
      if(match) {
        v=match->missed?match->v:50*(c-match->p);
        match->missed=-1;
        lo=match->lo;hi=match->hi;
        if((c-hi).squaredNorm()>(lo-hi).squaredNorm())lo=c;
        if((c-lo).squaredNorm()>(lo-hi).squaredNorm())hi=c;
      }
      double straight=std::max(0.,std::max((lo-c).dot(v),(hi-c).dot(v))/(v.squaredNorm()+1e-6)-.025);
      found.push_back({c,v,0,lo,hi,straight});
    }
    for(auto t:tracks) if(t.missed>=0&&++t.missed<14) {
      t.p+=.02*t.v; t.straight=0;
      found.push_back(t);
    }
    tracks.swap(found);
    for(int i=0;i<180;i++) if(hit[i]) {
      bool moving=false;
      for(auto &t:tracks) if((h[i]-t.p).squaredNorm()<.19) {moving=true;break;}
      if(!moving) mark(h[i],o.step);
    }
    for(auto &t:tracks) {
      int n=cell(t.p);
      for(int j=-9;j<=9;j++)for(int i=-9;i<=9;i++)
        if(i*i+j*j<=std::min(81.,30.*braking))map[n+i+j*N].traffic=o.step;
    }
  }

  // Weighted A* on the observed terrain, with finite memory of traffic lanes.
  void plan(V p,V goal,int step) {
    int source=cell(p), dest=cell(goal), tag=step+1;
    struct Node {
      double f,g;
      int n;
      bool operator<(const Node &b)const{return f>b.f;}
    };
    std::priority_queue<Node> heap;
    auto estimate=[&](int n){
      V d=(point(n)-goal).cwiseAbs();
      return (d.maxCoeff()+.414*d.minCoeff())/R;
    };
    map[source].g=0;map[source].search=tag;
    heap.push({estimate(source),0,source});
    int stop=source;
    double best=1e12;
    for(int it=0;it<10000&&!heap.empty();++it) {
      auto a=heap.top();heap.pop();
      int n=a.n;
      if(a.g>map[n].g+.0001||map[n].search==-tag)continue;
      map[n].search=-tag;
      double d=estimate(n);
      if(d+.18*a.g<best){best=d+.18*a.g;stop=n;}
      if(n==dest){stop=n;break;}
      if(n%N<2||n%N>=N-2||n/N<2||n/N>=N-2)continue;
      for(int j=-1;j<=1;++j)for(int i=-1;i<=1;++i) {
        int m=n+i+j*N;
        auto &c=map[m];
        if(c.search==-tag||c.gap<.37)continue;
        double risk=3.8*std::max(0.,1.-c.gap)+1.18*braking*std::max(0.,1.-(step-c.traffic)/(120.*braking));
        double g=a.g+(i&&j?1.414:1.)*(1+risk);
        if(c.search==tag && c.g<=g)continue;
        c.search=tag;c.parent=n;c.g=g;
        heap.push({g+1.16*estimate(m),g,m});
      }
    }
    route.clear();
    for(int n=stop;n!=source;n=map[n].parent)route.push_back(point(n));
    std::reverse(route.begin(),route.end());
  }

  static double penalty(double x){
    return std::max(0.,.84-x)+8*std::max(0.,.5-x)+45*std::max(0.,.35-x);
  }
public:
  std::string name()const override{return "dyn_lidar";}
  void reset(const Obs &o) override {
    V d=(o.quat*Eigen::Vector3d::UnitX()).head<2>();
    yaw=std::atan2(d.y(),d.x());
    braking=o.v_max*o.v_max/(2*o.a_max);
    tracks.clear();trail.clear();route.clear();
    origin=.5*(o.pos+o.goal).head<2>()-V::Constant(N*.5*R);
    map.assign(N*N,Cell());
  }

  ControlSetpoint compute(const Obs &o) override {
    V p=o.pos.head<2>(),v=o.vel.head<2>(),goal=o.goal.head<2>(),g=goal-p;
    observe(o,p);
    if(o.step%8==0)plan(p,goal,o.step);
    if(o.step%15==0)trail.push_back(p);
    V aim=g;
    for(auto x:route) {
      aim=x-p;
      if(aim.norm()>4.8)break;
    }
    if(aim.norm()<1.)aim=g;
    double az=std::clamp(4*(o.goal.z()-o.pos.z())-3*o.vel.z(),-2.,2.);
    double A=.91*o.a_max,S=std::min(5.6,o.v_max);
    double best=-1e9;
    V cmd=V::Zero();
    // Acceleration-limited transition to a candidate velocity, with attitude lag.
    const double heading=std::atan2(aim.y(),aim.x());
    for(int j=0;j<=192;++j) {
      double b=heading+j*M_PI/24;
      V u=S*(1-j/48*.25)*V(std::cos(b),std::sin(b));
      V a=u-v;
      double t=std::max(a.norm()/A,.22);
      a/=t;
      double risk=0,sum=0;
      V z=V::Zero();
      for(int k=1;k<=14;k++) {
        double s=k*.08,dt=s-.063,w=std::min(dt,t);
        z=s*v+a*w*(dt-w*.5);
        double gap=distance(p+z)-.09;
        for(auto &x:tracks) {
          V d=p+z-x.p;
          double h=d.dot(x.v)/(x.v.squaredNorm()+1e-8);
          // Closest plausible point after an unknown reversal, plus nominal forecast.
          double r=(d-std::clamp(h,2*std::min(s,x.straight)-s,s)*x.v).norm()+.25*s;
          gap=std::min(gap,std::min(r,(d-s*x.v).norm())-.66);
        }
        double cost=penalty(gap)/(.3+s);
        risk=std::max(cost,risk);sum+=cost;
      }
      // Reserve space to stop on terrain after a short commitment.
      V end=v+a*std::min(.63,t);
      double brake=end.norm()/A;
      V stop=p+.7*v+a*std::min(.63,t)*(.63-.5*std::min(.63,t))+.5*brake*end;
      risk=std::max(risk,.72*penalty(distance(stop)-.09));
      double score=-.22*((g+.85*g.normalized())-z).norm()
                   -.78*(aim+.85*aim.normalized()-z).norm()
                   -1.8*risk-.075*sum-.06*(a-o.acc.head<2>()).norm();
      for(V x:trail)score-=(.26+.12*braking)*std::min(1.,g.norm()/2)/(1+(p+z-x).squaredNorm());
      for(auto &x:tracks)score-=1.5/(1+(p+.68*z-x.p).squaredNorm());
      if(score>best){best=score;cmd=a;}
    }
    Eigen::Vector3d ref=o.vel, acc(cmd.x(),cmd.y(),az);
    if(ref.norm()>o.v_max)ref*=o.v_max/ref.norm();
    if(acc.norm()>o.a_max)acc*=o.a_max/acc.norm();
    return {o.pos,ref,acc,yaw};
  }
};
} // namespace dynamic_oa
