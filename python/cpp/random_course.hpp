#pragma once
// Procedural courses follow the benchmark sampling and validation rules.
// Keep the draw in double precision until it passes validation, then use
// the same float course loader, observer and physics as the benchmark.
#include "json.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>

namespace courses {
constexpr double pi = 3.14159265358979323846, tau = 2*pi;
enum Family { Oval, Slalom, Hairpin, Eight, Stack, Polygon };
constexpr const char* names[] = {"oval_sweep","slalom_loop","hairpin_circuit",
                                 "figure8_3d","split_s_stack","random_polygon_3d"};

// Python random.Random with a single unsigned 32-bit seed. MT19937's
// init_by_array differs from std::mt19937(seed), as does randrange.
class Random {
  uint32_t mt[624];
  int index = 624;
  uint32_t next() {
    if (index == 624) {
      for (int i=0; i<624; ++i) {
        uint32_t y = (mt[i]&0x80000000u) | (mt[(i+1)%624]&0x7fffffffu);
        mt[i] = mt[(i+397)%624] ^ (y>>1) ^ ((y&1) ? 0x9908b0dfu : 0);
      }
      index = 0;
    }
    uint32_t x = mt[index++];
    x ^= x>>11;
    x ^= (x<<7)&0x9d2c5680u;
    x ^= (x<<15)&0xefc60000u;
    return x ^ (x>>18);
  }
public:
  explicit Random(uint32_t seed) {
    mt[0] = 19650218u;
    for (int i=1; i<624; ++i) mt[i] = 1812433253u*(mt[i-1]^(mt[i-1]>>30))+i;
    int i=1;
    for (int k=0; k<1247; ++k) {
      auto x = mt[i-1]^(mt[i-1]>>30);
      mt[i] = k<624 ? (mt[i]^(x*1664525u))+seed : (mt[i]^(x*1566083941u))-i;
      if (++i==624) { mt[0]=mt[623]; i=1; }
    }
    mt[0] = 0x80000000u;
  }
  int below(int n) {
    int bits=0;
    for (int i=n; i; i>>=1) ++bits;
    int x;
    do { x=next()>>(32-bits); } while (x>=n);
    return x;
  }
  double operator()(double a,double b) {
    uint32_t hi=next()>>5, lo=next()>>6;
    return a+(b-a)*((hi*67108864.+lo)/9007199254740992.);
  }
};
using Point = Eigen::Vector3d;
inline double angle(const Point& a,const Point& b) { return std::atan2(b.y()-a.y(),b.x()-a.x()); }
inline double wrap(double a) { return std::atan2(std::sin(a),std::cos(a)); }
inline double cross(const Point& a,const Point& b) { return a.x()*b.y()-a.y()*b.x(); }

struct Gate {
  Point p;
  double yaw,c,s;
  Point along(double d) const { return p+Point(d*c,d*s,0); }
  Point local(const Point& v) const {
    Point d=v-p;
    return {c*d.x()+s*d.y(),c*d.y()-s*d.x(),d.z()};
  }
  // Segment vs oriented solid frame hull, padded by 38 cm on every side.
  bool blocked(const Point& a,const Point& b) const {
    Point x=local(a), d=local(b)-x;
    double lo=0, hi=1;
    for (int i=0; i<3; ++i) {
      double r=(i ? 1.35 : .25)+.38;
      if (std::abs(d[i])<1e-10) {
        if (std::abs(x[i])>r) return false;
      } else {
        double t=(-r-x[i])/d[i], u=(r-x[i])/d[i];
        lo=std::max(lo,std::min(t,u));
        hi=std::min(hi,std::max(t,u));
        if (lo>hi) return false;
      }
    }
    return true;
  }
};

struct Layout {
  Family family;
  int n;
  std::array<Gate,14> gates;
  Point start,velocity;
  double yaw,rotation;

  void lemniscate(Random& r) {
    // Uniform arc-length samples on a sheared Gerono curve.
    double aspect=r(.44,.7), shear=r(-.16,.16);
    auto point=[&](double t) {
      double x=std::sin(t);
      return Point(x,aspect*std::sin(2*t)+shear*x,0);
    };
    std::array<double,513> length{};
    Point prev=point(0);
    for (int i=1; i<=512; ++i) {
      Point p=point(tau*i/512);
      length[i]=length[i-1]+(p-prev).norm();
      prev=p;
    }
    double phase=r(.18,.82);
    std::array<double,14> ts;
    for (int i=0; i<n; ++i) {
      double d=length.back()*(i+phase+r(-.06,.06))/n;
      int k=int(std::upper_bound(length.begin(),length.end(),d)-length.begin())-1;
      ts[i]=tau*(k+(d-length[k])/(length[k+1]-length[k]))/512;
      gates[i].p=point(ts[i]);
    }
    for (int i=0; i<n; ++i) gates[i].p.z()=-3.9+2.35*std::cos(ts[i])+r(-.18,.18);
  }

  void rails(Random& r) {
    int tips=family==Slalom ? 0 : (n%2 ? 1 : 2), count=(n-tips)/2;
    double width=r(1.05,1.42), amp=family==Slalom ? r(.28,.43) : r(.01,.05);
    auto side=[&](int k,int sign,int first) {
      for (int j=0; j<k; ++j) {
        auto& p=gates[first-sign*j].p;
        p.x()=double((count-1)*j)/(k-1)+r(-.06,.06);
        p.y()=sign*width/2+(j%2 ? -amp : amp)+r(-.06,.06);
      }
    };
    side(count,-1,0);
    if (tips) {
      gates[count].p.x()=count-1+r(1.1,1.55);
      gates[count].p.y()=r(-.09,.09);
    }
    side(n-count-tips,1,n-1-(tips==2));
    if (tips==2) {
      gates[n-1].p.x()=-r(1.1,1.55);
      gates[n-1].p.y()=r(-.1,.1);
    }
  }

  void shape(Random& r,int variant) {
    for (int i=0; i<n; ++i) gates[i].p.z()=r(-6.5,-1.3);
    if (family==Eight) return lemniscate(r);
    if (family==Hairpin || family==Slalom) return rails(r);
    int m=n-(family==Stack);
    double aspect=r(.71,1.23), phase=r(0,tau);
    for (int i=0; i<m; ++i) {
      auto& p=gates[i+(family==Stack && i>0)].p;
      double jitter=family==Polygon ? .23 : .04;
      double t=tau*(i+r(-jitter,jitter))/m;
      double radius=family==Polygon ? r(.58,1.35) :
        1+(m>=13 ? .022 : .055)*std::sin(3*t+phase)+r(-.005,.005);
      if (family==Stack && i==0) radius+=r(.24,.45)*tau/m;
      p.x()=radius*std::cos(t);
      p.y()=aspect*radius*std::sin(t);
      if (family==Oval) p.z()=-3.9+1.92*std::sin(2*t+phase)+.55*std::sin(t);
    }
    if (family==Stack) {
      gates[1].p=gates[0].p;
      gates[0].p.z()=r(-6.5,-5.65);
      gates[1].p.z()=r(-2.2,-1.35);
      if (variant%2) std::swap(gates[0].p.z(),gates[1].p.z());
    }
  }

  bool candidate(Random& r,int variant) {
    shape(r,variant);
    double lower=0, upper=std::numeric_limits<double>::infinity();
    for (int i=0; i<n; ++i) {
      if (family==Stack && i==1) continue;
      Point d=gates[(i+n-1)%n].p-gates[i].p;
      double xy=d.head<2>().norm(), zz=d.z()*d.z();
      if (xy==0) return false;
      lower=std::max(lower,std::sqrt(81-zz)/xy);
      upper=std::min(upper,std::sqrt(576-zz)/xy);
      if (upper<=lower) return false;
    }
    double scale=r(lower,upper);
    rotation=r(-pi,pi);
    double c=std::cos(rotation), s=std::sin(rotation), x0=r(-90,90), y0=r(-90,90);
    for (int i=0; i<n; ++i) {
      auto& p=gates[i].p;
      double x=p.x(), y=p.y();
      p.x()=x0+scale*(c*x-s*y);
      p.y()=y0+scale*(s*x+c*y);
    }
    if (family==Stack && variant>=2) {
      gates[1].p.x()+=r(.15,.39)*c;
      gates[1].p.y()+=r(.15,.39)*s;
    }
    for (int i=0; i<n; ++i) {
      auto& g=gates[i];
      double a=angle(gates[(i+n-1)%n].p,g.p), b=angle(g.p,gates[(i+1)%n].p);
      bool pair=family==Stack && i<2;
      if (pair) {
        a=angle(gates[n-1].p,gates[0].p);
        b=angle(gates[1].p,gates[2].p)+pi;
      }
      g.yaw=wrap(a+.5*wrap(b-a)+(pair ? i*pi : 0)+r(-.095,.095));
      g.c=std::cos(g.yaw);
      g.s=std::sin(g.yaw);
    }
    int first=family==Stack ? 2 : 0;
    int index=first+r.below(n-first);
    std::rotate(gates.begin(),gates.begin()+index,gates.begin()+n);
    const auto& g=gates[0];
    start=g.along(-r(5.8,9.3));
    double lateral=r(-.22,.22);
    start.x()-=lateral*g.s;
    start.y()+=lateral*g.c;
    start.z()=std::min(-1.1,start.z()+r(-.8,.8));
    for (int i=0; i<3; ++i) velocity[i]=r(-.15,.15);
    yaw=angle(start,g.p);
    return valid();
  }

  bool valid() const {
    int pairs=0, crossings=0, changes=0, turns=0;
    bool straight=false;
    std::array<double,14> bend;
    for (int i=0; i<n; ++i) {
      const auto& g=gates[i];
      const auto& h=gates[(i+1)%n];
      if (!g.p.allFinite() || !std::isfinite(g.yaw) || g.p.z() < -6.5 || g.p.z() > -1.3) return false;
      Point u=h.p-g.p;
      double heading=angle(g.p,h.p);
      bool stacked=family==Stack && u.head<2>().norm()<.65;
      if (stacked) {
        if (std::abs(u.z())<3.15 || std::abs(u.z())>5.2 || std::abs(wrap(g.yaw-h.yaw))<=165*pi/180) return false;
        ++pairs;
      } else if (u.norm()<9 || u.norm()>24 || std::abs(wrap(g.yaw-heading))>=84*pi/180 ||
                 std::abs(wrap(h.yaw-heading))>=84*pi/180) return false;
      bend[i]=wrap(heading-angle(gates[(i+n-1)%n].p,g.p))*180/pi;
      double t=std::abs(bend[i]);
      if (family==Oval && (t<15 || t>70)) return false;
      if (family==Hairpin && t>160) return false;
      turns+=t>=110 && t<=160;
      straight|=t<15;
      Point exit=g.along(1.3), entry=h.along(-1.3);
      for (int k=0; k<n; ++k) {
        const auto& other=gates[k];
        Point w=other.p-g.p;
        if (k!=i && ((std::abs(w.z())<2.95 && w.head<2>().norm()<3.2) ||
                     other.blocked(g.along(-3),g.along(3)))) return false;
        bool endpoint=k==i || k==(i+1)%n;
        if (!endpoint && other.blocked(g.p,h.p)) return false;
        if ((!endpoint || !stacked) && other.blocked(exit,entry)) return false;
        if (family==Stack || k<i+2 || (i==0 && k==n-1)) continue;
        Point v=gates[(k+1)%n].p-other.p;
        double det=cross(u,v);
        if (std::abs(det)<=1e-9) continue;
        double a=cross(w,v)/det, b=cross(w,u)/det;
        if (a>0 && a<1 && b>0 && b<1) {
          if (family!=Eight || std::abs(g.p.z()+a*u.z()-other.p.z()-b*v.z())<2.5) return false;
          ++crossings;
        }
      }
    }
    if (pairs!=(family==Stack) || crossings!=(family==Eight)) return false;
    if (family==Hairpin && (!straight || turns<1 || turns>2)) return false;
    if (family==Slalom) {
      for (int i=0; i<n; ++i) {
        double a=bend[i], b=bend[(i+1)%n];
        changes+=a*b<0 && std::abs(a)>=40 && std::abs(a)<=95 && std::abs(b)>=40 && std::abs(b)<=95;
      }
      if (changes<3) return false;
    }
    Point p=gates[0].local(start);
    if (p.x() < -10 || p.x() > -5 || std::abs(p.y())>=.3 || std::abs(p.z())>1 ||
        start.z() < -7.5 || start.z() > -1) return false;
    for (int k=1; k<n; ++k) if (gates[k].blocked(start,gates[0].p)) return false;
    return true; // yaw points directly at gate 0 by construction.
  }
};

inline Json generate(const Json& request) {
  double value=request["seed"].num();
  if (!(value>=0 && value<=999999 && value==std::floor(value))) throw std::runtime_error("Invalid race seed");
  uint32_t seed=value;
  const auto name=request["family"].str();
  int id=name=="any" ? Random(seed).below(6) : std::find(names,names+6,name)-names;
  if (id==6) throw std::runtime_error("Unknown track family");
  Layout row;
  row.family=Family(id);
  // ROS course.py chooses the dev stratum from seed % 4. Keep the family
  // fixed across retries and never substitute an unchecked layout.
  constexpr int smallest[]={7,10,8,9,7,7};
  for (uint32_t attempt=seed; ; ++attempt) {
    Random r(attempt);
    int variant=attempt%4;
    row.n=smallest[id]+r.below(15-smallest[id]);
    if (variant==0 && id==Oval) row.n=7;
    if (variant==3 && id==Polygon) row.n=14;
    for (int i=0; i<4000; ++i) {
      if (!row.candidate(r,variant)) continue;
      Json::Arr gates;
      for (int k=0; k<row.n; ++k) {
        const auto& g=row.gates[k];
        gates.emplace_back(Json::Arr{g.p.x(),g.p.y(),g.p.z(),g.yaw});
      }
      double mass=1, lag=1, thrust=1, drag=1;
      Point wind=Point::Zero();
      if (request.has("stress") && request["stress"].num()) {
        Random drift(seed^0x577a);
        double a=drift(-pi,pi), v=drift(.75,1.65);
        mass+=drift(-.1,.1);
        lag+=drift(-.24,.24);
        thrust+=drift(-.13,.13);
        drag+=drift(-.22,.22);
        wind={v*std::cos(a),v*std::sin(a),drift(-.2,.2)};
      }
      return Json::Obj{{"family",names[id]},{"procedural",1},{"policy",request["policy"]},
        {"rotation",row.rotation},{"position",row.start},{"velocity",row.velocity},{"yaw",row.yaw},
        {"gates",std::move(gates)},{"steps",12000},{"laps",3},{"mass",mass},{"thrust",thrust},
        {"lag",lag},{"drag",drag},{"wind",wind}};
    }
  }
}
} // namespace courses
