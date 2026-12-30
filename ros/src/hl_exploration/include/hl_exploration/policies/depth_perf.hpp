#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

// The grid is local to this flight. Coordinates have a six-cell guard band.
class ExplorationPolicy final : public sim::IExplorationPolicy {
  using V=Eigen::Vector3d;
  using O=sim::ExplorationObservation;
  // Each 20 cm cell counts its own free voxels and support in a 40 cm ball.
  // Clearance stores a local squared distance to observed returns, in dm^2.
  struct Cell{unsigned short seen=0,support=0;int clearance2=81,parent=0,cost=0;float age=0;};
  std::vector<Cell> grid;
  std::vector<int> neighbors,touched,bucket[64],ball[8];
  V start,origin,scout,carrot,reference,velocity,history[3][39],average[3],goal;
  int row,plane;
  unsigned nextPlan;
  double yaw,yawRate,heading;
  int id(int i,int j,int k){return i+j*row+k*plane;}
  int cellOf(V u){auto m=((u-origin)/.2).cast<int>().eval();return id(m[0],m[1],m[2]);}
  V center(int i){return origin+.2*V(i%row+.5,i%plane/row+.5,i/plane+.5);}

  // Integrate each depth delta once. ball is indexed by the offset within a cell.
  void observe(const O&o){
    for(unsigned j=0;j<o.delta_count;j++){
      auto e=o.delta[j];
      int i=e.id,B=o.dims[0],S=B*o.dims[1],u=i%B,b=i%S/B,k=i/S;
      int z=id(u/2+6,b/2+6,k/2+6);
      if(e.state==sim::Evidence::Free){
        grid[z].seen++;
        for(int d:ball[(k%2)*4+(b%2)*2+u%2]) grid[z+d].support++;
      }
      else for(int w=-3;w<=3;w++)for(int m=-3;m<=3;m++)for(int n=-3;n<=3;n++){
        int dx=n*4+1-2*(u%2),dy=m*4+1-2*(b%2),dz=w*4+1-2*(k%2);
        int&c=grid[z+id(n,m,w)].clearance2;
        c=std::min(c,(dx*dx+dy*dy+dz*dz)/4);
      }
    }
  }

  // Search the observed component using integer costs and cyclic buckets.
  // Each edge costs less than 64, so a bucket empties before it is reused.
  void plan(const O&o){
    int s=cellOf(scout),m=s;
    double best=-1;
    for(int z=-5;z<=5;z++)for(int b=-5;b<=5;b++)for(int d=-5;d<=5;d++){
      int d2=z*z+b*b+d*d;
      if(d2<33)grid[s+id(d,b,z)].age+=18./(6+d2)-.46;
    }
    for(int i:touched)grid[i].parent=0;
    touched.clear();
    for(auto&q:bucket)q.clear();
    touched.push_back(s);bucket[0].push_back(s);grid[s].parent=s;grid[s].cost=0;
    int count=1;
    for(int D=0;count&&D<5000;D++){
      auto&q=bucket[D%64];
      for(int i:q){
        count--;
        if(grid[i].cost!=D)continue;
        // A frontier with unknown space beyond it is worth a longer detour.
        int u=0;
        for(int d:neighbors){
          if(!d)continue;
          auto&c=grid[i+d];
          auto&b=grid[i+3*d];
          if(c.clearance2>=10&&grid[i+2*d].clearance2>=10&&b.clearance2>=12&&b.seen<4){
            int a=abs(d)<plane/2?5:1;
            u+=a;
            auto&far=grid[i+4*d];
            if(far.clearance2>=12&&far.seen<4){
              u+=a;
              for(int dz:{-plane,plane})if(grid[i+4*d+dz].seen<4&&grid[i+4*d+dz].clearance2>=12)u+=a;
              auto&deep=grid[i+6*d];
              if(deep.seen<3&&deep.clearance2>=12){
                // Count unknown space on both sides of the opening.
                u+=a;
                for(int side:{-row,row,-1,1}){
                  auto &flank=grid[i+6*d+side];
                  if(flank.support<40&&flank.clearance2>=12)u+=a;
                }
              }
            }
          }
          if(c.clearance2<24||c.seen<6||(c.support<235&&(center(i+d)-start).norm()>.9))continue;
          int L=D+(abs(d)==1||abs(d)==row||abs(d)==plane?7:10)+(81-c.clearance2)/14+(abs(d)>plane/2?3:0);
          if(!c.parent||L<c.cost){
            if(!c.parent)touched.push_back(i+d);
            c.parent=i;c.cost=L;bucket[L%64].push_back(i+d);count++;
          }
        }
        if(!u||i==s)continue;
        V w=center(i)-scout;
        double f=(u+1)*(1+.32*w.normalized().dot((carrot-scout).normalized())+0.74/((center(i)-goal).norm()+1))/((D+124)*(1+grid[i].age));
        if(f>best)best=f,m=i;
      }
      q.clear();
      if(best*(D+130)>460)break;
    }

    // Follow the predecessor chain. Shortcuts need stronger evidence than edges.
    goal=center(m);
    while(grid[m].cost>105)m=grid[m].parent;
    for(;;){
      carrot=center(m);
      bool clear=true;
      for(int n=1;n<24;n++){
        auto&c=grid[cellOf(scout+(carrot-scout)*(n/24.))];
        if(c.clearance2<30||c.seen<6||c.support<243)clear=false;
      }
      if(clear||grid[m].parent==s||m==s)break;
      m=grid[m].parent;
    }

    // Probe the predicted view. Sum directional novelty across the whole FOV
    // and use the next waypoint and turn momentum to break competing ties.
    V w=carrot-o.pos;
    double score=-1e6,G[36]={};
    for(int k=0;k<36;k++){
      double b=yaw+k*.174533;
      for(int j=-4;j<=4;j++){
        V u(.27*cos(b),.27*sin(b),.034*j);
        for(int n=2;n<=23;n++){
          auto&c=grid[cellOf(.6*o.pos+.4*scout+n*u)];
          if(c.clearance2<=4)break;
          if(c.seen<5&&c.clearance2>=10){
            G[k]+=.16*(8-c.seen)*std::min(n,11);
            break;
          }
        }
      }
    }
    for(int k=-18;k<=18;k++){
      double b=yaw+k*.174533,f=16*(cos(b)*w[0]+sin(b)*w[1])-fabs(k)*3+k*yawRate*1.5;
      for(int j=-4;j<=4;j++)f+=G[(k+j+36)%36]*(1-.16*abs(j));
      if(f>score)score=f,heading=b;
    }
  }

public:
  std::string name()const override{return "Survey Depth";}
  void reset(const O&o)override{
    nextPlan=0;start=o.pos;origin=o.box_min-V::Constant(1.2);goal=reference=scout=carrot=o.pos;velocity.setZero();
    V b=o.quat*V::UnitX();heading=yaw=atan2(b[1],b[0]);yawRate=0;
    row=o.dims[0]/2+13;plane=row*(o.dims[1]/2+13);
    grid.assign(plane*(o.dims[2]/2+13),{});neighbors.clear();touched.clear();
    for(int z=-1;z<=1;z++)for(int j=-1;j<=1;j++)for(int i=-1;i<=1;i++)neighbors.push_back(id(i,j,z));
    for(int m=0;m<8;++m){
      ball[m].clear();
      for(int k=-2;k<=2;k++)for(int j=-2;j<=2;j++)for(int i=-2;i<=2;i++){
        int dx=4*i+1-2*(m%2),dy=4*j+1-2*((m/2)%2),dz=4*k+1-2*(m/4);
        if(dx*dx+dy*dy+dz*dz<=64)ball[m].push_back(id(i,j,k));
      }
    }
    for(int i=0;i<int(grid.size());i++)
      if(((center(i)-o.box_min).cwiseMin(o.box_max-center(i))).minCoeff()<.41)grid[i].clearance2=0;
    for(int j=0;j<3;j++){average[j]=scout;for(auto&u:history[j])u=scout;}
    observe(o);
  }
  sim::ControlSetpoint compute(const O&o)override{
    if(o.scan_updated)observe(o);
    if(o.step>=nextPlan){
      plan(o);
      nextPlan=o.step+((carrot-scout).squaredNorm()<.30 ? 12 : 18);
    }
    // Slow the scout near the end of the known segment. Smooth its positions
    // with three box filters, then derive the two feedforward signals.
    V u=carrot-scout;
    double d=u.norm();
    scout+=.02*std::min({2.8*d,sqrt(4.6*d),1.94})*u.normalized();
    u=scout;
    for(int j=0;j<3;j++){
      V&b=history[j][o.step%39];
      average[j]+=(u-b)/39;b=u;u=average[j];
    }
    V w=(u-reference)*50;
    V a=50*(w-velocity);reference=u;velocity=w;
    yawRate+=.12*(std::clamp(2.5*(heading-yaw),-.912,.912)-yawRate);yaw+=.02*yawRate;
    return {reference,velocity,a*std::min(1.,2.95/(a.norm()+1e-6)),yaw,yawRate,true};
  }
};
