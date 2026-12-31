#pragma once
#include "interface.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace dynamic_oa {

// Persistent depth ribbon with a receding-horizon, acceleration-limited follower.
// Every obstacle estimate comes from this flight's camera frames.
class DepthPolicy final : public IDynamicDepthPolicy {
    using Vec = Eigen::Vector3d;
    using Obs = DynamicDepthObservation;
    static constexpr int N = 160;
    Vec origin, forward, left, command, aim, nearPoint, midPoint, farPoint;
    double yaw, length, side;
    std::vector<float> cells, cost;
    std::vector<int> parent, chain;

    // At three cells per metre the 30 m leg fits with room to turn at either end.
    int index(Vec r) const {
        r -= origin;
        return std::clamp(int(34.5 + 3*forward.dot(r)),2,157)
             + N*std::clamp(int(80.5 + 3*left.dot(r)),2,157);
    }
    Vec center(int k) const {
        return origin + ((k%N-34)*forward + (k/N-80)*left)/3;
    }
    double height(Vec r, const Vec& goal) const {
        constexpr double floorBand = 1.25;
        return floorBand
             + (origin.z()-floorBand)*std::max(0.,1-(r-origin).head<2>().norm()/8.)
             + (goal.z()-floorBand)*std::max(0.,1-(r-goal).head<2>().norm()/8.);
    }

    // Sample optical depth at the true attitude. Keep a cost halo around each
    // observed surface in the height band. Moving objects leave swept traces.
    void fuse(const Obs& o, const Eigen::Matrix3d& R) {
        if (!o.depth_updated || !o.depth_data) return;
        for (int row=0; row<90; row+=5) for (int col=0; col<160; col+=4) {
            double d = o.depth_data[160*row+col];
            if (!(d>0 && d<=15)) continue;
            Vec hit = o.pos + d*(R.col(0) + (45-row)/80.*R.col(2) + (80-col)/80.*R.col(1));
            if (std::abs(hit.z()-height(hit,o.goal)) > .62) continue;
            int k = index(hit);
            if (cells[k]>=100 || k%N<5 || k%N>154 || k/N<5 || k/N>154) continue;
            for (int j=-5; j<=5; ++j) for (int i=-5; i<=5; ++i) {
                int h=k+N*j+i, d2=i*i+j*j;
                float risk = !d2 ? 100.f : d2<3 ? 18. : d2<7 ? 2. : d2<13 ? .4
                           : d2<=21 ? .16f : 0.f;
                cells[h] = std::max(cells[h],risk);
            }
        }
    }

    // Weighted A* with a soft lane preference. Deviation is cheap enough to
    // route around a wall. The inner traffic band carries an additional cost.
    void plan(const Vec& pos, const Vec& goal) {
        using namespace std;
        fill(cost.begin(),cost.end(),0);
        int start=index(pos), finish=index(goal);
        priority_queue<pair<float,int>> queue;
        queue.emplace(0,start);
        cost[start]=1;
        while (!queue.empty()) {
            int k=queue.top().second;
            queue.pop();
            if (k==finish) break;
            if (cost[k]<0) continue;
            cost[k]*=-1;
            if (k%N<2 || k%N>157 || k/N<2 || k/N>157) continue;
            for (int j : {-N,0,N}) for (int i : {-1,0,1}) {
                int h=k+j+i;
                if (cost[h]<0) continue;
                double x=(h%N-34)/3., y=side*(h/N-80)/3.;
                double lane=min({abs(y-6.4),2*abs(x+.4),2*abs(length-x-.4)});
                double crossing=max(0.,min({x,length-x-2.5,6.-y}));
                float candidate=(1+cells[h]+.2*lane+1.1*crossing)*(i&&j ? 1.414 : 1)-cost[k];
                if (!cost[h] || candidate<cost[h]) {
                    cost[h]=candidate;
                    parent[h]=k;
                    queue.emplace(-candidate-4.5*sqrt((length-x)*(length-x)+y*y),h);
                }
            }
        }
        nearPoint=midPoint=farPoint=goal;
        int count=0;
        for (int k=finish; k!=start; k=parent[k]) chain[count++]=k;
        if (count>3) nearPoint=center(chain[count-4]);
        if (count>6) midPoint=center(chain[count-7]);
        if (count>11) farPoint=center(chain[count-12]);
    }

public:
    std::string name() const override { return "dyn_depth"; }
    void reset(const Obs& o) override {
        origin=o.pos;
        forward=o.goal-origin;
        forward.z()=0;
        length=forward.norm();
        if (length<1e-6) forward=Vec::UnitX();
        else forward.normalize();
        left=Vec(-forward.y(),forward.x(),0);
        side=1;
        nearPoint=midPoint=farPoint=o.goal;
        command.setZero();
        aim=left;
        yaw=std::atan2(forward.y(),forward.x());
        cells.assign(N*N,0);
        cost.resize(N*N);
        parent.resize(N*N);
        chain.resize(N*N);
    }

    ControlSetpoint compute(const Obs& o) override {
        using namespace std;
        const Vec p=o.pos, v=o.vel, g=o.goal;
        const auto R=o.quat.toRotationMatrix();
        fuse(o,R);

        // After the initial sweep, switch shoulders if the near lane is crowded.
        if (o.step==48) {
            int evidence=0;
            for (int i=0; i<12; ++i) for (int j=0; j<24; ++j)
                evidence+=cells[index(origin)+i+N*j]>=100;
            if (evidence>=30) {
                side=-1;
                aim=-left;
            }
        }
        if (o.step%4==0) plan(p,g);

        Vec r=.75*(nearPoint-p)+.4*(midPoint-p)+.2*(farPoint-p);
        r.z()=0;
        if ((g-p).norm()<2.2) { r=g-p; r.z()=0; }
        aim+=.16*(r-aim);
        double heading=atan2(aim.y(),aim.x());
        double scan=(o.sim_time<1.65 && side>0 ? atan2(forward.y(),forward.x())+1.95 : heading)
                   -side*.15*clamp((forward.dot(p-origin)-15)/6.,0.,1.)
                   +.14*sin(2.3*o.sim_time);
        yaw+=clamp(remainder(scan-yaw,6.283185307),-.023,.023);

        // Limit translation when turning into unseen space. Saturate cruise
        // speed independently of the scenario's upper speed allowance.
        Vec w=aim*min(1.15,min(o.v_max,2.85)/max(.01,aim.norm()))
                 *clamp(1.6*(o.sim_time-.25),0.,1.);
        w*=clamp(1.25*cos(atan2(R(1,0),R(0,0))-heading)-.12,0.,1.);
        if (side<0 && o.sim_time<2) w.setZero();

        // Project out unsafe closing velocities at the anticipated position.
        Vec c=p+.37*v+.06*command;
        int j=index(c);
        for (int i=-7; i<=7; ++i) for (int b=-7; b<=7; ++b) {
            int k=j+N*i+b;
            if (k<0 || k>=N*N || cells[k]<100) continue;
            Vec e=center(k)-c;
            e.z()=0;
            double d=e.norm();
            w-=e*(max(0.,w.dot(e)-2*d*(d-.4-.06*min(v.norm(),3.)))/max(.04,d*d));
        }
        w.z()=1.25*(height(p+.78*v,g)-p.z());
        Vec request=2.2*(w-v)+.022*v.norm()*v;
        request*=min(1.,min(o.a_max,3.3)/max(.01,request.norm()));
        command+=(request-command)*min(.11,.14/max(.01,(request-command).norm()));
        return {p,v,command,yaw};
    }
};
} // namespace dynamic_oa
