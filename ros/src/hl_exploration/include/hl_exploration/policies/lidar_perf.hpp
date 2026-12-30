#pragma once
#include "interface.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <queue>
#include <utility>

// A supported free-space graph provides a direction. Only one new cubic
// control point is committed at a time. All coordinates are in world axes.
class ExplorationPolicy final : public sim::IExplorationPolicy {
    using V = Eigen::Vector3d;
    using I = Eigen::Vector3i;
    using Obs = sim::ExplorationObservation;
    struct Cell {
        int parent = 0, distance = 0;
        unsigned char free = 0, support = 0, visits = 0;
        bool blocked = false;
        int wall=256, link=0, cost=0;
    };
    struct Sample { V position, velocity, acceleration; };
    static constexpr int period = 42;
    static constexpr int window = 22;
    static constexpr double interval = .02 * period;
    std::vector<Cell> grid;
    std::vector<unsigned char> occupied;
    std::vector<int> column, nearby, queue;
    int width, plane, offset;
    V origin, a, b, c, d;
    I dims;
    double yaw;
    std::array<Sample,window> history;

    int index(int x, int y, int z) const { return offset + x + y*width + z*plane; }
    int at(const V& p) const {
        I i = ((p-origin)*5).cast<int>();
        return index(i.x(),i.y(),i.z());
    }
    V point(int i) const {
        i -= offset;
        return origin + .2 * V(i%width+.5,i%plane/width+.5,i/plane+.5);
    }

    // Maintain 20 cm navigation cells, retaining the original 10 cm hit
    // locations for checking continuous shortcuts. Support counts how many
    // cells in the 3x3x3 neighborhood have at least one free voxel.
    void integrate(const Obs& o) {
        for (unsigned k=0; k<o.delta_count; ++k) {
            const auto change = o.delta[k];
            int i = change.id, x = i%dims.x(), y = i/dims.x()%dims.y(), z = i/dims.x()/dims.y();
            int j = index(x/2,y/2,z/2);
            // Count nearby well-observed columns only once. This lowers
            // the value of narrow vertical remnants in a surveyed region.
            if (++column[j%plane]==16)
                for (int dy=-6; dy<=6; ++dy)
                    for (int dx=-6; dx<=6; ++dx)
                        ++nearby[j%plane+dy*width+dx];
            if (change.state==sim::Evidence::Free) {
                if (++grid[j].free==1)
                    for (int dz=-1; dz<=1; ++dz)
                        for (int dy=-1; dy<=1; ++dy)
                            for (int dx=-1; dx<=1; ++dx)
                                ++grid[j+dx+width*dy+plane*dz].support;
            } else {
                occupied[i] = 1;
                // Squared center distance in half-voxel units.
                auto sq = [](int step,int cell) {
                    int s = 4*step+1-2*(cell%2);
                    return s*s;
                };
                for (int dz=-4; dz<=4; ++dz)
                    for (int dy=-4; dy<=4; ++dy)
                        for (int dx=-4; dx<=4; ++dx) {
                            int dist=sq(dx,x)+sq(dy,y)+sq(dz,z);
                            auto& cell=grid[j+dx+width*dy+plane*dz];
                            cell.wall=std::min(cell.wall,dist);
                            if (dist<=76) cell.blocked=true;
                        }
            }
        }
    }
    bool margin(const V& p) const {
        V v = (p-origin)*10;
        I l = (v.cast<int>()-I::Constant(4)).cwiseMax(0);
        I h = (v.cast<int>()+I::Constant(5)).cwiseMin(dims);
        for (int z=l.z(); z<h.z(); ++z)
            for (int y=l.y(); y<h.y(); ++y)
                for (int x=l.x(); x<h.x(); ++x)
                    if (occupied[(z*dims.y()+y)*dims.x()+x] &&
                        (V(x+.5,y+.5,z+.5)-v).squaredNorm()<19.2) return false;
        return true;
    }

    // First reward gaps in the immediate stencil. A second unobserved ring
    // and low column count distinguish large openings from small blind spots.
    int benefit(int i) const {
        int gain=0;
        for (int z=-3; z<=3; z+=3)
            for (int y=-3; y<=3; y+=3)
                for (int x=-3; x<=3; x+=3) {
                    int step=x+width*y+plane*z;
                    const Cell& near=grid[i+step];
                    if (near.blocked || (near.free>=2 && near.support>=24)) continue;
                    ++gain;
                    int j=i+2*step;
                    if (!grid[j].blocked && !grid[j].free)
                        gain += 2 + (column[j%plane]<16 ? 3+(169-nearby[j%plane])/4 : 0);
                }
        return gain;
    }

    int select(int start, const V& heading) {
        for (int z=-5; z<=5; ++z)
            for (int y=-5; y<=5; ++y)
                for (int x=-5; x<=5; ++x) {
                    auto& visits=grid[start+x+y*width+z*plane].visits;
                    if (visits<250) ++visits;
                }
        queue.clear();
        queue.push_back(start);
        grid[start].parent=start;
        grid[start].distance=0;
        double best=0;
        int target=start;
        for (size_t k=0; k<queue.size(); ++k) {
            int i=queue[k], distance=grid[i].distance;
            // Soft search horizon. A good local opening avoids a full sweep.
            if (best*(distance+19)>570) break;
            for (int step : {1,-1,width,-width,plane,-plane}) {
                auto& next=grid[i+step];
                if (next.parent || next.blocked) continue;
                // LiDAR's elevation limit leaves an initial blind cone.
                if (next.support<27 && !(next.free>=2 && distance<4 && grid[start].support<27)) continue;
                next.parent=i;
                next.distance=distance+1;
                queue.push_back(i+step);
            }
            if (distance<3 || grid[i].support<27) continue;
            int gain=benefit(i);
            if (!gain) continue;
            V direction=(point(i)-c).normalized();
            double utility=gain*(1+13*heading.dot(direction)/(distance+14)-.2*std::abs(direction.z()))
                           /((distance+19)*(1+5*grid[i].visits));
            if (utility>best) {best=utility;target=i;}
        }
        return target;
    }
    bool visible(const V& e, int start) const {
        for (int k=1; k<=35; ++k) {
            const auto& m=grid[at(c+e*(k/35.))];
            if (m.blocked && (!grid[start].blocked || e.norm()*k/35>.42)) return false;
            if (m.support<27 && (grid[start].support>=27 || e.norm()*k/35>.84)) return false;
        }
        return true;
    }
    bool guard(const V& e) const {
        for (int k=1; k<=14; ++k)
            if (!margin(c+e*(k/14.))) return false;
        // Test the rounded bend as well as the two straight control edges.
        for (double t : {-.4,-.2,0.,.2,.4}) {
            double l=1-std::abs(t), w=l*l*l/6;
            if (!margin(c+(b-c)*(w+std::max(0.,-t))+e*(w+std::max(0.,t)))) return false;
        }
        return true;
    }
    // Re-route only the near end of a long graph path. Diagonal neighbors
    // and a small proximity toll give a better approach to offset portals.
    std::vector<int> route(int start,int end) {
        while (grid[end].distance>39) end=grid[end].parent;
        using Entry=std::pair<int,int>;
        std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> open;
        std::vector<int> touched{start}, path;
        const V goal=point(end);
        auto estimate=[&](int i) {return int(54*(point(i)-goal).norm());};
        grid[start].link=start;
        grid[start].cost=0;
        open.push({estimate(start),start});
        while (!open.empty() && touched.size()<10000) {
            auto z=open.top();
            open.pop();
            int i=z.second;
            if (i==end) break;
            if (z.first>grid[i].cost+estimate(i)) continue;
            for (int dz=-1; dz<=1; ++dz)
                for (int dy=-1; dy<=1; ++dy)
                    for (int dx=-1; dx<=1; ++dx) {
                        int j=i+dx+width*dy+plane*dz;
                        auto& next=grid[j];
                        if (!next.parent || j==i) continue;
                        int axes=std::abs(dx)+std::abs(dy)+std::abs(dz);
                        int cost=grid[i].cost+(axes==1?10:axes==2?14:17)+std::max(0,180-next.wall)/17;
                        if (!next.link || cost<next.cost) {
                            if (!next.link) touched.push_back(j);
                            next.link=i;
                            next.cost=cost;
                            open.push({cost+estimate(j),j});
                        }
                    }
        }
        bool found=grid[end].link!=0;
        for (int j=end; j!=start; j=found?grid[j].link:grid[j].parent)
            path.push_back(j);
        if (found && end!=start) {
            int first=end;
            while (grid[first].parent!=start) first=grid[first].parent;
            if (path.back()!=first) path.push_back(first);
        }
        for (int i:touched) grid[i].link=0;
        return path;
    }
    V advance() {
        int start=at(c);
        V heading=(c-b).normalized();
        int target=select(start,heading);
        V result=c;
        for (int i:route(start,target)) {
            V e=point(i)-c;
            if (e.norm()>3.6 || !visible(e,start)) continue;
            const double step=1.14+.53*heading.dot(e.normalized());
            e*=std::min(1.,step/e.norm());
            if (guard(e) || (e.norm()<.36 && margin(c+e))) {
                result+=e;
                break;
            }
        }
        for (int i:queue) grid[i].parent=0;
        return result;
    }

public:
    std::string name() const override {return "SupportedSpline";}
    void reset(const Obs& o) override {
        origin=o.box_min;
        dims=o.dims;
        I size=(dims+I::Ones())/2;
        width=size.x()+12;
        plane=width*(size.y()+12);
        offset=6*(1+width+plane);
        occupied.assign(dims.prod(),0);
        grid.assign(plane*(size.z()+12),{});
        column.assign(plane,0);
        nearby.assign(plane,0);
        queue.clear();
        // Pad the map for the two rings and exclude the vehicle boundary band.
        for (int i=0; i<int(grid.size()); ++i) {
            int x=i%width, y=i%plane/width, z=i/plane;
            grid[i].blocked=x<8 || x>=size.x()+4 || y<8 || y>=size.y()+4 || z<8 || z>=size.z()+4;
        }
        a=b=c=d=o.pos;
        history.fill({o.pos,V::Zero(),V::Zero()});
        auto R=o.quat.toRotationMatrix();
        yaw=std::atan2(R(1,0),R(0,0));
        integrate(o);
    }
    sim::ControlSetpoint compute(const Obs& o) override {
        if (o.scan_updated) integrate(o);
        if (o.step%period==0) { a=b; b=c; c=d; d=advance(); }
        // Derivatives of the same uniform spline. Changing d at the next
        // interval leaves position, velocity and acceleration continuous.
        double t=double(o.step%period)/period;
        V p=(a+4*b+c)/6, v=(c-a)/2, x=a-2*b+c, j=d-3*c+3*b-a;
        history[o.step%window]={p+t*(v+t*(x*.5+t*j/6)),
                                (v+t*(x+.5*t*j))/interval,
                                (x+t*j)/(interval*interval)};
        // Equal filtering of all three references attenuates jerk changes
        // without injecting discontinuities into position feedback.
        V pos=V::Zero(), vel=V::Zero(), acc=V::Zero();
        for (const auto& s:history) {
            pos+=s.position;
            vel+=s.velocity;
            acc+=s.acceleration;
        }
        return {pos/window,vel/window,acc/window,yaw,0,true};
    }
};
