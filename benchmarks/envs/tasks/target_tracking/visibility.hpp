#pragma once
#include "interface.hpp"
#include "tape.hpp"
namespace target_tracking {
struct View {
 bool fov=false,los=false;
 double range=0,x=0,u=0,v=0,angle=0;
 int hit=-1;
 bool visible()const{return fov&&los;}
};
View project(const World&,V,Eigen::Quaterniond,V);
double relativeClearance(V,V);
}
