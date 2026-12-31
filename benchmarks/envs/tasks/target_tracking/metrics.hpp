#pragma once
#include "visibility.hpp"
namespace target_tracking {
using Obj=Json::Obj;
struct Stats {
 int n=0,visible=0,band=0,gap=0,longest=0,reacq=0,near=0,fovLoss=0,blocked=0,both=0,miss=0;
 int steps=0,clipped=0,central=0,horiz=0,nimage=0,overV=0,overA=0;
 double err2=0,theta=0,jerk=0,length=0,margin=100,vmax=0,amax=0,px2=0,image=0,cmd2=0,yawSlew=0;
 bool prevVis=false,prevBlocked=false;
 int events=0,recovered=0,lastBlocked=-1000;
 std::vector<int> awaiting;
 double recovery()const{return events?double(recovered)/events:1.;}
 double lastU=0,lastV=0;
 std::string end;
 std::vector<double> angles,errors;
 void frame(const View&,bool,double);
 bool crash()const{return end=="static"||end=="boundary"||end=="target";}
 bool success()const{return end=="horizon"&&n==1000&&visible>=900&&band>=850&&longest<=50&&!near;}
 double score()const;
 Obj result()const;
};
double percentile(std::vector<double>,double);
}
