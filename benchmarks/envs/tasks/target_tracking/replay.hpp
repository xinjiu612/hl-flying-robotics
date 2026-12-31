#pragma once
#include "episode.hpp"
#include "ipc.hpp"
namespace target_tracking {
struct Replay{
 Json::Arr samples;
 std::map<int,std::vector<int>> hits;
 void capture(const Episode&,Diagnostics,double,const ControlSetpoint*,bool terminal=false);
 void save(const Episode&,Obj,Path);
};
}
