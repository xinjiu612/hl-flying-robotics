#pragma once
#include "interface.hpp"
#include <filesystem>
namespace target_tracking {
struct Diagnostics {
 int attempt=0,success=0,continued=0,brake=0,stage=0,corridors=0,iterations=0,code=0;
};
struct Remote {
 int fd=-1,pid=-1;
 explicit Remote(std::filesystem::path);
 ~Remote();
 Remote(const Remote&)=delete;
 ControlSetpoint call(const TrackingObservation&,const std::vector<int>&,Diagnostics&,bool reset=false);
};
int serve(ITrackingPolicy&,Diagnostics&);
}
