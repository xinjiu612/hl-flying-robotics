#include "ipc.hpp"
#include "candidate.hpp"
int main(){
 TrackingSeed policy;
 target_tracking::Diagnostics d;
 return target_tracking::serve(policy,d);
}
