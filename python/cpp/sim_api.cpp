#include "lab.hpp"
namespace lab {
Instance session;
std::string error;
std::shared_ptr<World> arena(const Json& j) {
  if(j["map_type"].str()!="open") return std::make_shared<World>(j,j["tree"].str());
  auto w=std::make_shared<World>(j["map_size"].vec());
  w->build();
  return w;
}
// Merge adjacent identical voxels into boxes for drawing only. Physics keeps the original grid.
void Session::describe(const World& w) {
  point(16,w.size);
  int level = w.count>1000000 ? 1 : 0;
  auto g=w.layers[level];
  const double unit=.1*(1<<level);
  for(int z=0;z<g.z;z++) for(int y=0;y<g.y;y++) for(int x=0;x<g.x;x++) {
    if(!g.at(x,y,z)) continue;
    int a=x+1,b=y+1,c=z+1;
    while(g.at(a,y,z)) ++a;
    auto row=[&](int j,int k) {
      for(int i=x;i<a;i++) if(!g.at(i,j,k)) return false;
      return true;
    };
    while(row(b,z)) ++b;
    for(;c<g.z;++c) {
      int j=y;
      while(j<b && row(j,c)) ++j;
      if(j<b) break;
    }
    for(int k=z;k<c;k++) for(int j=y;j<b;j++) for(int i=x;i<a;i++) g.bits[g.index(i,j,k)]=0;
    V p=w.origin()+unit*.5*V(x+a,y+b,z+c), size=unit*V(a-x,b-y,c-z);
    for(double t:p) geometry.push_back(t);
    for(double t:size) geometry.push_back(t);
  }
}
}
using namespace lab;
extern "C" {
const char* start_session(const char* str) {
  try {
    session.reset();
    std::istringstream in(str);
    Json j=Json::parse(in);
    switch(int(j["task"].num())) {
      case 0:session=planner(j);break;
      case 1:session=tracking(j);break;
      case 2:session=race(j);break;
      case 3:session=explore(j);break;
      default:throw std::runtime_error("Unknown task");
    }
    session->snapshot();
    return nullptr;
  } catch(const std::exception& e) {error=e.what();return error.c_str();}
}
const char* advance_session() {
  try {
    if (!session) return "No active session";
    session->delta.clear();
    if(!session->done) session->tick();
    session->snapshot();
    session->frame[10]=session->us;
    session->frame[11]=session->done;
    return nullptr;
  } catch(const std::exception& e) {error=e.what();return error.c_str();}
}
const char* race_family() { return session ? session->family.c_str() : ""; }
// The caller copies views before advancing or replacing this session.
const float* values(int i, int* size) {
  *size = 0;
  if (!session || i < 0 || i > 2) return nullptr;
  const auto& data = i == 0 ? session->frame : i == 1 ? session->geometry : session->delta;
  *size = static_cast<int>(data.size());
  return data.data();
}
}
