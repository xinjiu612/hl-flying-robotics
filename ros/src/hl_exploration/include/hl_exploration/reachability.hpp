#pragma once
#include "world/world.hpp"
namespace sim {
struct Reachable {
  std::vector<uint8_t> mask;
  int count=0;
  Reachable(const World&,V start);
};
inline double score(bool safe, double H,double t90,double t95,double auc,double final) {
  return safe?100*((t90<0?0:.35+.2*(1-t90/H))+(t95<0?0:.2+.1*(1-t95/H))+.1*auc+.05*final):0;
}
}
