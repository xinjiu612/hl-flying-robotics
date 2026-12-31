#pragma once
#include "visibility.hpp"
#include <random>
namespace target_tracking {
struct Packet {int tick=-1;bool hit=false;V measurement=V::Zero();};
class Detector {
 std::mt19937 rng;
 std::normal_distribution<double> noise{0,.05};
 std::array<Packet,2> queue{};
public:
 bool captured=false;
 explicit Detector(unsigned seed=0):rng(seed){}
 Packet capture(int,const View&,V);
 Packet deliver(Packet);
};
}
