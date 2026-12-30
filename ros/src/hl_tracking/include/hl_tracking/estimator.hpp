#pragma once
#include "detector.hpp"
namespace target_tracking {
class Estimator{
 // Independent axes share the same 2x2 position/velocity covariance.
 int last=-1;
 V p=V::Zero(),v=V::Zero();
 Eigen::Matrix2d cov=Eigen::Matrix2d::Zero();
public:
 TrackEstimate update(int,const Packet&);
};
}
