#pragma once
#include <hl_common/types.hpp>

namespace hl {
class GridMap {
  static constexpr double res=.15;
  Bounds b;
  double clearance;
  I size;
  std::vector<uint8_t> raw, inflated;
  std::vector<V> points;
  I cell(const V& p) const {
    return ((p-b.low)/res).array().floor().cast<int>();
  }
  int id(const I& i) const { return (i.z()*size.y()+i.y())*size.x()+i.x(); }
  bool valid(const I& i) const {
    return (i.array()>=0).all() && (i.array()<size.array()).all();
  }
public:
  explicit GridMap(const Bounds& bounds,double margin=.25): b(bounds),clearance(margin),size((b.size/res).array().ceil().cast<int>()),
                                         raw(size.prod()),inflated(size.prod()) {}
  const std::vector<V>& observed() const {return points;}
  void clear() {
    std::fill(raw.begin(),raw.end(),0);
    std::fill(inflated.begin(),inflated.end(),0);
    points.clear();
  }
  void insert(const V& p) {
    if(!b.inside(p)) return;
    I i=cell(p);
    if (raw[id(i)]) return;
    raw[id(i)]=1;
    points.push_back(b.low+res*(i.cast<double>()+V::Constant(.5)));
    // Spherical dilation, conservatively rounded to intersecting cells.
    int n=int(std::floor(clearance/res+.5));
    for(int z=-n;z<=n;++z) for(int y=-n;y<=n;++y) for(int x=-n;x<=n;++x) {
      I j=i+I(x,y,z);
      const V d=(V(x,y,z).cwiseAbs().array()-.5).max(0.)*res;
      if(valid(j) && d.squaredNorm()<=clearance*clearance) inflated[id(j)]=1;
    }
  }
  bool isInflatedOccupied(const V& p) const {
    // Include all six faces even when the measured map is empty.
    return !b.inside(p,clearance+res/2) || inflated[id(cell(p))];
  }
  std::vector<V> localGridPatch(const V& p,const V& half) const {
    I lo=cell(p-half).cwiseMax(I::Zero()),hi=cell(p+half).cwiseMin(size-I::Ones());
    std::vector<V> result;
    for(int z=lo.z();z<=hi.z();++z) for(int y=lo.y();y<=hi.y();++y)
      for(int x=lo.x();x<=hi.x();++x) {
        I i(x,y,z);
        V q=b.low+res*(i.cast<double>()+V::Constant(.5));
        if(raw[id(i)] || !b.inside(q,res)) result.push_back(q);
      }
    return result;
  }
};
} // namespace hl
