#include "reachability.hpp"
namespace sim {
Reachable::Reachable(const World& w,V start) {
  const auto& g=w.layers[0];
  // Exact separable squared distance to voxel boxes, in half-cell units.
  // Only costs <= 25 matter. Distances beyond three cells cannot contribute.
  std::vector<uint8_t> a(g.bits.size()), b(a.size(),26);
  for(size_t i=0;i<a.size();i++) a[i]=g.bits[i]?0:26;
  int plane=g.x*g.y;
  for(int stride:{1,g.x,plane}) {
    for(int i=3*stride;i<int(a.size())-3*stride;i++) {
      b[i]=std::min({int(a[i]),1+std::min(a[i-stride],a[i+stride]),
                    9+std::min(a[i-2*stride],a[i+2*stride]),
                    25+std::min(a[i-3*stride],a[i+3*stride])});
    }
    a.swap(b);
  }
  // Ignore the boundary band, including any wrapped stencil reads above.
  for(int z=0;z<g.z;z++) for(int y=0;y<g.y;y++) for(int x=0;x<g.x;x++)
    if(x<3||x>=g.x-3||y<3||y>=g.y-3||z<3||z>=g.z-3) a[g.index(x,y,z)]=0;
  I c=w.toGrid(start).array().floor().cast<int>();
  int s=g.index(c.x(),c.y(),c.z());
  if(!g.inside(c.x(),c.y(),c.z()) || a[s]<=25 || !start.isApprox(w.center(s),1e-9))
    throw std::runtime_error("Unsafe or unsnapped start");
  mask.assign(a.size(),0);
  std::vector<int> q{s}; mask[s]=1;
  // Along a face edge the obstacle center projects to an integer, so one
  // endpoint attains the minimum distance to its AABB. Both must be safe.
  for(size_t k=0;k<q.size();k++) for(int d:{1,-1,g.x,-g.x,plane,-plane}) {
    int i=q[k]+d;
    if(a[i]>25 && !mask[i]) {mask[i]=1; q.push_back(i);}
  }
  count=int(q.size());
}
}
