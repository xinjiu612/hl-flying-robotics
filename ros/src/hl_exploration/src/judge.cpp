#include "world/world.hpp"
#include <algorithm>
namespace sim {
// Squared distance to an AABB is piecewise quadratic along a segment.
// Partition at face crossings and minimize the active quadratic on each interval.
double segmentBox2(const V &a, const V &b, const V &lo, double side) {
  V d = b - a, hi = lo.array() + side;
  double t[8] = {0, 1};
  int n = 2;
  for (int i = 0; i < 3; i++)
    if (d[i] != 0)
      for (double h : {lo[i], hi[i]}) {
        double u = (h - a[i]) / d[i];
        if (u > 0 && u < 1)
          t[n++] = u;
      }
  std::sort(t, t + n);
  double best = 1e20;
  for (int j = 1; j < n; j++) {
    V mid = a + d * ((t[j - 1] + t[j]) * .5);
    double aa = 0, ab = 0, bb = 0;
    for (int i = 0; i < 3; i++) {
      if (mid[i] >= lo[i] && mid[i] <= hi[i])
        continue;
      double r = a[i] - (mid[i] < lo[i] ? lo[i] : hi[i]);
      aa += d[i] * d[i];
      ab += d[i] * r;
      bb += r * r;
    }
    double u = aa ? std::clamp(-ab / aa, t[j - 1], t[j]) : 0;
    best = std::min(best, bb + u * (2 * ab + u * aa));
  }
  return std::max(0., best);
}
double World::distance(V a, V b, double limit) const {
  a = toGrid(a);
  b = toGrid(b);
  V l = a.cwiseMin(b), h = a.cwiseMax(b);
  double r = std::min({limit * 10, l.minCoeff(), (size * 10 - h).minCoeff()});
  if (r <= 0)
    return r * .1;
  double best = r * r;
  auto walk = [&](auto &&self, int level, int x, int y, int z) -> void {
    if (!layers[level].at(x, y, z))
      return;
    double side = 1 << level;
    V p = side * V(x, y, z);
    if ((p - h).cwiseMax(l - p - V::Constant(side)).cwiseMax(0.).squaredNorm() >= best)
      return;
    if (!level) {
      best = std::min(best, segmentBox2(a, b, p, 1));
      return;
    }
    for (int i = 0; i < 8; i++)
      self(self, level - 1, 2 * x + (i & 1), 2 * y + ((i >> 1) & 1), 2 * z + (i >> 2));
  };
  walk(walk, 10, 0, 0, 0);
  return sqrt(best) * .1;
}
} // namespace sim
