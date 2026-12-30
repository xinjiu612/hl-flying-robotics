#pragma once
#include "world/world.hpp"
namespace sim {
// Unit directions give LiDAR range. A camera direction with forward component one
// gives optical depth. Both modes traverse the very same occupied cells.
// Grid coordinates. d = R * (1,y,z) so t is optical depth in voxels,
// exactly dot(hit - origin, R.col(0)), with no off-axis range correction.
inline double ray(const World &w, const V &p, const V &d, double range = 20., int *hit = nullptr) {
  const Layer &b = w.layers[3], &g = w.layers[0];
  double dx = d.x(), dy = d.y(), dz = d.z();
  int sx = dx < 0 ? -1 : 1, sy = dy < 0 ? -1 : 1, sz = dz < 0 ? -1 : 1;
  double rx = dx == 0 ? 1e30 : 1 / std::abs(dx), ry = dy == 0 ? 1e30 : 1 / std::abs(dy),
         rz = dz == 0 ? 1e30 : 1 / std::abs(dz);
  double ux = sx > 0 ? p.x() : g.x - p.x(), uy = sy > 0 ? p.y() : g.y - p.y(),
         uz = sz > 0 ? p.z() : g.z - p.z();
  double limit = std::min({range * 10, (g.x - ux) * rx, (g.y - uy) * ry, (g.z - uz) * rz});
  // 8^3 macrocell DDA, descending to 10 cm only inside occupied blocks.
  int x = int(p.x()) >> 3, y = int(p.y()) >> 3, z = int(p.z()) >> 3;
  double tx = (sx > 0 ? 8 * x + 8 - p.x() : p.x() - 8 * x) * rx;
  double ty = (sy > 0 ? 8 * y + 8 - p.y() : p.y() - 8 * y) * ry;
  double tz = (sz > 0 ? 8 * z + 8 - p.z() : p.z() - 8 * z) * rz;
  double t = 0;
  while (t < limit) {
    double end = std::min({tx, ty, tz, limit});
    if (end > t && b.at(x, y, z)) {
      // Pick the cell on the forward side of a grid plane at block entry.
      int i = std::clamp(int(p.x() + (t + 1e-9) * dx), 8 * x, 8 * x + 7);
      int j = std::clamp(int(p.y() + (t + 1e-9) * dy), 8 * y, 8 * y + 7);
      int k = std::clamp(int(p.z() + (t + 1e-9) * dz), 8 * z, 8 * z + 7);
      double a = (sx > 0 ? i + 1 - p.x() : p.x() - i) * rx;
      double c = (sy > 0 ? j + 1 - p.y() : p.y() - j) * ry;
      double e = (sz > 0 ? k + 1 - p.z() : p.z() - k) * rz;
      double q = t;
      while (q < end - 1e-10) {
        if (g.bits[g.index(i, j, k)]) {
          if (hit)
            *hit = g.index(i, j, k);
          return .1 * q;
        }
        q = std::min({a, c, e});
        if (a <= q) {
          a += rx;
          i += sx;
        }
        if (c <= q) {
          c += ry;
          j += sy;
        }
        if (e <= q) {
          e += rz;
          k += sz;
        }
      }
    }
    t = end;
    if (tx <= t) {
      tx += 8 * rx;
      x += sx;
    }
    if (ty <= t) {
      ty += 8 * ry;
      y += sy;
    }
    if (tz <= t) {
      tz += 8 * rz;
      z += sz;
    }
    if (!b.inside(x, y, z))
      break;
  }
  return .1 * limit;
}
} // namespace sim
