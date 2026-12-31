#include "world/world.hpp"
namespace sim {
void World::build() {
  count = 0;
  layers.erase(layers.begin() + 1, layers.end());
  layers.reserve(12);
  uint64_t digest = 14695981039346656037ull;
  for (int level = 0; level < 10; level++) {
    auto &g = layers[level];
    layers.emplace_back((g.x + 1) / 2, (g.y + 1) / 2, (g.z + 1) / 2);
    auto &p = layers.back();
    for (int k = 0; k < g.z; k++)
      for (int j = 0; j < g.y; j++)
        for (int i = 0; i < g.x; i++) {
          const auto ix = g.index(i, j, k);
          if (g.bits[ix]) {
            if (level == 0) {
              ++count;
              digest = (digest ^ uint64_t(ix)) * 1099511628211ull;
            }
            p.bits[p.index(i / 2, j / 2, k / 2)] = 1;
          }
        }
  }
  std::ostringstream f;
  f << std::hex << digest;
  fingerprint = f.str();
}

} // namespace sim
