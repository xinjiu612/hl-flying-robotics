#pragma once
#include "dda.hpp"
#include "plan_env/grid_map.h"
#include <algorithm>
#include <unordered_map>

namespace sim {
class LiDAR {
  bool record;
  int scans = 0;
  std::unordered_map<int, std::vector<int>> hits;

  static const std::vector<V> &directions() {
    static const auto table = [] {
      std::vector<V> beams;
      constexpr double deg = M_PI / 180;
      for (int az = 0; az < 360; az += 2)
        for (int line = -14; line <= 14; ++line) {
          double el = line * 2.5 * deg;
          V d(cos(el) * cos(az * deg), cos(el) * sin(az * deg), sin(el));
          for (double &x : d)
            if (std::abs(x) < 1e-14)
              x = 0;
          beams.push_back(d);
        }
      return beams;
    }();
    return table;
  }

public:
  explicit LiDAR(bool save) : record(save) {}
  static int beamCount() { return int(directions().size()); }

  // A level, world-aligned panoramic scan, as in the original LiDAR track.
  void sense(const World &w, V pos, double radius, GridMap &map) {
    V p = w.toGrid(pos);
    for (const auto &d : directions()) {
      int id = -1;
      // Include an entry face exactly at range despite the DDA interval tolerance.
      ray(w, p, d, radius + 2e-11, &id);
      if (id < 0)
        continue;
      map.inflateMap(map.index(w.center(id)));
      if (!record)
        continue;
      auto &v = hits[id];
      if (v.empty() || v.back() + 1 < scans)
        v.insert(v.end(), {scans, scans});
      else
        v.back() = scans;
    }
    ++scans;
  }

  // Uniform sampling alone hides most returns in dense forests. Reserve additional
  // detail along the flight using stable voxel IDs, independent of hash-table order.
  void addObserved(std::vector<int> &ids) const {
    std::vector<int> observed;
    observed.reserve(hits.size());
    for (const auto &entry : hits)
      observed.push_back(entry.first);
    std::sort(observed.begin(), observed.end());
    size_t n = std::min<size_t>(6500, observed.size());
    for (size_t i = 0; i < n; ++i)
      ids.push_back(observed[i * observed.size() / n]);
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  }

  void exportHits(const std::vector<int> &ids, Json::Obj &out) const {
    Json::Arr visibility;
    for (int id : ids) {
      Json::Arr span;
      auto it = hits.find(id);
      if (it != hits.end())
        for (int tick : it->second)
          span.emplace_back(tick);
      visibility.emplace_back(std::move(span));
    }
    out["hit_intervals"] = std::move(visibility);
    out["scan_count"] = scans;
    out["scan_period_s"] = .02;
  }
};
} // namespace sim
