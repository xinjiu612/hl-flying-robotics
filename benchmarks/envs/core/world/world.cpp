#include "world.hpp"
#include "perlinnoise.hpp"
#include <thread>
#include <random>
#include <queue>
#include <algorithm>
#include <cstring>

namespace sim {
// Use specified draws so libstdc++ and libc++ realize identical fields.
struct Draw {
  std::mt19937 rng;
  Draw(unsigned seed) : rng(seed) {}
  double operator()(double a, double b) { return a + (b - a) * (rng() / 4294967296.); }
};
static std::vector<std::array<float, 3>> treePoints(const std::string &file) {
  std::ifstream f(file, std::ios::binary);
  std::string line;
  int n = 0;
  while (std::getline(f, line) && line != "end_header")
    if (line.find("element vertex ") == 0)
      n = std::stoi(line.substr(15));
  std::vector<std::array<float, 3>> points(n);
  if (!n || !f.read((char *)points.data(), 12 * n))
    throw std::runtime_error("Bad YOPO tree: " + file);
  return points;
}

World::World(const Json &s, const std::string &tree) : World(s["map_size"].vec()) {
  if (s["resolution"].num() != .1)
    throw std::runtime_error("Expected 10 cm voxels");
  auto type = s["map_type"].str();
  double rawSeed = s["seed"].num();
  if (rawSeed < 0 || rawSeed > 4294967295. || rawSeed != floor(rawSeed))
    throw std::runtime_error("Expected a uint32 seed");
  unsigned seed = rawSeed;
  const auto &grid = layers.front();
  V low = origin();
  double area = size.x() * size.y() / 3600.;
  double density = s["density"].num();
  if (density <= 0 || density > 4)
    throw std::runtime_error("Invalid density");
  Draw rnd(seed);
  auto mark = [&](double x, double y, double z) {
    fill(int(floor((x - low.x()) * 10)), int(floor((y - low.y()) * 10)), int(floor(z * 10)));
  };
  if (type == "forest") {
    static const auto pts = treePoints(tree);
    Draw offsets(seed);
    double d = 4 / std::sqrt(density);
    for (int i = 0; i < int(size.x() / d); ++i)
      for (int j = 0; j < int(size.y() / d); ++j) {
        double x = i * d + offsets(0, d) + low.x(), y = j * d + offsets(0, d) + low.y();
        double scale = rnd(.5, 1), roll = rnd(0, M_PI / 18), pitch = rnd(0, M_PI / 18),
               yaw = rnd(0, 2 * M_PI);
        Eigen::Matrix3d R =
            (Eigen::AngleAxisd(yaw, V::UnitZ()) * Eigen::AngleAxisd(pitch, V::UnitY()) *
             Eigen::AngleAxisd(roll, V::UnitX()))
                .toRotationMatrix() *
            scale;
        for (auto &p : pts) {
          V v = R * V(p[0], p[1], p[2]);
          mark(x + v.x(), y + v.y(), v.z());
        }
      }
  } else if (type == "pillars" || type == "post") {
    // Solid box posts, cylindrical trunks and vertical hoops with random yaw.
    for (int q = 0; q < std::lround(120 * density * area); ++q) {
      int x = int(rnd(0, grid.x)), y = int(rnd(0, grid.y));
      int r = int(rnd(3, 9)), h = int(rnd(22, grid.z));
      if (q % 5 == 4) {
        double angle = rnd(-M_PI, M_PI), radius = rnd(9, 22), z = rnd(16, .7 * grid.z);
        for (int t = 0; t < 360; ++t) {
          double u = radius * cos(t * M_PI / 180.);
          int i = x + std::lround(u * cos(angle)), j = y + std::lround(u * sin(angle));
          int k = std::lround(z + radius * sin(t * M_PI / 180.));
          for (int a = -1; a <= 1; ++a)
            for (int b = -1; b <= 1; ++b)
              for (int c = -1; c <= 1; ++c)
                fill(i + a, j + b, k + c);
        }
      } else {
        for (int i = -r; i <= r; ++i)
          for (int j = -r; j <= r; ++j)
            if (q % 2 || i * i + j * j <= r * r)
              for (int k = 0; k < h; ++k)
                fill(x + i, y + j, k);
      }
    }
  } else if (type == "maze") {
    // Recursive division. Random aperture heights force 3D detours.
    // Set maze_3d=false for full-height doors and a planar maze.
    bool spatial = !s.has("maze_3d") || s["maze_3d"].num();
    int room = std::clamp(85 / std::sqrt(density), 38., 1024.);
    auto divide = [&](auto &&self, int x0, int y0, int x1, int y1) -> void {
      int nx = x1 - x0, ny = y1 - y0;
      if (std::max(nx, ny) < 2 * room)
        return;
      bool across = nx > ny || (nx == ny && rnd(0, 1) < .5);
      int width = across ? nx : ny, length = across ? ny : nx;
      int cut = int(rnd(room, width - room + 1));
      int gap = std::min(32, length - 8);
      int door = int(rnd(4, length - gap - 3));
      int height = spatial ? std::min(grid.z, 42) : grid.z;
      int bottom = int(rnd(0, grid.z - height + 1));
      for (int j = 0; j < length; ++j)
        for (int z = 0; z < grid.z; ++z) {
          if (j >= door && j < door + gap && z >= bottom && z < bottom + height)
            continue;
          for (int t = -1; t <= 1; ++t)
            fill(x0 + (across ? cut + t : j), y0 + (across ? j : cut + t), z);
        }
      if (across) {
        self(self, x0, y0, x0 + cut, y1);
        self(self, x0 + cut, y0, x1, y1);
      } else {
        self(self, x0, y0, x1, y0 + cut);
        self(self, x0, y0 + cut, x1, y1);
      }
    };
    divide(divide, 0, 0, grid.x, grid.y);
  } else if (type == "walls" || type == "wall") {
    for (int q = 0; q < std::lround(100 * density * area); q++) {
      double x = rnd(low.x(), -low.x()), y = rnd(low.y(), -low.y()), a = rnd(-M_PI, M_PI),
             b = rnd(-M_PI / 10, M_PI / 10);
      double w = rnd(.5, 6), h = rnd(.3 * size.z(), size.z());
      for (int i = 0; i < ceil(w * 10); i++)
        for (int j = 0; j < ceil(h * 10); j++)
          for (int k = 0; k < 5; k++) {
            double u = i * .1 - w / 2, v = k * .1 - .25, z = j * .1, t = sin(a) * u + cos(a) * v;
            mark(x + cos(a) * u - sin(a) * v, y + cos(b) * t - sin(b) * z, sin(b) * t + cos(b) * z);
          }
    }
  } else if (type == "perlin") {
    // maps.cpp perlin3D, one octave, dfv=2, complexity=.02, attenuation=.1.
    PerlinNoise noise(seed);
    auto &g = layers[0];
    std::vector<float> field(g.bits.size());
    std::vector<std::thread> jobs;
    for (int tid = 0; tid < 8; tid++)
      jobs.emplace_back([&, tid] {
        for (int k = tid; k < g.z; k += 8)
          for (int j = 0; j < g.y; j++)
            for (int i = 0; i < g.x; i++)
              field[g.index(i, j, k)] = .1 * noise.noise(.04 * i, .04 * j, .04 * k);
      });
    for (auto &t : jobs)
      t.join();
    auto sorted = field;
    auto it =
        sorted.begin() + std::min(field.size() - 1, size_t(field.size() * (1 - .1 * density)));
    std::nth_element(sorted.begin(), it, sorted.end());
    for (size_t i = 0; i < field.size(); ++i)
      g.bits[i] = field[i] > *it;
  } else
    throw std::runtime_error("Unknown terrain " + type);

  for (auto key : {"start", "goal"}) {
    V p = toGrid(s[key].vec());
    if (p.minCoeff() < 0 || (size * 10 - p).minCoeff() <= 0)
      throw std::runtime_error("Unsafe endpoint");
    auto &g = layers[0];
    for (int z = int(p.z()) - 17; z <= int(p.z()) + 17; ++z)
      for (int y = int(p.y()) - 17; y <= int(p.y()) + 17; ++y)
        for (int x = int(p.x()) - 17; x <= int(p.x()) + 17; ++x)
          if (g.at(x, y, z) && ((V(x + .5, y + .5, z + .5) - p).cwiseAbs() - V::Constant(.5))
                                       .cwiseMax(0.)
                                       .squaredNorm() <= 16 * 16)
            g.bits[g.index(x, y, z)] = 0;
  }
  build();
}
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
          int ix = g.index(i, j, k);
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

// Greedy best-first search on six-neighbour 10 cm voxels. A whole cell is
// certified only when the sphere can move anywhere in it (conservative L∞ dilation).
bool World::connected(const Json &s) const {
  const auto &g = layers[0];
  I a = toGrid(s["start"].vec()).cast<int>(), b = toGrid(s["goal"].vec()).cast<int>();
  int pad = int(floor(10 * s["robot_radius"].num())) + 1;
  std::vector<bool> seen(g.bits.size());
  using Node = std::pair<int, int>;
  std::priority_queue<Node> queue;
  auto visit = [&](I v) {
    int x = v.x(), y = v.y(), z = v.z();
    if (x < pad || y < pad || z < pad || x >= g.x - pad || y >= g.y - pad || z >= g.z - pad)
      return;
    int id = g.index(x, y, z);
    if (seen[id])
      return;
    seen[id] = true;
    for (int k = z - pad; k <= z + pad; k++)
      for (int j = y - pad; j <= y + pad; j++)
        if (std::memchr(g.bits.data() + g.index(x - pad, j, k), 1, 2 * pad + 1))
          return;
    queue.emplace(-(v - b).squaredNorm(), id);
  };
  visit(a);
  while (!queue.empty()) {
    auto [cost, id] = queue.top();
    queue.pop();
    if (cost == 0)
      return true;
    I p(id % g.x, id / g.x % g.y, id / g.x / g.y);
    for (int axis = 0; axis < 3; axis++) {
      visit(p + I::Unit(axis));
      visit(p - I::Unit(axis));
    }
  }
  return false;
}

std::vector<int> World::preview(V near) const {
  // Keep exact 10 cm voxel IDs so replay visibility refers to actual first hits.
  const auto &g = layers.front();
  std::vector<int> ids;
  int stride = std::max(1, (count + 11499) / 11500), n = 0;
  I p = toGrid(near).cast<int>();
  for (int id = 0; id < int(g.bits.size()); ++id) {
    if (!g.bits[id])
      continue;
    if (n++ % stride == 0 ||
        (std::abs(id % g.x - p.x()) <= 12 && std::abs(id / g.x % g.y - p.y()) <= 12 &&
         std::abs(id / g.x / g.y - p.z()) <= 12))
      ids.push_back(id);
  }
  return ids;
}
} // namespace sim
