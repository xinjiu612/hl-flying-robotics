#include "judge.hpp"
#include "sensors/depth.hpp"
#include "sensors/lidar.hpp"
#include <iostream>

namespace obstacle_avoidance {
using namespace sim;
static void check(bool condition, const char *name) {
  if (!condition)
    throw std::runtime_error(std::string("Failed: ") + name);
}
static void testLiDAR() {
  World w({12, 12, 10});
  for (int j = 0; j < 120; ++j)
    for (int k = 0; k < 100; ++k) {
      w.fill(80, j, k);
      w.fill(90, j, k);
    }
  w.build();
  GridMap map;
  map.configure(w.size, .15, .25);
  LiDAR sensor(true);
  check(sensor.beamCount() == 5220, "beam count");
  V p(0, 0, 5);
  sensor.sense(w, p, 1.99, map);
  check(map.localGridPatch(p, {5, 5, 5}).empty(), "range clipping");
  sensor.sense(w, p, 5, map);
  sensor.sense(w, p, 5, map);
  int front = 0, rear = 0;
  for (auto &pt : map.localGridPatch(p, {5, 5, 5})) {
    front += pt.x() < 2.5;
    rear += pt.x() >= 2.5;
  }
  check(front > 100 && !rear, "LiDAR occlusion");
  Json::Obj trace;
  sensor.exportHits({w.layers[0].index(80, 60, 50), w.layers[0].index(90, 60, 50)}, trace);
  auto &spans = trace.at("hit_intervals").arr();
  check(spans[0].arr().size() == 2 && spans[0].arr()[0].num() == 1 &&
            spans[0].arr()[1].num() == 2 && spans[1].arr().empty(),
        "scan intervals");
  check(!w.connected(Json::Obj{{"start", p}, {"goal", V(4, 0, 5)}, {"robot_radius", .25}}),
        "closed wall connectivity");
  std::cout << "PASS LiDAR 5220 beams, front cells=" << front << ", rear hits=" << rear << '\n';
}
void selfTest() {
  testLiDAR();
  testDepth();
  check(reached(false, .5) && !reached(false, std::nextafter(.5, 1.)) && !reached(true, 0.),
        "0.5 m goal and collision precedence");
  World w({10, 12, 8});
  w.fill(50, 60, 40);
  w.build();
  check(w.distance({-.4, 0, 4}, {.4, 0, 4}) == 0, "swept voxel crossing");
  for (int axis = 0; axis < 3; ++axis)
    for (int sign : {-1, 1}) {
      V p(-2, -2, 2);
      p[axis] = w.origin()[axis] + (sign > 0 ? w.size[axis] - .25 : .25);
      check(std::abs(w.distance(p, p) - .25) < 1e-9, "arena boundary");
      std::string why =
          axis != 2 ? "collision_boundary" : (sign > 0 ? "collision_ceiling" : "collision_ground");
      check(why == collisionReason(p, w.size, .25), "boundary reason");
    }
  std::cout << "PASS swept collision, six faces and 0.5 m goal\n";
  // Fixed reference fingerprints verified with Apple clang and Linux GCC.
  const std::pair<const char *, const char *> fixtures[] = {{"forest", "c8e09f8451563d4a"},
                                                            {"pillars", "a626cdcab03ad818"},
                                                            {"walls", "f478c4d928e309bc"},
                                                            {"perlin", "791ff1ecad91fc12"},
                                                            {"maze", "2c590c00c17fd35f"}};
  for (auto [type, expected] : fixtures) {
    Json s = Json::Obj{{"map_type", type},          {"seed", 531201},     {"density", 1.},
                       {"map_size", V(60, 60, 15)}, {"resolution", .1},   {"robot_radius", .25},
                       {"start", V(-18, 0, 2)},     {"goal", V(15, 6, 2)}};
    World world(s, TREE_FILE);
    check(world.count > 0, "empty terrain");
    for (auto key : {"start", "goal"}) {
      V p = s[key].vec();
      check(world.distance(p, p) >= 1.6 - 1e-9, "endpoint clearing");
    }
    std::cout << type << " voxel_hash=" << world.fingerprint << " occupied=" << world.count
              << std::endl;
    check(world.fingerprint == expected, "terrain fingerprint mismatch");
  }
}
} // namespace obstacle_avoidance
