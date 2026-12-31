#include "policies.hpp"
#include "physics/loop.hpp"
#include "moving_cylinders.hpp"
#include "judge.hpp"
#include <chrono>
#include <filesystem>
#include <future>
#include <iostream>
#include <stdexcept>

using namespace sim;
using namespace dynamic_oa;
using Obj = Json::Obj;
using Arr = Json::Arr;
using Clock = std::chrono::steady_clock;

static const char *judge(double minimum, double dynamicMin, double distance) {
  if (minimum <= .25 + 1e-10) return "collision_static";
  if (dynamicMin <= .25 + 1e-10) return "collision_dynamic";
  if (distance <= .5) return "success";
  return "timeout";
}

static Json episode(const Json &s, IDynamicLiDARPolicy *agent, IDynamicDepthPolicy *visual, bool voxelCenters, const std::filesystem::path& tracePath) {
  std::ofstream trace(tracePath);
  trace.exceptions(std::ios::badbit | std::ios::failbit);
  trace << "seconds,x,y,z,vx,vy,vz,goal_distance,min_static,min_dynamic\n";
  bool useLidar = agent != nullptr;
  Json::require(useLidar != (visual != nullptr));
  std::string type = s["map_type"].str();
  Json::require(type == "open" || type == "pillars" || type == "forest" || type == "walls");
  bool open = s["map_type"].str() == "open";
  World w = open ? World(s["map_size"].vec()) : World(s, TREE_FILE);
  if (open)
    w.build();
  Json::require(s["robot_radius"].num() == .25 && s["depth_fps"].num() == 50 &&
                s["resolution"].num() == .1 && w.connected(s));
  auto traffic = generate(w, s);
  std::vector<V> hits;
  V start = s["start"].vec(), goal = s["goal"].vec(), g = goal - start;
  double yaw = std::atan2(g.y(), g.x()), limit = s["max_time_s"].num();
  DynamicDepthObservation image;
  DynamicLiDARObservation scan;
  FlightState &o = useLidar ? static_cast<FlightState &>(scan) : static_cast<FlightState &>(image);
  o = {start,V::Zero(),V::Zero(),Eigen::Quaterniond(Eigen::AngleAxisd(yaw,V::UnitZ())),
       V::Zero(),goal,0.,0,s["v_max"].num(),s["a_max"].num(),.25};
  scan.sensing_radius = s["sensing_radius"].num();
  Camera camera(1);
  Frame frame;
  Flight flight(o);
  double minimum = w.distance(start,start), dynamicMin = 100, path = 0, speedIntegral = 0;
  double stopped = 0, bestGoal = g.norm(), maxZ = start.z(), minZ = maxZ;
  std::string reason = "timeout";
  int tick = 0;
  double jerk = 0;
  std::vector<double> ms;
  Json::require(minimum > .25 && limit > 0);
  for (; o.sim_time < limit - 1e-10; ++o.step) {
    trace << o.sim_time << ',' << o.pos.x() << ',' << o.pos.y() << ',' << o.pos.z() << ','
          << o.vel.x() << ',' << o.vel.y() << ',' << o.vel.z() << ',' << (goal-o.pos).norm()
          << ',' << minimum << ',' << dynamicMin << '\n';
    if (useLidar) {
      lidar(w, traffic, o.pos, o.sim_time, scan.sensing_radius, hits, voxelCenters);
      scan.scan_hits = hits.empty() ? nullptr : hits.data();
      scan.scan_hit_count = static_cast<std::uint32_t>(hits.size());
      if (!o.step)
        agent->reset(scan);
    } else {
      auto R = o.quat.toRotationMatrix();
      frame = camera.render(w, o.pos, R);
      depth(frame, traffic, o.pos, R, o.sim_time, w.size.z());
      image.depth_data = frame.data();
      if (!o.step)
        visual->reset(image);
    }
    auto t = Clock::now();
    auto u = useLidar ? agent->compute(scan) : visual->compute(image);
    ms.push_back(std::chrono::duration<double,std::milli>(Clock::now()-t).count());
    if (!u.valid || !u.des_pos.allFinite() || !u.des_vel.allFinite() || !u.des_acc.allFinite() ||
        !std::isfinite(u.des_yaw + u.des_yaw_dot)) {
      reason = "invalid_output";
      break;
    }
    flight.control(u, o);
    for (int i = 0; i < 10 && o.sim_time < limit - 1e-10; ++i) {
      double begin = o.sim_time, dt = std::min(.002, limit - begin), speed = o.vel.norm();
      V p = o.pos, a = o.acc;
      flight.step(o, dt);
      jerk += (a - o.acc).squaredNorm() / dt;
      o.sim_time = std::min(limit, ++tick * .002);
      speedIntegral += .5 * (speed + o.vel.norm()) * dt;
      stopped += speed < .2 ? dt : 0;
      path += (p - o.pos).norm();
      minZ = std::min(minZ, o.pos.z());
      maxZ = std::max(maxZ, o.pos.z());
      minimum = std::min(minimum, w.distance(p, o.pos, minimum));
      for (const auto &m : traffic)
        dynamicMin = std::min(dynamicMin, m.swept(p, o.pos, begin, o.sim_time));
      double distance = (o.pos-goal).norm();
      bestGoal = std::min(bestGoal,distance);
      reason = judge(minimum, dynamicMin, distance);
      if (reason != "timeout")
        break;
    }
    if (reason != "timeout")
      break;
  }
  std::sort(ms.begin(),ms.end());
  Obj e = std::get<Obj>(s.data);
  e["min_z_m"] = minZ;
  e["end_z_m"] = o.pos.z();
  e["jerk_integral"] = jerk;
  e["jerk_rms"] = std::sqrt(jerk / std::max(o.sim_time, .002));
  e["norm_jerk"] = jerk / std::max(path, 1e-6);
  e["voxel_hash"] = w.fingerprint;
  e["occupied"] = w.count;
  e["outcome"] = reason;
  e["flight_time_s"] = o.sim_time;
  e["avg_vel_m_s"] = o.sim_time ? speedIntegral/o.sim_time : 0.;
  e["path_m"] = path;
  e["slow_s"] = stopped;
  e["peak_z_m"] = maxZ;
  e["best_goal_m"] = bestGoal;
  e["end_speed_m_s"] = o.vel.norm();
  e["min_clearance_m"] = std::min(minimum,dynamicMin);
  e["min_static_m"] = minimum;
  e["min_dynamic_m"] = traffic.empty() ? Json() : Json(dynamicMin);
  e["step_p95_ms"] = ms.at(size_t(std::ceil(ms.size()*.95))-1);
  e["step_max_ms"] = ms.back();
  e["steps"] = int(ms.size());
  return e;
}

#include "cylinder_tests.hpp"

int main(int argc, char **argv) try {
  std::string suite, out, policy;
  int jobs = 1;

  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i];
    if (k == "--self-test") {
      test();
      return 0;
    }
    if (++i == argc)
      throw std::runtime_error("Missing value for " + k);
    std::string v = argv[i];
    if (k == "--suite") suite = v;
    else if (k == "--policy") policy = v;
    else if (k == "--out-dir") out = v;
    else if (k == "--jobs") jobs = std::stoi(v);
    else if (k != "--render-threads" || v != "1")
      throw std::runtime_error("Unknown option or unsupported thread count: " + k);
  }
  if (jobs < 1 || jobs > 4 || suite.empty() || out.empty() || policy.empty())
    throw std::runtime_error("Use --suite FILE --policy NAME --out-dir DIR --jobs 1..4 --render-threads 1");
  std::ifstream input(suite);
  auto scenarios = Json::parse(input)["scenarios"].arr();
  if (scenarios.empty())
    throw std::runtime_error("Nonempty suite required");
  std::filesystem::create_directories(out);
  Arr results(scenarios.size());
  std::atomic<size_t> next{0};
  std::mutex lock;
  auto work = [&] {
    for (;;) {
      size_t i = next++;
      if (i >= scenarios.size()) return;
      auto &r = results[i];
      const auto &s = scenarios[i];
      auto c = makeController(policy, unsigned(s["seed"].num()), s["map_size"].vec());
      r = episode(s, c.scan.get(), c.image.get(), c.voxelCenters,
                  std::filesystem::path(out) / ("trace-" + std::to_string(i) + ".csv"));
      std::get<Obj>(r.data)["policy"] = policy;
      std::lock_guard<std::mutex> guard(lock);
      std::cout << r["id"].str() << " " << r["outcome"].str() << " " << r["flight_time_s"].num()
                << std::endl;
    }
  };
  std::vector<std::future<void>> pool;
  for (int j = 1; j < jobs; ++j)
    pool.push_back(std::async(std::launch::async,work));
  work();
  for (auto &job : pool) job.get();
  Json(Obj{{"policy",policy},{"episodes",std::move(results)}}).save(out + "/summary.json", 12);
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << std::endl;
  return 1;
}
