#include "policies.hpp"
#include "judge.hpp"
#include "protocol/external.hpp"
#include "physics/loop.hpp"
#include "sensors/depth.hpp"
#include "sensors/lidar.hpp"
#include <chrono>
#include <filesystem>
#include <future>
#include <numeric>
#include <iostream>
#include <set>
using namespace obstacle_avoidance;
using namespace sim;
using Obj = Json::Obj;
using Arr = Json::Arr;
using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;
double elapsed(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
double average(const std::vector<double> &a) {
  return std::accumulate(a.begin(), a.end(), 0.) / std::max<size_t>(1, a.size());
}
double percentile(std::vector<double> a, double q) {
  if (a.empty())
    return 0;
  size_t k = std::ceil(a.size() * q) - 1;
  std::nth_element(a.begin(), a.begin() + k, a.end());
  return a[k];
}

std::string thumbnail(const float *d) {
  static const char *chars = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string s;
  s.reserve(960);
  unsigned val = 0;
  for (int y = 0; y < 20; ++y)
    for (int x = 0; x < 36; ++x) {
      int k = int((y + .5) * 90 / 20) * 160 + int((x + .5) * 160 / 36);
      val = (val << 8) | unsigned(std::lround(255. * d[k] / 20.));
      if (x % 3 == 2)
        for (int b : {18, 12, 6, 0})
          s += chars[(val >> b) & 63];
    }
  return s;
}

struct Options {
  std::string suite, policy, mode, out, cmd;
  int jobs = 1, threads = 0, limit = -1;
  bool save = true, check = false;
};
Json episode(const Json &s, const Options &opt, Camera &camera, External *external) {
  auto id = s["id"].str();
  World w(s, TREE_FILE);
  if (s["robot_radius"].num() != .25)
    throw std::runtime_error("Expected 0.25 m robot radius for " + id);
  bool connected = w.connected(s);
  if (opt.check)
    return Obj{
        {"id", id}, {"connected", connected}, {"voxel_hash", w.fingerprint}, {"occupied", w.count}};
  if (!connected)
    throw std::runtime_error("Disconnected scenario " + id);

  const bool lidar = opt.mode == "lidar";
  V start = s["start"].vec(), goal = s["goal"].vec(), g = goal - start;
  double yaw = atan2(g.y(), g.x()), limit = s["max_time_s"].num();
  DepthObservation depth;
  LiDARObservation scan;
  FlightState &o = lidar ? static_cast<FlightState &>(scan) : static_cast<FlightState &>(depth);
  o = {start,
       V::Zero(),
       V::Zero(),
       Eigen::Quaterniond(Eigen::AngleAxisd(yaw, V::UnitZ())),
       V::Zero(),
       goal,
       0.,
       0,
       s["v_max"].num(),
       s["a_max"].num(),
       .25};
  if (s.has("sensing_radius"))
    scan.sensing_radius = s["sensing_radius"].num();
  if (limit <= 0 || o.v_max <= 0 || o.a_max <= 0 || (lidar && scan.sensing_radius <= 0) ||
      (!lidar && s.has("depth_fps") && s["depth_fps"].num() != 50))
    throw std::runtime_error("Invalid scenario " + id);
  LiDAR sensor(opt.save);
  LiDARAgent agent{};
  std::unique_ptr<IDepthPolicy> native;
  IDepthPolicy *imagePolicy = external;
  if (lidar) {
    agent = makeLiDAR(opt.policy, scan, unsigned(s["seed"].num()));
    agent.grid->configure(w.size, .15, o.robot_radius);
    scan.map = agent.grid;
  } else if (!external) {
    native = makeDepth(opt.policy);
    imagePolicy = native.get();
  }
  Flight flight(o);
  double path = 0, jerk = 0, vmax = 0, amax = 0, ms = 0, minimum = w.distance(start, start);
  std::vector<double> steps, render, gpu;
  Arr samples;
  double straight = g.norm(), closest = straight, speedIntegral = 0, accIntegral = 0;
  bool collided = minimum <= o.robot_radius + 1e-10;
  bool success = reached(collided, straight), invalid = false;
  int tick = 0;
  auto capture = [&] {
    if (lidar)
      sensor.sense(w, o.pos, scan.sensing_radius, *agent.grid);
    else
      depth.depth_data = camera.render(w, o.pos, o.quat.toRotationMatrix()).data();
  };
  auto sample = [&] {
    auto q = o.quat;
    V front = q * V::UnitX();
    Obj frame{{"t", o.sim_time},
              {"p", o.pos},
              {"v", o.vel},
              {"a", o.acc},
              {"quat", Arr{q.x(), q.y(), q.z(), q.w()}},
              {"yaw", atan2(front.y(), front.x())},
              {"clr", w.distance(o.pos, o.pos)},
              {"ms", ms}};
    if (!lidar)
      frame["depth"] = thumbnail(depth.depth_data);
    samples.emplace_back(std::move(frame));
  };
  for (; !success && !collided && o.sim_time < limit - 1e-10; ++o.step) {
    auto t = Clock::now();
    capture();
    render.push_back(elapsed(t));
    if (!o.step) {
      if (lidar)
        agent.policy->reset(scan);
      else
        imagePolicy->reset(depth);
    }
    t = Clock::now();
    auto u = lidar ? agent.policy->compute(scan) : imagePolicy->compute(depth);
    ms = elapsed(t);
    steps.push_back(ms);
    if (external)
      gpu.push_back(external->gpuMs);
    if (!u.valid || !u.des_pos.allFinite() || !u.des_vel.allFinite() || !u.des_acc.allFinite() ||
        !std::isfinite(u.des_yaw + u.des_yaw_dot)) {
      invalid = true;
      break;
    }
    if (opt.save && o.step % 5 == 0)
      sample();
    flight.control(u, o);
    for (int i = 0; i < 10 && o.sim_time < limit - 1e-10; i++) {
      double dt = std::min(.002, limit - o.sim_time);
      V p = o.pos, a = o.acc;
      double speed = o.vel.norm();
      flight.step(o, dt);
      o.sim_time = std::min(limit, ++tick * .002);
      speedIntegral += .5 * (speed + o.vel.norm()) * dt;
      accIntegral += .5 * (a.squaredNorm() + o.acc.squaredNorm()) * dt;
      path += (p - o.pos).norm();
      jerk += (a - o.acc).squaredNorm() / dt;
      vmax = std::max(vmax, o.vel.norm());
      amax = std::max(amax, o.acc.norm());
      minimum = std::min(minimum, w.distance(p, o.pos, minimum));
      collided = minimum <= o.robot_radius + 1e-10;
      double distance = (o.pos - goal).norm();
      closest = std::min(closest, distance);
      success = reached(collided, distance);
      if (collided || success)
        break;
    }
  }
  if (opt.save) {
    if (!lidar)
      capture();
    sample();
  }
  std::string reason = success ? "none" : invalid ? "invalid_output" : "timeout";
  if (collided)
    reason = collisionReason(o.pos, w.size, o.robot_radius);
  Obj e = std::get<Obj>(s.data);
  std::string file = opt.save ? "trajectories/" + id + ".json" : "";
  Obj metrics{{"success", success},
              {"invalid", invalid},
              {"sensor_mode", opt.mode},
              {"policy", opt.policy},
              {"goal_radius", goalRadius},
              {"straight_dist_m", straight},
              {"avg_vel_m_s", o.sim_time ? speedIntegral / o.sim_time : 0.},
              {"eff_vel_m_s", o.sim_time ? straight / o.sim_time : 0.},
              {"norm_acc", accIntegral / std::max(path, 1e-6)},
              {"norm_jerk", jerk / std::max(path, 1e-6)},
              {"min_dist_goal_m", closest},
              {"collided", collided},
              {"timeout", reason == "timeout"},
              {"fail_reason", reason},
              {"fail_pos", o.pos},
              {"fail_vel", o.vel},
              {"fail_time_s", success ? 0 : o.sim_time},
              {"flight_time_s", o.sim_time},
              {"path_length_m", path},
              {"path_efficiency", straight ? path / straight : 1.},
              {"jerk_integral", jerk},
              {"max_vel", vmax},
              {"max_acc", amax},
              {"v_excess", std::max(0., vmax - o.v_max)},
              {"a_excess", std::max(0., amax - o.a_max)},
              {"min_clearance_m", minimum},
              {"final_dist_goal_m", (goal - o.pos).norm()},
              {"step_p50_ms", percentile(steps, .5)},
              {"step_p95_ms", percentile(steps, .95)},
              {"render_mean_ms", average(render)},
              {"render_p50_ms", percentile(render, .5)},
              {"render_p95_ms", percentile(render, .95)},
              {"gpu_mean_ms", average(gpu)},
              {"gpu_p95_ms", percentile(gpu, .95)},
              {"steps", int(steps.size())},
              {"trajectory_file", file},
              {"voxel_hash", w.fingerprint},
              {"occupied", w.count}};
  for (auto &[key, value] : metrics)
    e[key] = std::move(value);
  if (lidar) {
    e["sensing_radius"] = scan.sensing_radius;
    e["grid_resolution"] = .15;
  } else
    e["depth_fps"] = 50;
  if (opt.save) {
    Obj tr = e;
    auto ids = w.preview(o.pos);
    if (lidar) {
      sensor.addObserved(ids);
      sensor.exportHits(ids, tr);
    } else {
      tr["sensing_radius"] = 20.;
      tr["depth_size"] = Arr{36, 20};
    }
    tr["samples"] = std::move(samples);
    Arr preview;
    for (int cell : ids)
      preview.emplace_back(w.center(cell));
    tr["obstacles_xyz"] = std::move(preview);
    Json(std::move(tr)).save(opt.out + "/" + file, 10);
  }
  return e;
}
Obj aggregate(const Arr &rows) {
  int n = rows.size();
  Obj a{{"total", n}};
  auto sum = [&](std::string key) {
    double v = 0;
    for (auto &r : rows)
      v += r[key].num();
    return v;
  };
  for (auto key : {"success", "collided", "timeout", "invalid"})
    a[key] = sum(key);
  a["success_rate"] = sum("success") / n;
  int violation = 0;
  for (auto &r : rows)
    violation += r["v_excess"].num() > 0 || r["a_excess"].num() > 0;
  a["kino_violation_rate"] = double(violation) / n;
  for (auto key : {"flight_time_s", "path_length_m", "jerk_integral", "step_p50_ms", "step_p95_ms",
                   "render_mean_ms", "gpu_mean_ms"})
    a[std::string("mean_") + key] = sum(key) / n;
  return a;
}
int main(int argc, char **argv) try {
  Options opt;
  for (int i = 1; i < argc; i++) {
    std::string k = argv[i];
    if (k == "--self-test") {
      selfTest();
      return 0;
    }
    if (k == "--check-connectivity") {
      opt.check = true;
      continue;
    }
    if (++i == argc)
      throw std::runtime_error("Missing value " + k);
    std::string v = argv[i];
    if (k == "--mode")
      opt.mode = v;
    else if (k == "--suite")
      opt.suite = v;
    else if (k == "--policy")
      opt.policy = v;
    else if (k == "--out-dir")
      opt.out = v;
    else if (k == "--external-cmd")
      opt.cmd = v;
    else if (k == "--limit")
      opt.limit = std::stoi(v);
    else if (k == "--jobs")
      opt.jobs = std::stoi(v);
    else if (k == "--render-threads")
      opt.threads = std::stoi(v);
    else if (k == "--save-trajectories" && (v == "0" || v == "1"))
      opt.save = std::stoi(v) != 0;
    else
      throw std::runtime_error("Unknown option " + k);
  }
  if (opt.policy == "ego_planner")
    opt.policy = "ego";
  if (opt.policy == "yopo")
    opt.policy = "external";
  if (opt.jobs < 1 || opt.jobs > 32 || opt.threads < 0 || opt.threads > 64 || opt.suite.empty() ||
      opt.out.empty() || opt.limit < -1 ||
      (!opt.check &&
       ((opt.mode != "lidar" && opt.mode != "depth") || opt.policy.empty() ||
        (opt.policy == "external" && (opt.jobs != 1 || opt.mode != "depth" || opt.cmd.empty())))))
    throw std::runtime_error(
        "Use --suite FILE --out-dir DIR with --check-connectivity or "
        "--mode lidar|depth --policy NAME (external requires --external-cmd and --jobs 1)");
  std::ifstream in(opt.suite);
  if (!in)
    throw std::runtime_error("Cannot read " + opt.suite);
  auto suite = Json::parse(in);
  in >> std::ws;
  if (!in.eof())
    throw std::runtime_error("Trailing JSON input");
  std::string split = suite.has("suite")        ? suite["suite"].str()
                      : suite.has("suite_name") ? suite["suite_name"].str()
                                                : fs::path(opt.suite).stem().string();
  Arr scenarios = suite["scenarios"].arr();
  if (opt.limit >= 0 && opt.limit < int(scenarios.size()))
    scenarios.resize(opt.limit);
  if (scenarios.empty())
    throw std::runtime_error("Empty suite");
  std::set<std::string> ids;
  for (auto &s : scenarios) {
    auto &fields = std::get<Obj>(s.data);
    fields.emplace("split", split);
    fields.emplace("resolution", .1);
    fields.emplace("map_size", V(60, 60, 15));
    fields.emplace("robot_radius", .25);
    fields.emplace("density", 1.);
    auto id = s["id"].str();
    if (id.empty() || id.find('/') != std::string::npos || id.find('\0') != std::string::npos ||
        !ids.insert(id).second)
      throw std::runtime_error("Invalid or duplicate scenario id");
  }
  fs::create_directories(opt.out);
  if (!opt.check && opt.save)
    fs::create_directories(opt.out + "/trajectories");
  std::unique_ptr<External> external;
  if (!opt.check && opt.policy == "external")
    external = std::make_unique<External>(opt.cmd);
  if (!opt.threads)
    opt.threads = std::clamp(int(std::thread::hardware_concurrency()) / opt.jobs, 1, 16);
  if (opt.check || opt.mode == "lidar")
    opt.threads = 1;
  opt.jobs = std::min(opt.jobs, int(scenarios.size()));
  Arr results(scenarios.size());
  std::atomic<int> next{0};
  std::mutex print;
  auto work = [&] {
    Camera camera(opt.check ? 1 : opt.threads);
    for (;;) {
      size_t i = next++;
      if (i >= scenarios.size())
        return;
      auto &r = results[i];
      r = episode(scenarios[i], opt, camera, external.get());
      std::lock_guard<std::mutex> guard(print);
      std::cout << r["id"].str() << " " << r["voxel_hash"].str();
      if (!opt.check)
        std::cout << " " << r["fail_reason"].str() << " t=" << r["flight_time_s"].num()
                  << " dist=" << r["final_dist_goal_m"].num()
                  << " render=" << r["render_mean_ms"].num() << " GPU=" << r["gpu_mean_ms"].num();
      std::cout << std::endl;
    }
  };
  std::vector<std::future<void>> jobs;
  for (int j = 1; j < opt.jobs; j++)
    jobs.push_back(std::async(std::launch::async, work));
  work();
  for (auto &job : jobs)
    job.get();
  if (opt.check) {
    Json(std::move(results)).save(opt.out + "/connectivity.json");
    return 0;
  }
  Json(Obj{{"suite", split}, {"scenarios", scenarios}}).save(opt.out + "/suite.json");
  Obj a = aggregate(results);
  Json(a).write(std::cout);
  std::cout << std::endl;
  Json(Obj{{"suite", split},
           {"policy", opt.policy},
           {"sensor_mode", opt.mode},
           {"render_threads", opt.threads},
           {"aggregate", a},
           {"episodes", std::move(results)}})
      .save(opt.out + "/summary.json");
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << std::endl;
  return 1;
}
