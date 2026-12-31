#include "race.hpp"
#include <chrono>
#include <iostream>
#include <memory>
#include <functional>
namespace racing {
using Actor = std::function<Action(const Observation &)>;
}
#ifdef POLICY_HEADER
#include POLICY_HEADER
#else
#include "candidate.hpp"
#endif
namespace racing {
using Clock = std::chrono::steady_clock;
#ifdef REFERENCE_TEST
extern "C" void M16(const float *, float *);
#endif
#ifndef POLICY_HEADER
Actor makeActor(const std::string &name) {
#ifdef REFERENCE_TEST
  if (name == "reference")
    return [](const Observation &o) {
      Action u;
      M16(o.data(), u.data());
      return u;
    };
#endif
  if (name != "hl")
    throw std::runtime_error("Expected --policy hl");
  return Policy{};
}
#endif
template <typename T> Json array(const T &x) {
  Json::Arr a;
  for (auto v : x)
    a.emplace_back(double(v));
  return a;
}
std::array<float, 17> pack(const State &s) {
  return {s.x.x(),     s.x.y(),     s.x.z(),     s.v.x(),     s.v.y(),     s.v.z(),
          s.q.w(),     s.q.x(),     s.q.y(),     s.q.z(),     s.rates.x(), s.rates.y(),
          s.rates.z(), s.motors[0], s.motors[1], s.motors[2], s.motors[3]};
}
bool valid(const Action &u) {
  return std::all_of(u.begin(), u.end(),
                     [](float a) { return std::isfinite(a) && std::abs(a) <= 1; });
}
Json race(const Json &j, const std::string &name, std::ostream *trace, std::ostream *latency,
          bool upstream_z = false, bool upstream_arena = false) {
  auto c = load(j);
  c.upstream_z = upstream_z;
  c.upstream_arena = upstream_arena;
  State s = c.start;
  auto policy = makeActor(name);
  int k = 0, invalid = 0, saturation = 0;
  size_t passed = 0;
  std::vector<int> crossings;
  std::vector<double> times;
  std::string reason = "timeout";
  double peak = 0, speed = 0, error = 0, margin = 1;
  while (k < c.steps) {
    size_t i = passed % c.gates.size();
    auto obs = observe(s, c, i);
    auto begin = Clock::now();
    Action u{};
    try {
      u = policy(obs);
    } catch (const std::runtime_error &) {
      reason = "policy_failure";
    }
    double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    times.push_back(ms);
    if (latency)
      *latency << ms << '\n';
    if (reason == "policy_failure")
      break;
    ++k;
    if (!valid(u)) {
      ++invalid;
      reason = "invalid_action";
      break;
    }
    for (auto a : u)
      saturation += std::abs(a) >= .99999f;
    State n = advance(s, u, c.params);
    auto v = judge(c, i, s, n);
    if (v.pass) {
      ++passed;
      crossings.push_back(k);
      error += v.error;
      margin = std::min(margin, double(v.margin));
    }
    // Pause-on-collision keeps the previous state, including at timeout.
    if (!v.failure && k < c.steps)
      s = n;
    speed += s.v.norm();
    peak = std::max(peak, double(s.v.norm()));
    if (trace) {
      for (auto a : pack(s))
        *trace << a << ' ';
      *trace << passed % c.gates.size();
      for (auto a : obs)
        *trace << ' ' << a;
      for (auto a : u)
        *trace << ' ' << a;
      *trace << '\n';
    }
    if (v.failure) {
      reason = v.failure;
      break;
    }
    if (passed == c.laps * c.gates.size()) {
      reason = "finish";
      break;
    }
  }
  std::sort(times.begin(), times.end());
  auto percentile = [&](double p) { return times[std::ceil(p * times.size()) - 1]; };
  return Json::Obj{
      {"seed", j["seed"]},
      {"slice", j["slice"]},
      {"method", name},
      {"reason", reason},
      {"success", reason == "finish"},
      {"steps", k},
      {"gates", int(passed)},
      {"crossings", array(crossings)},
      {"invalid_actions", invalid},
      {"terminal", array(pack(s))},
      {"standing_s", passed >= c.gates.size() ? Json(crossings[c.gates.size() - 1] * .01) : Json()},
      {"total_s", reason == "finish" ? Json(.01 * k) : Json()},
      {"avg_mps", speed / std::max(1, k)},
      {"peak_mps", peak},
      {"gate_error_m", passed ? Json(error / passed) : Json()},
      {"min_margin_m", passed ? Json(margin) : Json()},
      {"saturation", saturation / (4. * std::max(1, k))},
      {"p50_ms", percentile(.5)},
      {"p95_ms", percentile(.95)},
      {"p99_ms", percentile(.99)},
      {"max_ms", times.back()}};
}
#ifdef REFERENCE_TEST
#include "verification.hpp"
#endif
void tests() {
  int count = 0;
  auto check = [&](bool ok) {
    if (!ok)
      throw std::runtime_error("Test " + std::to_string(count + 1));
    ++count;
  };
  State s;
  s.x = V(5, -5, -1);
  Action off{-1, -1, -1, -1}, full{1, 1, 1, 1};
  auto next = advance(s, off, {});
  check(std::abs(next.v.z() - .0981f) < 1e-6f);
  check(std::abs(next.motors[0] + 1 - 341.75f / 4500) < 1e-6f);
  check(advance(s, full, {}).motors[0] > next.motors[0]);
  check(pack(advance(s, full, {})) == pack(advance(s, full, {})));
  check(valid(off) && valid(full) && !valid({0, 1.01f, 0, 0}) && !valid({NAN, 0, 0, 0}));
  Course c;
  c.gates.emplace_back(V(6, -5, -1), 0);
  c.gates.emplace_back(V(9, -5, -4), pi / 2);
  c.fit();
  auto o = observe(s, c, 0);
  check(o[0] == -1 && o[16] == 3 && o[18] == -3 && std::abs(o[19] - pi / 2) < 1e-6f);
  State n = s;
  n.x.x() = 6.1f;
  check(judge(c, 0, s, n).pass && !judge(c, 0, s, n).failure);
  check(!judge(c, 0, n, s).pass);
  n.x.x() = 6;
  check(!judge(c, 0, s, n).pass);
  n.x.y() = -4.6f;
  check(judge(c, 0, s, n).failure);
  n.x = V(9.5f, -5, -1);
  check(!judge(c, 0, n, n).failure);
  c.upstream_z = true;
  check(judge(c, 0, n, n).failure);
  n.x.z() = -4;
  check(!judge(c, 0, n, n).failure);
  c.upstream_z = false;
  check(judge(c, 0, n, n).failure);
  n.x = V(4, -6, .01f);
  s.x.z() = 0;
  n.v.z() = 2;
  check(!judge(c, 0, s, n).failure);
  n.v.z() = 2.1f;
  check(judge(c, 0, s, n).failure);
  s.x.z() = -1;
  n = s;
  n.rates.x() = 30;
  check(judge(c, 0, s, n).failure);
  check(std::abs(advance(n, off, {}).q.norm() - 1) < 1e-6f);
  n = s;
  n.x.z() = -18;
  check(!judge(c, 0, s, n).failure);
  n.x.z() = -18.01f;
  check(judge(c, 0, s, n).failure);
  n = s;
  n.x.x() = 96;
  check(judge(c, 0, s, n).failure);
  c.gates[1] = Gate(V(6, -5, -4), pi);
  n.x = V(6, -4.5f, -4);
  check(judge(c, 0, n, n).failure);
  n.x.y() = -5;
  check(!judge(c, 0, n, n).failure);
  for (int size = 6; size <= 16; ++size) {
    Json::Arr gates;
    for (int i = 0; i < size; ++i)
      gates.emplace_back(Json::Arr{1000 + i * 12, -800, -3, 0});
    for (int laps : {1, 3}) {
      Json j = Json::Obj{{"seed", 1}, {"slice", "test"}, {"rotation", 0}, {"gates", gates},
                         {"position", Json::Arr{994, -800, -3}}, {"velocity", Json::Arr{0, 0, 0}},
                         {"yaw", 0}, {"mass", 1}, {"thrust", 1}, {"lag", 1}, {"drag", 1},
                         {"wind", Json::Arr{0, 0, 0}}, {"steps", 9000}, {"laps", laps}};
      auto course = load(j);
      check(course.laps == laps && int(course.gates.size()) == size);
      check(course.lo.x() == 982 && course.hi.x() == 1018 + 12 * (size - 1));
      for (int k = 0; k < size * laps; ++k) {
        int i = k % size;
        s.x = course.gates[i].x - V(.1f, 0, 0);
        n.x = course.gates[i].x + V(.1f, 0, 0);
        auto verdict = judge(course, i, s, n);
        check(verdict.pass && !verdict.failure);
        check(observe(s, course, i)[16] == (i == size - 1 ? -12 * (size - 1) : 12));
      }
    }
  }
#ifdef REFERENCE_TEST
  verifyReference();
#endif
  std::cout << count << " racing checks passed\n";
}
} // namespace racing
int main(int argc, char **argv) try {
  std::string suite, policy = "hl", out, trace, latency;
  bool upstream_z = false, upstream_arena = false;
  int limit = 0;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--self-test") {
      racing::tests();
      return 0;
    }
    if (a == "--upstream-z-judge") {
      upstream_z = true;
      continue;
    }
#ifdef EVALUATOR
    if (a == "--upstream-arena") {
      upstream_arena = true;
      continue;
    }
#endif
    if (++i == argc)
      throw std::runtime_error("Missing argument");
    if (a == "--suite")
      suite = argv[i];
    else if (a == "--policy")
      policy = argv[i];
    else if (a == "--out")
      out = argv[i];
    else if (a == "--trace")
      trace = argv[i];
    else if (a == "--latency")
      latency = argv[i];
    else if (a == "--limit")
      limit = std::stoi(argv[i]);
    else
      throw std::runtime_error("Unknown argument " + a);
  }
  std::ifstream input(suite);
  if (!input)
    throw std::runtime_error("Provide readable --suite");
  auto data = Json::parse(input);
  Json::Arr rows;
  std::ofstream t, l;
  if (!trace.empty()) {
    t.exceptions(std::ios::failbit | std::ios::badbit);
    t.open(trace);
    t << std::setprecision(10);
  }
  if (!latency.empty()) {
    l.exceptions(std::ios::failbit | std::ios::badbit);
    l.open(latency);
  }
  for (auto &j : data["scenarios"].arr()) {
    rows.push_back(racing::race(j, policy, t.is_open() ? &t : nullptr, l.is_open() ? &l : nullptr,
                                upstream_z, upstream_arena));
    if (limit > 0 && int(rows.size()) >= limit)
      break;
  }
  if (out.empty()) {
    Json(rows).write(std::cout);
    std::cout << '\n';
  } else
    Json(rows).save(out);
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
