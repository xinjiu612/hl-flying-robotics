#pragma once
#include <map>
namespace racing {
#ifndef WITH_FAST
extern "C" {
#define ACTOR(name) void name(const float *, float *);
ACTOR(M16) ACTOR(M17) ACTOR(M18) ACTOR(M19) ACTOR(M22) ACTOR(M23)
#undef ACTOR
}
#endif
#ifdef WITH_FAST
Actor makeFast();
#endif
Actor makeActor(const std::string &name) {
#ifdef WITH_FAST
  if (name == "Fast-Racing")
    return makeFast();
  throw std::invalid_argument("Expected Fast-Racing");
#else
  using Fn = void (*)(const float *, float *);
  static const std::map<std::string, Fn> table{{"M16", M16}, {"M17", M17}, {"M18", M18},
                                               {"M19", M19}, {"M22", M22}, {"M23", M23}};
  return [f = table.at(name)](const Observation &o) {
    Action u;
    f(o.data(), u.data());
    return u;
  };
#endif
}
} // namespace racing
