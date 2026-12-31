#pragma once
#include "observations.hpp"
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cerrno>
#include <csignal>
#include <stdexcept>
namespace sim {
class External final : public Policy<DepthObservation> {
  int fd;
  pid_t pid;
  void transfer(void *buf, size_t bytes, bool send) {
    char *p = static_cast<char *>(buf);
    while (bytes) {
      auto n = send ? ::write(fd, p, bytes) : ::read(fd, p, bytes);
      if (n < 0 && errno == EINTR)
        continue;
      if (n <= 0)
        throw std::runtime_error("External policy disconnected");
      p += n;
      bytes -= n;
    }
  }

public:
  double gpuMs = 0;
  explicit External(std::string cmd) {
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, pair))
      throw std::runtime_error("socketpair failed");
    pid = fork();
    if (pid < 0) {
      close(pair[0]);
      close(pair[1]);
      throw std::runtime_error("fork failed");
    }
    if (!pid) {
      close(pair[0]);
      dup2(pair[1], 0);
      dup2(pair[1], 1);
      close(pair[1]);
      execl("/bin/sh", "sh", "-c", cmd.c_str(), (char *)nullptr);
      _exit(127);
    }
    signal(SIGPIPE, SIG_IGN);
    close(pair[1]);
    fd = pair[0];
  }
  External(const External &) = delete;
  External &operator=(const External &) = delete;
  ~External() override {
    close(fd);
    while (waitpid(pid, nullptr, 0) < 0 && errno == EINTR) {
    }
  }
  std::string name() const override { return "external"; }
  void reset(const DepthObservation &) override {}
  ControlSetpoint compute(const DepthObservation &o) override {
    double h[24] = {double(o.step), o.sim_time, o.v_max, o.a_max, o.robot_radius};
    std::copy_n(o.pos.data(), 3, h + 5);
    std::copy_n(o.vel.data(), 3, h + 8);
    std::copy_n(o.acc.data(), 3, h + 11);
    std::copy_n(o.quat.coeffs().data(), 4, h + 14);
    std::copy_n(o.omega.data(), 3, h + 18);
    std::copy_n(o.goal.data(), 3, h + 21);
    transfer(h, sizeof h, true);
    transfer(const_cast<float *>(o.depth_data), 160 * 90 * sizeof(float), true);
    double r[12];
    transfer(r, sizeof r, false);
    gpuMs = std::isfinite(r[11]) && r[11] >= 0 ? r[11] : 0.;
    return {{r[0], r[1], r[2]}, {r[3], r[4], r[5]}, {r[6], r[7], r[8]}, r[9], r[10], true};
  }
};
} // namespace sim
