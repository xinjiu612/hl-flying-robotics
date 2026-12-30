#pragma once
#include "mixer.hpp"
#include "SO3Control.h"
#include "protocol/observations.hpp"

namespace sim {
class Flight {
  QuadrotorSimulator::Quadrotor q;
  SO3Control controller;
  Control last{};
  Command cmd{};

public:
  explicit Flight(const FlightState &init) {
    auto s = q.getState();
    s.x = init.pos;
    s.R = init.quat.toRotationMatrix();
    s.motor_rpm.setConstant(
        std::sqrt(q.getMass() * q.getGravity() / (4 * q.getPropellerThrustCoefficient())));
    q.setState(s);
    for (auto &rpm : last.rpm)
      rpm = s.motor_rpm[0];
    controller.setMass(q.getMass());
    controller.setGravity(q.getGravity());
  }
  void control(const ControlSetpoint &u, const FlightState &o) {
    controller.setPosition(o.pos);
    controller.setVelocity(o.vel);
    controller.setAcc(o.acc);
    // Nodelet reads gains/kx, gains/kv (defaults), not gains/pos, gains/vel.
    controller.calculateControl(u.des_pos, u.des_vel, u.des_acc, u.des_yaw, u.des_yaw_dot,
                                {5.7, 5.7, 6.2}, {3.4, 3.4, 4.0});
    auto r = controller.getComputedOrientation();
    cmd.qx = r.x();
    cmd.qy = r.y();
    cmd.qz = r.z();
    cmd.qw = r.w();
    for (int i = 0; i < 3; ++i) {
      cmd.force[i] = controller.getComputedForce()[i];
      cmd.kR[i] = 1.f;
      cmd.kOm[i] = i == 2 ? .1f : .07f;
    }
  }
  void step(FlightState &o, double dt) {
    auto rpm = getControl(q, cmd);
    for (int i = 0; i < 4; ++i)
      if (!std::isfinite(rpm.rpm[i]))
        rpm.rpm[i] = last.rpm[i];
    last = rpm;
    q.setInput(rpm.rpm[0], rpm.rpm[1], rpm.rpm[2], rpm.rpm[3]);
    q.step(dt);
    auto &s = q.getState();
    o.pos = s.x;
    o.vel = s.v;
    o.acc = q.getAcc();
    o.omega = s.omega;
    o.quat = s.R;
    o.quat.normalize();
  }
};
} // namespace sim
