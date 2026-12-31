// ROS-free front end to Fast-Racing's original CPU SE3GCOPTER.
// No global route, simulator state or timing information enters this adapter.
#include "interface.hpp"
#include <functional>
#include <memory>
#include <stdexcept>
#include <Eigen/Geometry>
#include <se3gcopter/se3gcopter_cpu.hpp>

namespace racing {
namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Rot = Eigen::AngleAxisd;
Vec up(Vec v) { return {v.x(), -v.y(), -v.z()}; }

// Convert a directed free-space box into the planner's (normal, point) columns.
Eigen::MatrixXd box(Vec a, Vec b) {
  Vec x = (b - a).normalized(), y = x.unitOrthogonal(), z = x.cross(y);
  Eigen::MatrixXd H(6, 6);
  H.col(0) << -x, a - .95 * x;
  H.col(1) << x, b + .95 * x;
  H.col(2) << -y, a - 4 * y;
  H.col(3) << y, a + 4 * y;
  H.col(4) << -z, a - 4 * z;
  H.col(5) << z, a + 4 * z;
  return H;
}
class Tracker {
  Trajectory trajectory;
  double t = 0, duration = 0;
  Vec predicted = Vec::Zero();
  Mat start = Mat::Zero(), finish = Mat::Zero();
  void plan(Vec p, Vec v, Vec next) {
    // Prescribe a forward tangent at the current gate. Keep a shorter
    // stopping distance for a reversal or a vertically stacked pair.
    Vec incoming = (-p).normalized();
    Vec outgoing = next.normalized();
    Vec tangent = Vec::UnitX() + .45 * (incoming + outgoing);
    tangent.z() = 0;
    double speed =
        std::min({10., 3.5 + .44 * next.head<2>().norm(), 3.5 + .44 * p.head<2>().norm()});
    if (incoming.x() < .25 || outgoing.x() < .25)
      speed = std::min(speed, 4.);
    start.col(0) = up(p);
    start.col(1) = up(v);
    finish.col(1) = up(speed * tangent.normalized());
    Vec mid = .5 * up(p);
    std::vector<Eigen::MatrixXd> corridors{box(up(p), mid), box(mid, Vec::Zero())};
    SE3GCOPTER opt;
    // MinCoPlan_CPU.cpp setup, moderncity_params.yaml, no parameter changes.
    if (!opt.setup(1000., 0., start, finish, corridors, INFINITY, 48, .5, .15, .08, 21., 5., 18.,
                   3.8, 9.81, Eigen::Vector4d(1.e7, 1.e4, 1.e4, 1.e4), true))
      throw std::runtime_error("Empty corridor intersection");
    double cost = opt.optimize(trajectory, 1.e-5);
    duration = trajectory.getTotalDuration();
    if (!(duration > 0) || !std::isfinite(cost))
      throw std::runtime_error("Planner failure");
    t = 0;
  }
  // Invert the nominal thrust / moment map with one Newton step per
  // iteration. The fourth row controls signed motor speed plus its lag term.
  static Action motors(double lift, Vec accel, const Observation &o) {
    using Four = Eigen::Vector4d;
    const Four signs(-1, 1, 1, -1);
    Four measured;
    for (int j = 0; j < 4; j++)
      measured[j] = 1500 * (1. + o[12 + j]);
    double spin = signs.dot(measured);
    double requested = (accel.z() + .000324 / .03 * spin) / (.00338 + .000324 / .03);
    Eigen::Matrix4d A;
    A << 1.55e-6, 1.55e-6, 1.55e-6, 1.55e-6, -4.99e-5, -3.78e-5, 4.82e-5, 3.83e-5, -2.05e-5,
        2.46e-5, -2.02e-5, 2.57e-5, 0, 0, 0, 0;
    Four w = Four::Constant(std::sqrt(lift / 6.2e-6));
    for (int k = 0; k < 3; k++) {
      A.row(3) = signs.cwiseQuotient(2 * w).transpose();
      Four sq =
          A.partialPivLu().solve(Four(lift, accel.x(), accel.y(), requested - .5 * signs.dot(w)));
      w = sq.cwiseMax(341.75 * 341.75).cwiseMin(3100. * 3100.).cwiseSqrt();
    }
    Action u;
    for (int j = 0; j < 4; j++) {
      double f = (w[j] - 341.75) / 2758.25;
      u[j] = std::clamp(std::sqrt(1 + 8 * f * f) - 2., -1., 1.);
    }
    return u;
  }

public:
  Action operator()(const Observation &o) {
    Vec p(o[0], o[1], o[2]), v(o[3], o[4], o[5]), omega(o[9], o[10], o[11]);
    if (duration == 0 || (p - predicted).norm() > .5)
      plan(p, v, Vec(o[16], o[17], o[18]));
    predicted = p + .01 * v;
    double at = std::min(t, duration);
    Vec vr = up(trajectory.getVel(at)), pr = up(trajectory.getPos(at)) + (t - at) * vr;
    Vec ar = up(trajectory.getAcc(at)), jr = up(trajectory.getJer(at));
    if (t > duration)
      jr.setZero();
    t += .01;
    Mat R = (Rot(o[8], Vec::UnitZ()) * Rot(o[7], Vec::UnitY()) * Rot(o[6], Vec::UnitX())).matrix();
    Vec vb = R.transpose() * v;
    double sum = 0;
    for (int i = 12; i < 16; i++)
      sum += 1500 * (1. + o[i]);
    Vec drag(-vb.x() * (5.37e-5 * sum + .0041 * std::abs(vb.x())),
             -vb.y() * (5.37e-5 * sum + .0151 * std::abs(vb.y())), 0.);
    Vec f = Vec(0, 0, 9.81) + R * drag - ar - 23 * (pr - p) - 8 * (vr - v);
    Vec z = f.normalized();
    Vec error = R.transpose() * (R.col(2).cross(z));
    Vec ff = R.transpose() * z.cross(-jr / std::max(4., f.norm()));
    Vec desired = 14. * error + ff;
    desired.z() = 0;
    Vec accel = 32. * (desired - omega);
    accel.z() = -5. * omega.z();
    accel -= Vec(-.89 * omega.y() * omega.z(), .96 * omega.x() * omega.z(),
                 -.34 * omega.x() * omega.y());
    double den = .012144375 * sum;
    double scale = 1 + 3.12514 * std::atan2(vb.z(), den) +
                   7.225 * std::atan2(vb.head<2>().squaredNorm(), den * den);
    double lift = (f.dot(R.col(2)) - .03 * jr.dot(R.col(2))) / std::max(.55, scale);
    return motors(std::clamp(lift, 4., 38.), accel, o);
  }
};
} // namespace
std::function<Action(const Observation &)> makeFast() {
  return [policy = std::make_shared<Tracker>()](const Observation &o) { return (*policy)(o); };
}
} // namespace racing
