#include "panda_moveit/motion_metrics.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <limits>

namespace ev = panda_moveit::evaluation;
void check(bool passed, const char* message) {
  if (!passed) throw std::runtime_error(message);
}
void near(double a, double b, const char* message) {
  check(std::abs(a - b) < 1e-8, message);
}
int main() {
  try {
    Eigen::MatrixXd j = Eigen::MatrixXd::Zero(6, 7);
    j.leftCols(6).setIdentity();
    Eigen::VectorXd dq = Eigen::VectorXd::Zero(7);
    dq[0] = 0.01; dq[5] = 0.20;
    const auto twist = ev::tcpMotion(j, dq);
    near(twist.linear.norm(), 0.01, "TCP speed");
    near(twist.angular.norm(), 0.20, "Angular speed");
    auto m = ev::scaledJacobianMetrics(j, 0.30);
    near(m.sigma_min, 0.30, "Scaled sigma min");
    near(m.sigma_max, 1.0, "Scaled sigma max");
    near(m.condition_number, 1.0 / 0.30, "Condition number");
    near(m.manipulability, 0.027, "Manipulability");
    j.row(5).setZero();
    m = ev::scaledJacobianMetrics(j, 0.30);
    near(m.sigma_min, 0.0, "Rank deficient sigma");
    check(std::isinf(m.condition_number), "Rank deficient condition");
    Eigen::VectorXd q(2), previous(2), lo(2), hi(2);
    q << 0.2, -0.5; previous << 0.1, -0.7; lo << -1, -1; hi << 1, 1;
    const auto d = ev::finiteDifference(q, previous, 0.1);
    near(d[0], 1.0, "Joint derivative 1"); near(d[1], 2.0, "Joint derivative 2");
    near(ev::minimumJointMargin(q, lo, hi), 0.5, "Joint margin");
    q[1] = -1.1;
    near(ev::minimumJointMargin(q, lo, hi), -0.1, "Out-of-bound margin");
    const Eigen::Quaterniond identity = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond negative = identity; negative.coeffs() *= -1;
    near(ev::rotationError(identity, negative), 0.0, "Quaternion sign equivalence");
    const double pi = std::acos(-1.0);
    const Eigen::Quaterniond flip(Eigen::AngleAxisd(pi, Eigen::Vector3d::UnitX()));
    near(ev::rotationError(identity, flip), pi, "180 degree rotation");
    std::vector<Eigen::Vector3d> line{{0,0,0},{1,0,0},{1,0,0}};
    near(ev::pathDistance(Eigen::Vector3d(0.5, 0.1, 0), line), 0.1, "Polyline distance");
    near(ev::pathDistance(Eigen::Vector3d(1.2, 0, 0), line), 0.2, "Endpoint distance");
    bool rejected = false;
    try { ev::finiteDifference(q, previous, 0.0); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Reject zero dt");
    std::cout << "PASS: TCP, joint, singularity and geometric path metrics\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n'; return 1;
  }
}
