#pragma once

#include "panda_moveit/cost_functions.hpp"
#include <Eigen/Geometry>
#include <vector>

namespace panda_moveit::evaluation {
struct TcpMotion {
  Eigen::Vector3d linear;
  Eigen::Vector3d angular;
};
// Unscaled geometric Jacobian: linear rows first, angular rows last.
TcpMotion tcpMotion(const Eigen::MatrixXd& jacobian, const Eigen::VectorXd& dq);
double positionError(const Eigen::Vector3d& actual, const Eigen::Vector3d& desired);
double rotationError(const Eigen::Quaterniond& actual, const Eigen::Quaterniond& desired);
// Distance to the polyline, not a time-aligned tracking error.
double pathDistance(const Eigen::Vector3d& p, const std::vector<Eigen::Vector3d>& path);
Eigen::VectorXd finiteDifference(const Eigen::VectorXd& current,
                                 const Eigen::VectorXd& previous, double dt);
double minimumJointMargin(const Eigen::VectorXd& q, const Eigen::VectorXd& lo,
                          const Eigen::VectorXd& hi);
// Reuse the planning scorer's angular-row scaling and SVD metric convention.
JacobianMetrics scaledJacobianMetrics(const Eigen::MatrixXd& jacobian,
                                      double characteristic_length);
}  // namespace panda_moveit::evaluation
