#include "panda_moveit/motion_metrics.hpp"
#include <cmath>
#include <stdexcept>

namespace panda_moveit::evaluation {
JacobianMetrics scaledJacobianMetrics(const Eigen::MatrixXd& j, double length) {
  if (j.rows() != 6 || j.cols() == 0 || !j.allFinite() ||
      !std::isfinite(length) || length <= 0.0) {
    throw std::invalid_argument("Invalid Jacobian or characteristic length");
  }
  Eigen::MatrixXd scaled = j;
  scaled.bottomRows(3) *= length;
  return jacobianMetrics(scaled);  // Existing manipulability_cost.cpp.
}
}  // namespace panda_moveit::evaluation
