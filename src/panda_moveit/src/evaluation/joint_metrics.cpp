#include "panda_moveit/motion_metrics.hpp"
#include <cmath>
#include <stdexcept>

namespace panda_moveit::evaluation {
Eigen::VectorXd finiteDifference(const Eigen::VectorXd& current,
                                 const Eigen::VectorXd& previous, double dt) {
  if (current.size() == 0 || current.size() != previous.size() ||
      !current.allFinite() || !previous.allFinite() || !std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("Invalid finite difference");
  }
  return (current - previous) / dt;
}

double minimumJointMargin(const Eigen::VectorXd& q, const Eigen::VectorXd& lo,
                          const Eigen::VectorXd& hi) {
  if (q.size() == 0 || q.size() != lo.size() || q.size() != hi.size() ||
      !q.allFinite() || !lo.allFinite() || !hi.allFinite() ||
      (lo.array() >= hi.array()).any()) {
    throw std::invalid_argument("Invalid joint bounds");
  }
  // Negative means a position is outside its model bounds; do not clamp it.
  return (q - lo).cwiseMin(hi - q).minCoeff();
}
}  // namespace panda_moveit::evaluation
