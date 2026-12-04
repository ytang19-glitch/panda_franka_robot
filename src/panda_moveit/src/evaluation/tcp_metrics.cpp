#include "panda_moveit/motion_metrics.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace panda_moveit::evaluation {
TcpMotion tcpMotion(const Eigen::MatrixXd& j, const Eigen::VectorXd& dq) {
  if (j.rows() != 6 || j.cols() != dq.size() || dq.size() == 0 ||
      !j.allFinite() || !dq.allFinite()) {
    throw std::invalid_argument("Invalid Jacobian or joint velocity");
  }
  const Eigen::Matrix<double, 6, 1> twist = j * dq;
  return {twist.head<3>(), twist.tail<3>()};
}

double positionError(const Eigen::Vector3d& actual, const Eigen::Vector3d& desired) {
  if (!actual.allFinite() || !desired.allFinite()) throw std::invalid_argument("Invalid position");
  return (actual - desired).norm();
}

double rotationError(const Eigen::Quaterniond& actual, const Eigen::Quaterniond& desired) {
  if (!actual.coeffs().allFinite() || !desired.coeffs().allFinite() ||
      actual.norm() < 1e-12 || desired.norm() < 1e-12) {
    throw std::invalid_argument("Invalid quaternion");
  }
  const double dot = std::abs(actual.normalized().dot(desired.normalized()));
  return 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
}

double pathDistance(const Eigen::Vector3d& p, const std::vector<Eigen::Vector3d>& path) {
  if (path.empty() || !p.allFinite()) throw std::invalid_argument("Invalid path or point");
  double best = positionError(p, path.front());
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Eigen::Vector3d a = path[i - 1];
    const Eigen::Vector3d b = path[i];
    if (!b.allFinite()) throw std::invalid_argument("Invalid waypoint");
    const Eigen::Vector3d d = b - a;
    const double l2 = d.squaredNorm();
    const double t = l2 > 1e-24 ? std::clamp((p - a).dot(d) / l2, 0.0, 1.0) : 0.0;
    best = std::min(best, (p - (a + t * d)).norm());
  }
  return best;
}
}  // namespace panda_moveit::evaluation
