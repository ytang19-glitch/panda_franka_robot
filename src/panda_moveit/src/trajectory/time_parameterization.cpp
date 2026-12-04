#include "panda_moveit/reference_tracker.hpp"
#include "panda_moveit/tcp_speed_profile.hpp"
#include "panda_moveit/tcp_speed_timing.hpp"
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace panda_moveit
{
// Keep the existing TOTG entry point and its callers.
void timeParameterize(robot_trajectory::RobotTrajectory& t, double v, double a)
{
  if (!std::isfinite(v) || !std::isfinite(a) || !(v > 0 && v <= 1 && a > 0 && a <= 1))
    throw std::invalid_argument("Invalid scaling");
  trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.001);
  if (!timing.computeTimeStamps(t, v, a)) throw std::runtime_error("Retiming failed");
}

TcpSpeedReport timeParameterizeTcpSpeed(
  robot_trajectory::RobotTrajectory& t,
  const std::string& tcp_link,
  const TcpSpeedOptions& o)
{
  namespace detail = tcp_speed_detail;
  const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
  if (!positive(o.target_speed_m_s) || !positive(o.path_acceleration_m_s2) ||
      !positive(o.velocity_scaling) || o.velocity_scaling > 1.0 ||
      !positive(o.acceleration_scaling) || o.acceleration_scaling > 1.0 ||
      !positive(o.resample_step_m) || o.resample_step_m > 0.002 ||
      !positive(o.stop_corner_angle_rad) || o.stop_corner_angle_rad > 1.5707963267948966 ||
      !positive(o.speed_relative_tolerance) || o.speed_relative_tolerance > 0.1 ||
      !positive(o.path_tolerance_m) || o.path_tolerance_m > 0.001 ||
      !positive(o.orientation_tolerance_rad) || o.orientation_tolerance_rad > 0.02)
    throw std::invalid_argument("Invalid TCP speed options");

  const auto model = t.getRobotModel();
  const auto* group = t.getGroup();
  const auto* link = model->getLinkModel(tcp_link);
  if (!group || !link || t.getWayPointCount() < 2 || t.getWayPointCount() > 10000)
    throw std::invalid_argument("TCP timing requires a valid group/TCP and 2..10000 waypoints");
  const auto& names = group->getVariableNames();
  if (names.size() != group->getActiveJointModels().size())
    throw std::invalid_argument("TCP timing supports one-variable active joints only");

  std::vector<detail::Bounds> limits;
  for (const auto& name : names) {
    const auto& b = model->getVariableBounds(name);
    if (!b.position_bounded_ || !b.velocity_bounded_ || !b.acceleration_bounded_ ||
        !std::isfinite(b.min_position_) || !std::isfinite(b.max_position_) ||
        !std::isfinite(b.min_velocity_) || !std::isfinite(b.max_velocity_) ||
        !std::isfinite(b.min_acceleration_) || !std::isfinite(b.max_acceleration_) ||
        b.min_position_ >= b.max_position_ || b.min_velocity_ >= 0.0 || b.max_velocity_ <= 0.0 ||
        b.min_acceleration_ >= 0.0 || b.max_acceleration_ <= 0.0)
      throw std::runtime_error("Missing/invalid finite joint bounds: " + name);
    limits.push_back({b.min_position_, b.max_position_,
      b.min_velocity_ * o.velocity_scaling, b.max_velocity_ * o.velocity_scaling,
      b.min_acceleration_ * o.acceleration_scaling, b.max_acceleration_ * o.acceleration_scaling});
  }

  moveit::core::RobotState state(t.getFirstWayPoint());
  state.update();
  const Eigen::Quaterniond nominal(state.getGlobalLinkTransform(link).linear());
  const auto position = [&](const detail::Vector& q) {
    state.setJointGroupPositions(group, q);
    state.update();
    const auto pose = state.getGlobalLinkTransform(link);
    if (nominal.angularDistance(Eigen::Quaterniond(pose.linear())) > o.orientation_tolerance_rad)
      throw std::runtime_error("TCP timing requires fixed orientation within configured tolerance");
    const auto p = pose.translation();
    return detail::Position{p.x(), p.y(), p.z()};
  };

  std::vector<detail::Knot> original;
  for (std::size_t i = 0; i < t.getWayPointCount(); ++i) {
    detail::Vector q;
    t.getWayPoint(i).copyJointGroupPositions(group, q);
    for (const double value : q)
      if (!std::isfinite(value)) throw std::runtime_error("Nonfinite input joint position");
    const auto p = position(q);
    if (!original.empty() && detail::distance(original.back().p, p) <= 1e-9) {
      double difference = 0.0;
      for (std::size_t j = 0; j < q.size(); ++j)
        difference = std::max(difference, std::abs(q[j] - original.back().q[j]));
      if (difference > 1e-9)
        throw std::runtime_error("Zero TCP displacement with joint motion requires separate handling");
      continue;  // Remove exact consecutive duplicates only.
    }
    original.push_back({q, p, false});
  }
  if (original.size() < 2) throw std::runtime_error("Input has no translational motion");
  original.front().stop = original.back().stop = true;
  std::size_t stops = 0;
  for (std::size_t i = 1; i + 1 < original.size(); ++i) {
    double dot = 0.0;
    const double left = detail::distance(original[i - 1].p, original[i].p);
    const double right = detail::distance(original[i].p, original[i + 1].p);
    for (std::size_t j = 0; j < 3; ++j)
      dot += (original[i].p[j] - original[i - 1].p[j]) * (original[i + 1].p[j] - original[i].p[j]);
    if (std::acos(std::clamp(dot / (left * right), -1.0, 1.0)) >= o.stop_corner_angle_rad) {
      original[i].stop = true;
      ++stops;
    }
  }

  // Refine each original joint segment, keeping every original waypoint.
  // At least one interior knot per segment makes short stop-to-stop spans usable.
  std::vector<detail::Knot> dense{original.front()};
  for (std::size_t i = 1; i < original.size(); ++i) {
    double joint_delta = 0.0;
    for (std::size_t j = 0; j < names.size(); ++j)
      joint_delta = std::max(joint_delta, std::abs(original[i].q[j] - original[i - 1].q[j]));
    const double count = std::max({2.0,
      std::ceil(detail::distance(original[i - 1].p, original[i].p) / o.resample_step_m),
      std::ceil(joint_delta / 0.02)});
    if (!std::isfinite(count) || count > 10000.0 || dense.size() + count > 50000.0)
      throw std::runtime_error("TCP timing refinement too large; inspect input path");
    const auto pieces = static_cast<std::size_t>(count);
    for (std::size_t k = 1; k <= pieces; ++k) {
      const double u = static_cast<double>(k) / pieces;
      detail::Vector q(names.size());
      for (std::size_t j = 0; j < names.size(); ++j)
        q[j] = (1.0 - u) * original[i - 1].q[j] + u * original[i].q[j];
      const auto p = position(q);
      dense.push_back({std::move(q), p, k == pieces && original[i].stop});
    }
  }

  const auto evaluate = [&](const detail::Vector& q, const detail::Vector& velocity) {
    const auto p = position(q);
    Eigen::MatrixXd jacobian;
    if (!state.getJacobian(group, link, Eigen::Vector3d::Zero(), jacobian) ||
        jacobian.cols() != static_cast<Eigen::Index>(velocity.size()) || jacobian.rows() < 3)
      throw std::runtime_error("Unable to compute TCP Jacobian");
    Eigen::VectorXd qdot(velocity.size());
    for (std::size_t j = 0; j < velocity.size(); ++j) qdot[j] = velocity[j];
    return detail::Kinematics{p, (jacobian.topRows(3) * qdot).norm()};
  };

  std::string failure;
  for (int attempt = 0; attempt < 8; ++attempt) {
    // Retain the requested cruise speed. Only relax ramp acceleration on retries.
    const double path_accel = o.path_acceleration_m_s2 * std::pow(0.5, attempt);
    const auto profile = detail::buildProfile(dense, o.target_speed_m_s, path_accel);
    detail::Report report;
    try {
      report = detail::validateProfile(profile, limits, evaluate, o.target_speed_m_s,
        o.speed_relative_tolerance, o.path_tolerance_m);
    } catch (const std::runtime_error& e) {
      failure = e.what();
      continue;
    }
    robot_trajectory::RobotTrajectory candidate(model, group);
    for (std::size_t i = 0; i < profile.knots.size(); ++i) {
      moveit::core::RobotState waypoint(t.getFirstWayPoint());
      waypoint.setJointGroupPositions(group, profile.knots[i].q);
      waypoint.setJointGroupVelocities(group, profile.velocity[i]);
      waypoint.setJointGroupAccelerations(group, profile.acceleration[i]);
      waypoint.update();
      candidate.addSuffixWayPoint(waypoint, i == 0 ? 0.0 : profile.time[i] - profile.time[i - 1]);
    }
    // Atomic success: leave the caller's trajectory untouched on validation failure.
    t.swap(candidate);
    return {profile.time.back(), o.target_speed_m_s, report.peak_speed,
      report.cruise_duration, report.max_cruise_relative_error, path_accel, stops, report.samples};
  }
  throw std::runtime_error("TCP timing could not validate requested speed: " + failure);
}
}  // namespace panda_moveit
