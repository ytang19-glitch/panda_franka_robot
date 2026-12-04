#pragma once
#include "panda_moveit/reference_tracker.hpp"
#include "panda_moveit/tcp_speed_cost.hpp"
#include <functional>
namespace panda_moveit {
struct TcpTimingOptions {
  double target_m_s=0.01, start_fraction=0.1, end_fraction=0.9;
  double speed_weight=1.0, acceleration_weight=0.01;
  double velocity_scaling=0.1, acceleration_scaling=0.1;
  double minimum_joint_margin_rad=0.01;
};
struct TcpTimingResult {
  moveit_msgs::msg::RobotTrajectory trajectory;
  SpeedCost baseline{}, selected{};
  double baseline_objective=0, selected_objective=0;
  std::string candidate;
};
// FR3 single straight line, constant orientation only. No IK changes.
TcpTimingResult optimizeTcpTiming(const planning_scene::PlanningScene&,
  const moveit_msgs::msg::RobotTrajectory&,const std::string& group,
  const std::string& tcp,const std::string& frame,
  const std::vector<geometry_msgs::msg::Pose>& reference,const TcpTimingOptions&,
  double position_tolerance,double orientation_tolerance);
// Planned speed under the controller's quintic interpolation, not measured speed.
SpeedCost writeTcpSpeedReport(const planning_scene::PlanningScene&,
  const moveit_msgs::msg::RobotTrajectory&,const std::string& group,
  const std::string& tcp,const std::string& frame,
  const std::vector<geometry_msgs::msg::Pose>& reference,const TcpTimingOptions&,
  const std::string& csv);
}
