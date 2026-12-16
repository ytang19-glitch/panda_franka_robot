#pragma once
#include <string>
#include <vector>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
namespace panda_moveit {
void validateTiming(const moveit_msgs::msg::RobotTrajectory&, const std::string&);
void timeParameterize(robot_trajectory::RobotTrajectory&, double velocity, double acceleration);
// Discrete preflight for position-controller trajectories with quintic interpolation.
// Not a continuous collision or real-time safety guarantee.
void validateExecutionSamples(const planning_scene::PlanningScene& scene,
  const moveit_msgs::msg::RobotTrajectory& trajectory,
  const std::string& group, const std::string& tcp, const std::string& frame,
  const std::vector<geometry_msgs::msg::Pose>& reference,
  double position_tolerance, double orientation_tolerance, double minimum_joint_margin = 0.0);
}
