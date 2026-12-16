#pragma once

#include "panda_moveit/joint_margin_optimizer.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <cstddef>
#include <cstdint>
#include <string>

namespace panda_moveit
{
struct JointMarginIKOptions
{
  JointMarginOptions objective;
  std::size_t attempts = 24;
  std::size_t max_candidates = 8;
  double ik_timeout_s = 0.01;
  double seed_span_rad = 0.30;
  double budget_s = 15.0;
  std::uint32_t seed = 42;
};

// Changes positions before retiming. Each target is the original waypoint's FK
// pose in the model frame; the first joint state stays exactly fixed. A failure
// to find an improvement leaves the caller's trajectory untouched.
JointMarginResult improveJointMarginIK(robot_trajectory::RobotTrajectory& trajectory,
  const planning_scene::PlanningScene& scene, const std::string& tcp_link,
  const Configuration& joint_weights, const JointMarginIKOptions& options);
}  // namespace panda_moveit
