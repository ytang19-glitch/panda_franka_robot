#pragma once

#include "panda_moveit/trajectory_optimizer.hpp"
#include <string>

namespace panda_moveit
{
struct JointMarginOptions
{
  double desired_margin = 0.20;       // Soft target, radians.
  double minimum_margin = 0.01;       // Required position-limit separation.
  double margin_weight = 5.0;
  double movement_weight = 1.0;
  double joint_step_scale = 0.10;
  double max_joint_step = 0.15;
};

struct JointMarginResult
{
  std::vector<Configuration> path;
  bool changed = false;
  double cost_before = 0.0;
  double cost_after = 0.0;
  double penalty_before = 0.0;
  double penalty_after = 0.0;
  double minimum_before = 0.0;
  double minimum_after = 0.0;
  double mean_before = 0.0;
  double mean_after = 0.0;
  std::string reason;
};

// Candidates must reach the corresponding baseline TCP pose. edge_valid must
// validate collision and Cartesian interpolation. The first state is anchored.
// An accepted path lowers the margin penalty and total graph objective,
// increases the mean of the waypoint minimum margins, and never lowers the
// minimum joint margin at a corresponding waypoint.
JointMarginResult selectJointMarginPath(
  const std::vector<Candidates>& candidates,
  const std::vector<Configuration>& baseline,
  const Configuration& lower, const Configuration& upper,
  const Configuration& joint_weights, const JointMarginOptions& options,
  const EdgeValid& edge_valid);

double minimumJointMargin(const Configuration& q,
  const Configuration& lower, const Configuration& upper);
}  // namespace panda_moveit
