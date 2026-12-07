#include "panda_moveit/joint_margin_optimizer.hpp"
#include "panda_moveit/cost_functions.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace panda_moveit
{
double minimumJointMargin(const Configuration& q,
  const Configuration& lower, const Configuration& upper)
{
  if (q.size() == 0 || q.size() != lower.size() || q.size() != upper.size() ||
      !q.allFinite() || !lower.allFinite() || !upper.allFinite() ||
      (lower.array() >= upper.array()).any())
    throw std::invalid_argument("Invalid joint-margin dimensions, values or bounds");
  return (q - lower).cwiseMin(upper - q).minCoeff();
}

JointMarginResult selectJointMarginPath(
  const std::vector<Candidates>& candidates,
  const std::vector<Configuration>& baseline,
  const Configuration& lower, const Configuration& upper,
  const Configuration& weights, const JointMarginOptions& o,
  const EdgeValid& edge_valid)
{
  if (baseline.size() < 2 || candidates.size() != baseline.size() || !edge_valid ||
      weights.size() != lower.size() || !weights.allFinite() ||
      (weights.array() < 0.0).any())
    throw std::invalid_argument("Invalid joint-margin graph or joint weights");
  for (double v : {o.desired_margin, o.joint_step_scale, o.max_joint_step})
    if (!std::isfinite(v) || v <= 0.0)
      throw std::invalid_argument("Joint-margin scales must be finite and positive");
  for (double v : {o.minimum_margin, o.margin_weight, o.movement_weight})
    if (!std::isfinite(v) || v < 0.0)
      throw std::invalid_argument("Joint-margin floor and weights must be nonnegative");

  std::vector<double> margins;
  for (const auto& q : baseline) {
    const double margin = minimumJointMargin(q, lower, upper);
    if (margin + 1e-10 < o.minimum_margin)
      throw std::runtime_error("Baseline is below the required joint margin; replan the approach/path");
    margins.push_back(margin);
  }
  const Configuration movement = weights *
    (o.movement_weight / (o.joint_step_scale * o.joint_step_scale));
  const auto penalty = [&](const Configuration& q) {
    return jointLimitCost(q, lower, upper, o.desired_margin) / q.size();
  };
  const StateCost local = [&](const Configuration& q) { return o.margin_weight * penalty(q); };
  const auto metrics = [&](const std::vector<Configuration>& path, double& cost,
                            double& sum_penalty, double& minimum, double& mean) {
    cost = sum_penalty = mean = 0.0;
    minimum = std::numeric_limits<double>::infinity();
    Configuration previous = baseline.front();
    for (const auto& q : path) {
      const double m = minimumJointMargin(q, lower, upper);
      minimum = std::min(minimum, m);
      mean += m;
      sum_penalty += penalty(q);
      cost += jointCost(q, previous, movement) + local(q);
      previous = q;
    }
    mean /= path.size();
  };
  JointMarginResult result;
  result.path = baseline;
  metrics(baseline, result.cost_before, result.penalty_before,
    result.minimum_before, result.mean_before);
  result.cost_after = result.cost_before;
  result.penalty_after = result.penalty_before;
  result.minimum_after = result.minimum_before;
  result.mean_after = result.mean_before;
  if (o.margin_weight == 0.0) {
    result.reason = "joint_limit_cost_weight is zero; original path retained";
    return result;
  }

  std::vector<Candidates> layers(baseline.size());
  layers.front().push_back(baseline.front());  // Never teleport from the approach endpoint.
  for (std::size_t k = 1; k < baseline.size(); ++k) {
    layers[k].push_back(baseline[k]);
    for (const auto& q : candidates[k]) {
      const double margin = minimumJointMargin(q, lower, upper);
      if (margin + 1e-10 < std::max(o.minimum_margin, margins[k])) continue;
      const bool duplicate = std::any_of(layers[k].begin(), layers[k].end(),
        [&](const Configuration& other) { return (q - other).lpNorm<Eigen::Infinity>() < 1e-7; });
      if (!duplicate) layers[k].push_back(q);
    }
  }
  const EdgeValid valid = [&](const Configuration& a, const Configuration& b) {
    return (a - b).lpNorm<Eigen::Infinity>() <= o.max_joint_step && edge_valid(a, b);
  };
  std::vector<Configuration> selected;
  try {
    selected = optimizeTrajectory(layers, baseline.front(), movement, valid, local);
  } catch (const std::runtime_error&) {
    result.reason = "no feasible candidate sequence; original path retained";
    return result;
  }
  double cost, sum_penalty, minimum, mean;
  metrics(selected, cost, sum_penalty, minimum, mean);
  const double tolerance = 1e-10 * std::max(1.0, result.cost_before);
  if (sum_penalty >= result.penalty_before - 1e-10 || cost >= result.cost_before - tolerance ||
      mean <= result.mean_before + 1e-10) {
    result.reason = "no lower-cost margin improvement found; original path retained";
    return result;
  }
  result.path = std::move(selected);
  result.changed = true;
  result.cost_after = cost;
  result.penalty_after = sum_penalty;
  result.minimum_after = minimum;
  result.mean_after = mean;
  result.reason = "lower-cost joint-margin candidate sequence selected";
  return result;
}
}  // namespace panda_moveit
