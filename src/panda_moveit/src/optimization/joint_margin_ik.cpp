#include "panda_moveit/joint_margin_ik.hpp"
#include "panda_moveit/cost_functions.hpp"
#include <moveit/robot_state/robot_state.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <random>
#include <stdexcept>

namespace panda_moveit
{
namespace
{
struct BudgetExceeded : std::exception {};
}

JointMarginResult improveJointMarginIK(robot_trajectory::RobotTrajectory& trajectory,
  const planning_scene::PlanningScene& scene, const std::string& tcp_link,
  const Configuration& joint_weights, const JointMarginIKOptions& o)
{
  const auto model = trajectory.getRobotModel();
  const auto* group = trajectory.getGroup();
  const auto* link = model->getLinkModel(tcp_link);
  const std::size_t count = trajectory.getWayPointCount();
  if (!group || !link || model.get() != scene.getRobotModel().get() || count < 2 || count > 2000)
    throw std::invalid_argument("Joint-margin IK needs a matching scene/group/TCP and 2..2000 waypoints");
  if (o.attempts < 1 || o.attempts > 100 || o.max_candidates < 2 || o.max_candidates > 16)
    throw std::invalid_argument("Joint-margin IK attempts 1..100 and candidates 2..16 required");
  for (double v : {o.ik_timeout_s, o.seed_span_rad, o.budget_s})
    if (!std::isfinite(v) || v <= 0.0)
      throw std::invalid_argument("Invalid joint-margin IK sampling/time budget");
  if (o.ik_timeout_s > 0.1 || o.seed_span_rad > 1.0 || o.budget_s > 120.0 ||
      o.objective.max_joint_step > 0.5)
    throw std::invalid_argument("Joint-margin IK sampling/step limits exceeded");

  const auto& names = group->getVariableNames();
  if (names.size() != group->getActiveJointModels().size())
    throw std::invalid_argument("Joint-margin IK supports one-variable active joints only");
  Configuration lower(names.size()), upper(names.size());
  for (std::size_t j = 0; j < names.size(); ++j) {
    const auto& bounds = model->getVariableBounds(names[j]);
    if (!bounds.position_bounded_)
      throw std::invalid_argument("Joint-margin IK requires bounded joints: " + names[j]);
    lower[j] = bounds.min_position_;
    upper[j] = bounds.max_position_;
  }
  std::vector<Configuration> baseline;
  std::vector<Eigen::Isometry3d> targets;
  for (std::size_t k = 0; k < count; ++k) {
    moveit::core::RobotState state(trajectory.getWayPoint(k));
    state.update();
    Configuration q;
    state.copyJointGroupPositions(group, q);
    baseline.push_back(q);
    targets.push_back(state.getGlobalLinkTransform(link));
  }
  std::vector<Candidates> layers(count);
  // Also validates objective options/bounds and computes unchanged-path metrics.
  JointMarginResult unchanged = selectJointMarginPath(layers, baseline, lower, upper,
    joint_weights, o.objective, [](const Configuration&, const Configuration&) { return true; });
  if (o.objective.margin_weight == 0.0) return unchanged;
  if (!group->getSolverInstance())
    throw std::runtime_error("No IK solver loaded for joint-margin optimization");

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(o.budget_s);
  const auto check_budget = [&]() {
    if (std::chrono::steady_clock::now() >= deadline) throw BudgetExceeded{};
  };
  const auto state_valid = [&](moveit::core::RobotState& state) {
    state.update();
    Configuration q;
    state.copyJointGroupPositions(group, q);
    return q.allFinite() && state.satisfiesBounds() &&
      minimumJointMargin(q, lower, upper) + 1e-10 >= o.objective.minimum_margin &&
      !scene.isStateColliding(state);
  };

  try {
    if (!state_valid(trajectory.getFirstWayPoint()))
      throw std::runtime_error("Joint-margin IK start state is invalid or colliding");
    layers.front().push_back(baseline.front());
    std::mt19937 random(o.seed);
    std::uniform_real_distribution<double> noise(-o.seed_span_rad, o.seed_span_rad);
    for (std::size_t k = 1; k < count; ++k) {
      layers[k].push_back(baseline[k]);  // Preserve a route back to the original branch.
      const double original_margin = minimumJointMargin(baseline[k], lower, upper);
      const moveit::core::GroupStateValidityCallbackFn valid_ik =
        [&](moveit::core::RobotState* state, const moveit::core::JointModelGroup* jmg,
            const double* values) {
          check_budget();
          if (jmg != group) return false;
          state->setJointGroupPositions(group, values);
          if (!state_valid(*state)) return false;
          Configuration q;
          state->copyJointGroupPositions(group, q);
          const auto& actual = state->getGlobalLinkTransform(link);
          return minimumJointMargin(q, lower, upper) + 1e-10 >= original_margin &&
            (actual.translation()-targets[k].translation()).norm() <= 5e-5 &&
            Eigen::Quaterniond(actual.linear()).angularDistance(
              Eigen::Quaterniond(targets[k].linear())) <= 1e-3;
        };
      for (std::size_t attempt = 0; attempt < o.attempts; ++attempt) {
        check_budget();
        Configuration seed = baseline[k];
        if (attempt < layers[k-1].size())
          seed += layers[k-1][attempt] - baseline[k-1];
        else if (attempt == layers[k-1].size())
          seed = 0.75*seed + 0.25*(lower+upper)/2.0;
        else
          for (Eigen::Index j = 0; j < seed.size(); ++j) seed[j] += noise(random);
        for (Eigen::Index j = 0; j < seed.size(); ++j)
          seed[j] = std::clamp(seed[j], lower[j]+o.objective.minimum_margin,
            upper[j]-o.objective.minimum_margin);
        moveit::core::RobotState candidate(trajectory.getFirstWayPoint());
        candidate.setJointGroupPositions(group, seed);
        candidate.update();
        if (!candidate.setFromIK(group, targets[k], tcp_link, o.ik_timeout_s, valid_ik)) continue;
        candidate.update();
        // Recheck the returned state as well as the solver's callback.
        Configuration q;
        candidate.copyJointGroupPositions(group, q);
        if (!valid_ik(&candidate, group, q.data())) continue;
        const bool duplicate = std::any_of(layers[k].begin(), layers[k].end(),
          [&](const Configuration& other) { return (q-other).lpNorm<Eigen::Infinity>() < 1e-7; });
        if (!duplicate) layers[k].push_back(q);
      }
      std::stable_sort(layers[k].begin()+1, layers[k].end(),
        [&](const Configuration& a, const Configuration& b) {
          return jointLimitCost(a, lower, upper, o.objective.desired_margin) <
                 jointLimitCost(b, lower, upper, o.objective.desired_margin);
        });
      if (layers[k].size() > o.max_candidates) layers[k].resize(o.max_candidates);
    }
    if (std::all_of(layers.begin(), layers.end(), [](const Candidates& layer) {
          return layer.size() == 1;
        })) {
      unchanged.reason = "IK produced no distinct feasible candidates; original path retained";
      return unchanged;
    }
    const EdgeValid edge = [&](const Configuration& a, const Configuration& b) {
      check_budget();
      moveit::core::RobotState state(trajectory.getFirstWayPoint());
      state.setJointGroupPositions(group, a);
      state.update();
      const Eigen::Isometry3d from = state.getGlobalLinkTransform(link);
      state.setJointGroupPositions(group, b);
      state.update();
      const Eigen::Isometry3d to = state.getGlobalLinkTransform(link);
      const Eigen::Quaterniond rotation_from(from.linear()), rotation_to(to.linear());
      const int steps = std::max(1, static_cast<int>(std::ceil(
        (a-b).lpNorm<Eigen::Infinity>() / 0.01)));
      for (int i = 0; i <= steps; ++i) {
        check_budget();
        const double u = static_cast<double>(i)/steps;
        const Configuration q = (1.0-u)*a + u*b;
        state.setJointGroupPositions(group, q);
        if (!state_valid(state)) return false;
        const auto& actual = state.getGlobalLinkTransform(link);
        const Eigen::Vector3d expected = (1.0-u)*from.translation()+u*to.translation();
        if ((actual.translation()-expected).norm() > 0.001 ||
            Eigen::Quaterniond(actual.linear()).angularDistance(
              rotation_from.slerp(u, rotation_to)) > 0.005) return false;
      }
      return true;
    };
    auto result = selectJointMarginPath(layers, baseline, lower, upper,
      joint_weights, o.objective, edge);
    if (!result.changed) return result;
    robot_trajectory::RobotTrajectory selected(model, group);
    for (const auto& q : result.path) {
      moveit::core::RobotState state(trajectory.getFirstWayPoint());
      state.setJointGroupPositions(group, q);
      state.zeroVelocities();
      state.zeroAccelerations();
      state.update();
      selected.addSuffixWayPoint(state, 0.0);  // Caller must retime and validate.
    }
    trajectory.swap(selected);
    return result;
  } catch (const BudgetExceeded&) {
    unchanged.reason = "joint-margin IK time budget exhausted; original path retained";
    return unchanged;
  }
}
}  // namespace panda_moveit
