#include "panda_moveit/joint_margin_optimizer.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
void require(bool condition, const char* message)
{
  if (!condition) throw std::runtime_error(message);
}
}

int main()
{
  using namespace panda_moveit;
  Configuration lo = Configuration::Constant(2, -1.0);
  Configuration hi = Configuration::Constant(2, 1.0);
  Configuration weights = Configuration::Ones(2);
  // An analytic redundant task x=q0+q1. Both configurations at every layer
  // have exactly the same task value, so improvement cannot move the TCP task.
  const Configuration start = (Configuration(2) << 0.9, -0.7).finished();
  std::vector<Configuration> baseline{start};
  std::vector<Candidates> layers{{start}};
  for (int k = 1; k <= 6; ++k) {
    const double x = 0.2 + 0.02 * k;
    Configuration original = (Configuration(2) << 0.9, x - 0.9).finished();
    Configuration better = (Configuration(2) << 0.9 - 0.04*k, x - 0.9 + 0.04*k).finished();
    baseline.push_back(original);
    layers.push_back({original, better});
  }
  JointMarginOptions options;
  options.desired_margin = 0.4;
  options.minimum_margin = 0.05;
  options.margin_weight = 20.0;
  options.movement_weight = 0.01;
  const EdgeValid free = [](const Configuration&, const Configuration&) { return true; };
  auto result = selectJointMarginPath(layers, baseline, lo, hi, weights, options, free);
  require(result.changed, "margin cost did not change the selected trajectory");
  require((result.path.front()-start).norm() == 0.0, "approach join moved");
  require(result.penalty_after < result.penalty_before, "margin penalty did not decrease");
  require(result.cost_after < result.cost_before, "total objective did not decrease");
  require(result.mean_after > result.mean_before, "mean minimum margin did not improve");
  require(std::abs(result.minimum_after-result.minimum_before)<1e-12,
    "fixed-start worst margin should remain unchanged in this example");
  for (std::size_t k=0; k<baseline.size(); ++k) {
    require(std::abs(result.path[k].sum()-baseline[k].sum())<1e-12, "task pose changed");
    require(minimumJointMargin(result.path[k],lo,hi)+1e-12 >=
      minimumJointMargin(baseline[k],lo,hi), "a corresponding margin worsened");
  }
  options.margin_weight = 0.0;
  auto zero = selectJointMarginPath(layers, baseline, lo, hi, weights, options, free);
  require(!zero.changed, "zero margin weight changed the path");
  options.margin_weight = 20.0;
  const EdgeValid blocked = [](const Configuration&, const Configuration& q) {
    return q[0] >= 0.899;  // Model a collision blocking the alternative branch.
  };
  auto collision = selectJointMarginPath(layers, baseline, lo, hi, weights, options, blocked);
  require(!collision.changed, "selected a blocked candidate");
  options.max_joint_step = 0.025;
  auto jump = selectJointMarginPath(layers, baseline, lo, hi, weights, options, free);
  require(!jump.changed, "selected an unreachable joint jump");
  options.max_joint_step = 0.15;
  options.minimum_margin = 0.11;
  bool rejected = false;
  try { selectJointMarginPath(layers, baseline, lo, hi, weights, options, free); }
  catch (const std::runtime_error&) { rejected = true; }
  require(rejected, "accepted an initial state below the hard margin floor");
  options.minimum_margin = 0.05;
  options.desired_margin = 0.05;  // Entire baseline is already outside the hinge.
  auto inactive = selectJointMarginPath(layers, baseline, lo, hi, weights, options, free);
  require(!inactive.changed, "inactive hinge invented a margin improvement");
  // Improving only non-limiting joints must not be reported as an improvement
  // in the plotted minimum-margin metric. Task q1+q2 remains exactly 0.2.
  const Configuration base3 = (Configuration(3) << 0.9, 0.8, -0.6).finished();
  const Configuration other3 = (Configuration(3) << 0.9, 0.2, 0.0).finished();
  options.desired_margin = 0.4;
  options.movement_weight = 0.0;
  options.max_joint_step = 1.0;
  auto nonlimiting = selectJointMarginPath({{base3},{base3,other3}}, {base3,base3},
    Configuration::Constant(3,-1.0), Configuration::Constant(3,1.0),
    Configuration::Ones(3), options, free);
  require(!nonlimiting.changed, "claimed improvement without improving minimum margins");
  std::cout << "PASS: active cost changes a pose-equivalent path; fixed start, collision, "
               "jump, floor, inactive-hinge and minimum-margin acceptance checks\n";
}
