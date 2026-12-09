# FR3: why adding a surfacing cost did not improve the minimum joint margin

**Date:** 2026-12-07  
**Status:** Diagnosis documented; improving the minimum margin still requires an implemented and validated optimization change.


## Before application of cost function 
<img width="1440" height="720" alt="joint_margin" src="https://github.com/user-attachments/assets/4af84f28-cc12-4775-b813-6aa43a5bcd46" />


## After
<img width="1440" height="720" alt="joint_margin" src="https://github.com/user-attachments/assets/37193022-72b7-4c67-a400-a8b3146bd7ea" />

Adding a joint-limit cost does not by itself change the joint trajectory. In the checked-in tracker, it is evaluated **after planning and time parameterization**, so its weight affects the reported score. A second issue can explain the zero cost in the supplied log: the joint-margin penalty becomes zero at or above its desired-margin threshold.

For the user's locally modified optimizer, there is an additional bottleneck: **if the first process configuration is fixed and already has the smallest margin, improving later configurations cannot increase the minimum over the whole path.**

## Evidence and version scope

Repository behavior below was checked against [main at 27bc2452aec4](https://github.com/ytang19-glitch/panda_franka_robot/commit/27bc2452aec467b4382ef524120c0c074645623d). The numerical results and the local optimizer settings below were supplied by the user; their full logs, CSV files and local patch are not included in this incident. ROS/Gazebo was not rerun for this documentation update.


| Finding | Evidence / status |
| --- | --- |
| Costs are evaluated after the joint path is generated | Confirmed in the checked-in tracker; it explicitly logs `Application ... (SCORING ONLY)`. |
| Joint-margin penalty has a zero-cost region | Confirmed in `jointLimitCost()`; the checked-in desired margin is `0.20 rad`. |
| First process point has margin `0.23125247 rad`, all later point margins are larger, and the local optimizer leaves the first point unchanged | User-reported local result; the mathematical bound below applies under these conditions. |
| Local optimization uses waypoint soft-min and correction smoothness | User-reported local implementation; this optimizer is not present in the checked-in tracker inspected here. |
| Search stays within `0.15 rad` per joint of the original path and does not compare multiple starting IK solutions | User-reported local settings; not verified as defaults in the inspected repository code. |
| An improved-average-margin candidate peaks at `5.551 mm/s` and has zero cruise duration | User-reported result; this candidate does not satisfy the `10 mm/s` process-speed requirement. |
| Pose, collision, continuity or a particular joint blocks further improvement | Possible; identifying the active constraint requires candidate-level diagnostics. |

The repository's scoring-only behavior and the reported local optimizer are different implementation stages. They should not be described as one verified execution trace.

## 1. Scoring after planning cannot select a better joint path

The checked-in tracker runs:

1. `computeCartesianPath()` generates the joint trajectory.
2. `timeParameterize()` produces the timed trajectory.
3. `scoreProcess()` calculates costs, prints metrics and writes the CSV.

`scoreProcess()` contains the comment:

> This is a diagnostic, NOT a modification to MoveIt's optimization objective.

The score is not fed back into IK or joint-path selection. Increasing `joint_limit_cost_weight` therefore cannot change the planned joint configurations through this code path. A nonzero cost can change the reported total; a zero cost contributes zero regardless of its weight.

The repository also contains `weightedIK()` and `optimizeTrajectory()` helpers, but this tracker does not call them. The latter minimizes an additive cost over supplied candidate layers; its presence does not establish an active maximum-minimum-margin optimizer.

Also distinguish the parameters: in the tracker, `joint_cost_weight` scales joint movement between samples, while `joint_limit_cost_weight` scales the joint-limit penalty.

## 2. Why `Surfacing terms: joint_margin=0.00000000` is expected

For bounded joint $j$ at sample $k$, define its distance to the nearer position limit:

$$
d_{k,j}=\min(q_{k,j}-q_j^{\min},\ q_j^{\max}-q_{k,j}).
$$

The configuration margin and sampled path minimum are:

$$
m(q_k)=\min_j d_{k,j}, \qquad M_{\mathrm{path}}=\min_k m(q_k).
$$

These metrics have units of radians. The printed `Surfacing terms: joint_margin` is a **dimensionless, averaged penalty**, not the minimum distance itself. The checked-in implementation computes:

$$
C_{\mathrm{margin}}
=\frac{1}{NB}\sum_{k=0}^{N-1}\sum_{j=1}^{B}
\left[\max\left(0,1-\frac{d_{k,j}}{m_{\mathrm{desired}}}\right)\right]^2,
$$

where $N$ is the sample count and $B$ is the number of bounded joints.

The checked-in configuration sets `desired_joint_margin: 0.20`. If the runtime uses this threshold and the same samples and limits give:

$$
M_{\mathrm{path}}=0.23125247\ \mathrm{rad}>0.20\ \mathrm{rad},
$$

then every penalty term is exactly zero. Increasing the weight still gives:

$$
w_{\mathrm{margin}}\times 0=0.
$$

Even an active optimizer using this same penalty would receive no margin gradient within that zero-cost region. This cost expresses a preference to reach a threshold; it does not reward unlimited increases beyond the threshold.

| Output / parameter | Meaning |
| --- | --- |
| `Surfacing terms: joint_margin` / CSV `joint_margin` | Averaged dimensionless penalty; zero can mean all sampled joints meet the desired margin. |
| `min_joint_margin` / CSV `min_joint_margin_rad` | Smallest sampled distance to a bounded joint limit, in radians. |
| `desired_joint_margin` | Threshold used by this scoring penalty; `0.20 rad` in the checked-in defaults. |
| `joint_limit_cost_weight` | Multiplier on the penalty; it does not activate an optimizer. |
| `tcp_minimum_joint_margin_rad` in a local patch | A separate parameter whose effect must be checked in that patch; the inspected tracker does not read it. |

The eight-decimal log can also round a tiny nonzero penalty to zero. Check the runtime threshold and the higher-precision CSV before interpreting the display. A zero penalty alone says nothing about TCP-speed compliance or singularity avoidance.

## 3. A fixed worst first point caps the whole-path minimum

For any sampled process path:

$$
M_{\mathrm{path}}=\min_k m(q_k)\leq m(q_0).
$$

If $q_0$ is fixed with margin `0.23125247 rad`, no changes to later samples can produce a path minimum greater than `0.23125247 rad`. If every later sample remains above that value, the path minimum stays exactly unchanged.

For example:

| Sample | Baseline margin (rad) | Candidate margin (rad) |
| --- | ---: | ---: |
| Fixed first process point | 0.23125247 | 0.23125247 |
| Later point A | 0.250 | 0.300 |
| Later point B | 0.280 | 0.340 |
| **Path minimum** | **0.23125247** | **0.23125247** |

The average improves while the minimum does not. Larger weights and more iterations cannot remove a mathematical bound imposed by a fixed first point.

Here $q_0$ means the **first process configuration**. The measured home/start state is a separate state. A different IK solution for the first TCP pose can be considered, but the robot must reach it through a planned and validated approach. Replacing the trajectory's first joint vector without this transition is not a valid solution.

## 4. Lower total cost does not guarantee a larger minimum

A weighted sum can decrease through better smoothness, other samples, or other objectives while the bottleneck remains unchanged. Likewise, minimizing the sum of waypoint soft-min costs is not the same as maximizing the smallest margin over every sample and joint.

If improving this metric is the experiment's primary goal, a proposed formulation is:

$$
\begin{aligned}
\max_{\{q_k\},\,t}\quad &t\\
\text{subject to}\quad
&q_j^{\min}+t\leq q_{k,j}\leq q_j^{\max}-t
\quad \forall k,j,\\
&FK(q_k)=T_{\mathrm{ref},k},
\end{aligned}
$$

with pose tolerances, collision, continuity and timing constraints included in the actual implementation. This directly targets the sampled bottleneck. It still cannot exceed the fixed-first-point bound, and a local solve need not find a global optimum.

## 5. Local search and task constraints can limit improvement

A per-joint search radius of `0.15 rad` restricts exploration to the neighborhood of the supplied path. It can miss other redundant IK configurations for the same TCP poses. This is a search limitation, not proof that a better feasible path exists.

The [MoveIt pick_ik documentation](https://moveit.picknik.ai/main/doc/how_to_guides/pick_ik/pick_ik_tutorial.html#parameter-description) distinguishes local gradient descent from global exploration and notes the extra performance cost of global mode. That documentation does not establish which solver or settings were used in the user's local experiment.

For this task, compare multiple **starting IK solutions for the same first TCP pose**, propagate each into a complete continuous path, and evaluate the complete candidates. Maximizing only the first-point margin is insufficient: a later sample may become the new bottleneck.

Fixed TCP position and orientation, collisions, joint limits, continuity and joint-rate limits reduce the usable redundancy. Record the worst sample, joint name and nearer bound to identify what actually prevents improvement.

## 6. A better-margin candidate must also meet the process speed

The user's candidate with peak TCP speed `5.551 mm/s` and zero cruise duration does not demonstrate improvement under the required `10 mm/s` process condition. Its geometry may improve an average margin, but its timing fails the experiment.

Changing redundant joint posture can change the joint velocities and accelerations required along the same TCP path. Every candidate therefore needs retiming and speed validation. Compare margin only among candidates that satisfy the same pose, collision, continuity and process-speed criteria.

Use a defined process window and a stated speed tolerance; report acceleration and deceleration separately. Do not count slower motion as a successful result for the `10 mm/s` comparison.

## Recommended implementation and validation

These are next steps, not fixes implemented by this incident:

1. Connect the margin objective to IK/path generation **before retiming**, and log whether optimization actually ran.
2. Include alternative first-process IK configurations, with a valid approach from the measured start state.
3. Generate complete candidates for the unchanged TCP path and orientation. Optimize/rank their whole-path minimum margin.
4. Retime each candidate and reject those that fail the `10 mm/s` process-speed criterion or the other validity checks.
5. Select the largest minimum margin among the valid candidates. Report a tie or no feasible improvement when appropriate.
6. Integrate the same selection into execution-time replanning. The checked-in tracker replans from the measured process start, so an optimized preview alone does not establish that the executed path is optimized.

For each comparison, retain the source revision, runtime parameters, initial state, reference path, collision scene and candidate count. Report the minimum and average margins, worst sample/joint/bound, maximum pose errors, completion, clearance, maximum joint increment, process-speed error and cruise duration. Evaluate the final retimed path and compare measured Gazebo results separately.

Changing the reference position can test a different workspace scenario. It does not prove improvement for the original TCP path. A successful unchanged-path result requires a strictly larger minimum margin, beyond the chosen numerical tolerance, while preserving the same task constraints.

## Source references

- [Tracker: planning and retiming](https://github.com/ytang19-glitch/panda_franka_robot/blob/27bc2452aec467b4382ef524120c0c074645623d/src/panda_moveit/src/reference_tracker.cpp#L270-L331)
- [Tracker: scoring, penalty and metric outputs](https://github.com/ytang19-glitch/panda_franka_robot/blob/27bc2452aec467b4382ef524120c0c074645623d/src/panda_moveit/src/reference_tracker.cpp#L346-L490)
- [Tracker: execution-time replanning](https://github.com/ytang19-glitch/panda_franka_robot/blob/27bc2452aec467b4382ef524120c0c074645623d/src/panda_moveit/src/reference_tracker.cpp#L675-L688)
- [Joint-limit penalty implementation](../../src/cost_functions/joint_limit_cost.cpp)
- [Default margin threshold](../../config/cost_weights.yaml) and [surfacing weights](../../config/applications/surfacing.yaml)
- [Candidate-path helper](../../src/optimization/trajectory_optimizer.cpp) and [IK selection helper](../../src/optimization/weighted_ik.cpp)
- [Earlier scoring-only incident](iSSUE.md)
