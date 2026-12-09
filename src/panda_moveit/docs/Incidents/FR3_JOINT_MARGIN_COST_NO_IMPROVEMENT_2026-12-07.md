# FR3: why joint costs did not improve the minimum joint margin

**Incident:** 2026-12-07 · **Updated:** 2026-12-09 · **Status:** Diagnosis; optimization changes remain unvalidated.

**Main reasons the minimum joint margin did not improve:**

1. **The worst first waypoint is fixed (reported local patch).** Its margin of **0.23125247 rad** caps the whole-path minimum; improving later waypoints cannot raise that bound.
2. **Costs only score the path (checked-in tracker).** They run after planning and retiming, so increasing weights does not update the joint configurations.
3. **The objective does not directly maximize the minimum.** `joint_cost` penalizes movement; the limit penalty is zero above **0.20 rad**; a lower average penalty can leave the worst point unchanged.
4. **The search and task constraints restrict alternatives.** The reported **0.15 rad** local radius may miss other IK configurations. Alternatives must preserve the TCP pose, collision clearance, continuity and **10 mm/s** process speed.

![Three redundant arm postures with identical link lengths, the same relative TCP position, and the same downward tool orientation.](figures/fr3_multiple_start_ik.png)

*Figure 1. Planar schematic: the arms are shown in translated coordinate frames. Colors distinguish IK alternatives, not measured margin rankings.*

## Four causes

For bounded joint $j$ at sample $k$, its distance to the nearer limit and the sampled path minimum are:

$$
d_{k,j}=\min(q_{k,j}-q_j^{\min},\ q_j^{\max}-q_{k,j}),
\qquad M=\min_{k,j}d_{k,j}.
$$

| # | Cause | Why the minimum can stay unchanged |
| --- | --- | --- |
| **1** | **Scoring without optimization** | `computeCartesianPath()` and `timeParameterize()` run before `scoreProcess()`, which logs `SCORING ONLY`. Weights change the reported score, without feeding back into IK or path selection. |
| **2** | **Movement cost is a different objective** | `joint_cost` penalizes $\sum_j w_j(q_{k,j}-q_{k-1,j})^2$. Small joint movements can occur close to a limit; they do not imply a large margin. |
| **3** | **The limit penalty becomes zero above its threshold** | `joint_limit_cost` uses $[\max(0,1-d_{k,j}/m_{\mathrm{desired}})]^2$. With the default $m_{\mathrm{desired}}=0.20$ rad, a path minimum of $0.23125247$ rad gives zero penalty at every sample. A larger weight still multiplies zero. |
| **4** | **An average penalty does not target the worst point** | The tracker averages the limit penalty over bounded joints and samples. An optimizer could lower that average by improving other points while leaving the minimum unchanged. |

**Read the right output:** `joint_margin` is the averaged, dimensionless penalty; `min_joint_margin_rad` is the smallest sampled distance in radians. `joint_cost_weight` scales movement, while `joint_limit_cost_weight` scales the limit penalty. Confirm the runtime threshold; an eight-decimal log can also round a tiny penalty to zero.

## Additional bottleneck in the local optimizer

The user reported a separate local patch that holds the first process configuration fixed at **0.23125247 rad**, with larger margins at every later point. Under those conditions:

$$
M\leq\min_j d_{0,j}=0.23125247\ \mathrm{rad}.
$$

Improving later points cannot lift this bound. A different IK solution for the first TCP pose requires a valid approach from the measured robot state; changing the first joint vector alone is insufficient.

![Illustrative before and after joint-margin profiles whose first waypoint remains locked at 0.23125247 rad, keeping both whole-path minima unchanged.](figures/fr3_locked_first_waypoint.png)

*Figure 2. Illustrative 112-point profiles; only the first-point margin is taken from the user-reported experiment.*

The reported **0.15 rad** per-joint search radius may miss other configurations. Pose, collision, continuity and rate constraints may also restrict improvement; the active constraint has not been identified. A reported candidate peaking at **5.551 mm/s**, with zero cruise duration, does not satisfy the **10 mm/s** process requirement.

![A limited local search region around the initial IK configuration and a separate region containing a possible better IK solution.](figures/fr3_local_search_limit.png)

*Figure 3. Conceptual search landscape; multiple starting IK solutions can explore beyond a restricted local neighborhood.*

These local settings and results are user-reported. The patch, complete logs and CSVs are absent from this incident and were not verified against the checked-in tracker.

## Required change and acceptance criteria

Use an active objective that targets the sampled worst margin:

$$
\max_{\{q_k\},t}t
\quad\text{subject to}\quad
q_j^{\min}+t\leq q_{k,j}\leq q_j^{\max}-t
\quad\forall k,j.
$$

1. Compare multiple starting IK solutions for the **same first TCP pose**, with validated approach motions.
2. Optimize complete paths while preserving the TCP positions and orientations within stated tolerances, collision clearance and joint continuity.
3. Retime each candidate; retain only those meeting joint-rate limits and **10 mm/s in a defined process window**, with a stated tolerance. Report acceleration and deceleration separately.
4. Select the feasible candidate with the largest minimum margin. Apply the same selection during execution-time replanning; an optimized preview alone is insufficient.

Evaluate the final retimed samples and measured Gazebo results separately. Record the worst sample/joint/bound, margin, pose error, clearance and process-speed error. A local solve need not find a global optimum. Moving the reference path tests a different task rather than proving improvement for the original path.

## Evidence and sources

Code checked at [3cb2b9a0aa11](https://github.com/ytang19-glitch/panda_franka_robot/commit/3cb2b9a0aa1170467dc1aa4e0a42d4b3513feaf1). This update changes documentation and illustrations; ROS/Gazebo was not rerun.

- [Planning and retiming](https://github.com/ytang19-glitch/panda_franka_robot/blob/3cb2b9a0aa1170467dc1aa4e0a42d4b3513feaf1/src/panda_moveit/src/reference_tracker.cpp#L288), [scoring](https://github.com/ytang19-glitch/panda_franka_robot/blob/3cb2b9a0aa1170467dc1aa4e0a42d4b3513feaf1/src/panda_moveit/src/reference_tracker.cpp#L346), and [execution-time replanning](https://github.com/ytang19-glitch/panda_franka_robot/blob/3cb2b9a0aa1170467dc1aa4e0a42d4b3513feaf1/src/panda_moveit/src/reference_tracker.cpp#L675).
- [Movement cost](../../src/cost_functions/joint_cost.cpp), [limit penalty](../../src/cost_functions/joint_limit_cost.cpp), [default threshold](../../config/cost_weights.yaml), and [surfacing weights](../../config/applications/surfacing.yaml).
- [Earlier scoring-only incident](iSSUE.md).
- Vector figures: [IK alternatives](figures/fr3_multiple_start_ik.svg), [locked first point](figures/fr3_locked_first_waypoint.svg), and [local search](figures/fr3_local_search_limit.svg). [Reproduce the illustrations](figures/plot_fr3_ik_illustrations.py).

<details>
<summary>Original user-supplied before/after plots</summary>

These plots are retained as the original observation; their full underlying data are not included here.

**Before applying the cost**

![Original joint-margin plot before applying the cost](https://github.com/user-attachments/assets/4af84f28-cc12-4775-b813-6aa43a5bcd46)

**After applying the cost**

![Original joint-margin plot after applying the cost](https://github.com/user-attachments/assets/37193022-72b7-4c67-a400-a8b3146bd7ea)

</details>
