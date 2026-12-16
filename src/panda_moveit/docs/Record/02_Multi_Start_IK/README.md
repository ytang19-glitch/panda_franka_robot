# Comparison 2 · Single-start vs. multi-start IK for joint margin

[Record index](../README.md) · [Singularity comparison](../03_Singularity_Avoidance/README.md)

## What is joint margin?

**Joint margin is the remaining angular distance from a robot joint's current position to its nearest joint-position limit.** It measures how much room the joint has before reaching either end of its allowed range.

### Intuition: one revolute joint

Suppose a hypothetical joint can rotate between −90° and +90°. These numbers are illustrative, not the FR3's actual joint limits.

![Robot-arm illustration of a centered revolute joint with 90-degree margin versus a joint near its upper limit with 10-degree margin](figures/joint_margin_robot.svg)

*Illustration: the same hypothetical robot joint at 0° and +80°. The colored arcs indicate angular distance to the nearest position limit; the geometry and limits are illustrative, not the actual FR3.*

| Joint angle | Distance to lower limit | Distance to upper limit | Joint margin |
| ---: | ---: | ---: | ---: |
| 0° | 90° | 90° | **90° (1.571 rad)** |
| 80° | 170° | 10° | **10° (0.175 rad)** |
| 90° | 180° | 0° | **0° — at the limit** |

A large margin means more available joint-position range in both directions. A small margin means that even a modest motion toward the closest limit may exhaust that range.

### Mathematical definition

For bounded joint $j$, with current angle $q_j$ and lower and upper limits $q_j^{\min},q_j^{\max}$:

$$
d_j(q_j)=\min\left(q_j-q_j^{\min},\;q_j^{\max}-q_j\right).
$$

All quantities are expressed in radians in the experiments. A positive margin denotes a joint inside its configured position limits; zero means it is at a limit; a negative margin indicates a violation.

For a robot configuration $q$ with bounded joints, the **minimum joint margin** is

$$
m(q)=\min_j d_j(q_j).
$$

For FR3, this means checking all seven revolute joints and identifying the limiting joint. For a sampled trajectory, the minimum is taken across **both joints and waypoints**, not averaged. One near-limit joint at one waypoint can determine the whole-path margin.

### Why it matters for robotic surfacing

- More remaining joint-position range can help accommodate subsequent path motion and small approved process adjustments.
- Different IK solutions can reach the same TCP pose with different joint margins; the arm posture, rather than the TCP target, changes.
- Maximizing the minimum margin targets the trajectory's most restrictive joint-position bottleneck.
- Joint margin is **not** collision clearance, distance from a kinematic singularity, or a guarantee of dynamic feasibility. These must be checked separately.

## From joint margin to multi-start IK

**Multi-start inverse kinematics (IK)** solves the same first process pose from different joint seeds, then compares the complete paths they generate. The aim is a larger minimum joint-limit margin for the same TCP path, orientation and nominal **10 mm/s** working-pass speed on FR3 in Gazebo.

### Robot configurations: single-start vs. multi-start

![Single-start examines one FR3 configuration while multi-start examines two different configurations at the same TCP pose](figures/single_vs_multi_ik.svg)

*Figure 1a. Illustrative comparison using FR3 joint-center projections computed from the repository [simulation URDF](../../../config/fr3_sim/fr3_gazebo.urdf) and the two joint vectors in the [fixed-start example](../Experiment_Log/Cost_Function_On_Off_Fixed_Start_2026-12-10.md). The two configurations reach the same TCP position and orientation to numerical precision. The margin shown is for the **first process configuration only**, not a full-trajectory result. Collision, approach feasibility and complete paths have not been evaluated for this illustration.*

- **Single-start IK:** one seed is used to solve the target pose; if it produces configuration A, the planner continues from A.
- **Multi-start IK:** several seeds are tried for the same pose. Distinct solutions such as A and B are used to generate candidate paths. B has the larger first-pose joint margin in this example, but the final selection depends on full-path feasibility and the minimum margin along each path.

### Whole-path search principle

![Multiple first-pose IK solutions generate full paths; each is validated before whole-path margin selection](figures/candidate_selection.svg)

*Figure 1b. AI-authored method schematic. The joint-space projection and margin profiles are illustrative, not measured FR3 trajectories. The local selector still needs its implementation revision recorded.*

## Controlled A/B setup

| Setting | A · Single-start | B · Multi-start |
| --- | --- | --- |
| First process TCP pose | Same position and orientation | Same |
| First process joint configuration | One IK solution | Distinct feasible alternatives |
| Process path | One complete path | One complete path per candidate start |
| Selection | Feasible baseline | Largest whole-path minimum joint margin |
| Timing / application | TCP-speed retiming / surfacing | Same local timing and scoring configuration |

Keep the model, TCP, scene, Cartesian samples, validation tolerances, controller, limits and scoring weights fixed. Validate each candidate's approach from a common actual robot state. If an archived pair used different application presets or weights, disclose that difference before attributing the result to IK selection.

| Reference parameter | Recorded value |
| --- | --- |
| Frame / topic | `fr3_link0` / `/fr3_reference/cartesian_path` |
| Shape / start XYZ | Raster / (0.307, 0.025, 0.487) m |
| Fixed orientation, XYZW | (1.0, 0.0, 0.0, 0.0) |
| Width / height | 0.100 / 0.020 m |
| Line spacing / sampling step | 0.005 / 0.005 m |
| Working speed / recorded fractions | 10 mm/s / start 0.1, end 0.9 |

## Whole-path objective and selection

For bounded joint $j$ at sample $k$, let $q_{k,j}$ and $q_j^{\min},q_j^{\max}$ be its angle and model limits in radians. For candidate path $Q_i=(q_0,\ldots,q_{N-1})$:

```math
d_{k,j}=\min\left(q_{k,j}-q_j^{\min},\;q_j^{\max}-q_{k,j}\right).
```

```math
M(Q_i)=\min_{k,j}d_{k,j}.
```

Choose a feasible trajectory whose whole-path minimum margin is maximal:

```math
Q^* \in \mathcal{F}, \qquad M(Q^*)=\max_{Q_i\in\mathcal{F}}M(Q_i).
```

This is the arg-max selection rule: select any feasible candidate attaining the largest whole-path minimum margin.

$N$ is the sample count and $\mathcal F$ is the finite set of candidates passing approach, pose, bounds, collision, continuity and retiming checks. $M$ is the **whole-path minimum** in radians, including the first process point; the optimum is only over the searched feasible candidates.

1. Solve the same first process pose from multiple seeds; reject invalid and duplicate configurations.
2. Generate each full process path using the previous solution to seed the next waypoint.
3. Validate its approach, path completeness, pose error, collisions and joint continuity.
4. Retime and check joint rates, acceleration and working-pass speed; reject timing failures.
5. Select the largest $M$; retain a feasible baseline when no candidate improves it. Validate interpolation as well as stored samples.

### Why a cost weight alone may not help

With fixed $q_0$, $M(Q)\leq\min_j d_{0,j}$. The earlier diagnosis reported a fixed first-point bottleneck of **0.23125247 rad**; improving only later points cannot lift that minimum. Multi-start allows a different $q_0$ at the same TCP pose.

The checked-in [joint-limit penalty](../../../src/cost_functions/joint_limit_cost.cpp) averages squared terms $[\max(0,1-d_{k,j}/m_{\mathrm{des}})]^2$, with default $m_{\mathrm{des}}=0.20$ rad. It is zero beyond that threshold, so reducing its average is different from maximizing $M$. See the [incident record](../../Incidents/FR3_JOINT_MARGIN_COST_NO_IMPROVEMENT_2026-12-07.md).

## Implementation and recorded configuration

The [tracker](../../../src/reference_tracker.cpp) at the [inspected snapshot](https://github.com/ytang19-glitch/panda_franka_robot/commit/b75b385b029e28523f177500227b7ff98543f872) logs `SCORING ONLY` and contains no multi-start selector. This report describes the local workflow; save its code revision, exact command, seed, attempt count, distinct IK count and feasible-path count with each run. A lower post-planning score does not establish active optimization.

<details>
<summary>Recorded raster command and shared surfacing weights</summary>

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
  -p frame_id:=fr3_link0 \
  -p path_topic:=/fr3_reference/cartesian_path \
  -p path_type:=raster \
  -p orientation_x:=1.0 \
  -p orientation_y:=0.0 \
  -p orientation_z:=0.0 \
  -p orientation_w:=0.0 \
  -p start_x:=0.307 \
  -p start_y:=0.025 \
  -p start_z:=0.487 \
  -p width:=0.100 \
  -p height:=0.020 \
  -p line_spacing:=0.005 \
  -p step_size:=0.005
```

The checked-in [generator](../../../../panda_reference_trajectories/src/reference_generator_node.cpp) dispatches only linear and arc paths. This historical command requires the local raster-enabled revision; the original [8531e8276ffa snapshot](https://github.com/ytang19-glitch/panda_franka_robot/commit/8531e8276ffa4525d824d6866187746ac5108cbe) had the same restriction.

```yaml
reference_tracker:
  ros__parameters:
    application_name: surfacing
    joint_cost_weight: 5.0
    singularity_cost_weight: 10.0
    collision_cost_weight: 10.0
    smoothness_cost_weight: 3.0
    joint_limit_cost_weight: 5.0
    orientation_cost_weight: 10.0
    wrist_cost_weight: 0.0
    singularity_margin_mode: true
```

Use the same effective weights for A and B. The prior local record also listed `tcp_speed_cost_weight: 1.0`, `tcp_acceleration_cost_weight: 0.01` and `tcp_minimum_joint_margin_rad: 0.01`; these are not in the checked-in [surfacing preset](../../../config/applications/surfacing.yaml). Save the local timing configuration rather than assuming those parameters are active. A margin threshold is a feasibility condition, not proof of maximization.

</details>

## Archived plots and results


[SingleIK.webm](https://github.com/user-attachments/assets/e59fd928-7948-4ec4-b2d5-5a5914f2b0af)


The original attachment labels below are retained. Their paired run IDs and CSVs are missing; confirm the planning mode before assigning them to A or B.

https://github.com/user-attachments/assets/dceebc68-12ed-4d8a-965c-fcbed326b7f3



![First archived joint-margin plot, originally labeled Surfacing f](https://github.com/user-attachments/assets/b17451c4-76d2-4b38-86db-197c6237b4b6)

*Figure 2. Original label: “Surfacing f”. Run identity and planned/measured provenance are pending.*

![Second archived joint-margin plot, originally labeled Surfacing — Multi-Start IK F](https://github.com/user-attachments/assets/3cac2117-2106-44e4-9dd7-a7b5de4f170a)

*Figure 3. Original label: “Surfacing — Multi-Start IK F”. Match to its CSV and local selection settings.*

| Result to record | A | B |
| --- | --- | --- |
| Run ID / local revision / seed and candidate counts | N/A | N/A |
| Planned trajectory / measured CSV / log | N/A | N/A |
| Planned and measured $M$; first-point margin (rad) | N/A | N/A |
| Bottleneck sample / joint / bound | N/A | N/A |
| Mean and 5th-percentile minimum-joint margin (rad) | N/A | N/A |
| Working-pass speed RMSE (mm/s) / time in band (%) | N/A | N/A |
| Pose error (mm/deg), clearance (m), rate peaks (rad/s, rad/s²), planning time (s) | N/A | N/A |
| Minimum singular value / maximum condition number | N/A | N/A |

Report $\Delta M=M_B-M_A$ separately for planned and measured data. Use the [common evaluation rules](../README.md#controlled-comparisons); the 0.1–0.9 fractions do not exclude internal raster turns.

No numerical improvement is asserted without the paired data. A larger first-point margin, a lower average cost or a slower trajectory alone is insufficient. Applications include surfacing, deburring and clamp avoidance, but joint margin does not establish singularity avoidance or clearance, and finite multi-start search can find no better path.

**References:** [Multi-IK derivation and integration design](../../Relevant%20theory/multi_ik_joint_margin/README.md) · [Singularity metrics](../../Relevant%20theory/Singularity/README.md) · [Project scoring source](../../../src/reference_tracker.cpp).
