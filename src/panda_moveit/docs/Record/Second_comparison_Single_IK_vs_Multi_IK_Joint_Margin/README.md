# Second Comparison: Single-Start IK vs Multi-Start IK for Joint Margin

**Platform:** Franka FR3, ROS 2 / MoveIt 2, Gazebo.  
**Objective:** use multiple starting inverse-kinematics (IK) solutions to increase the minimum joint-limit margin along the process path, while preserving the TCP path, tool orientation and nominal **10 mm/s** working-pass speed.

The comparison now focuses on **joint-configuration selection**. Surfacing remains the application and scoring context; both runs use TCP-speed retiming. Changing a surfacing cost weight alone does not demonstrate that the joint path was optimized.

## 1. A/B comparison

| Setting | A — single-start IK | B — multi-start IK |
| --- | --- | --- |
| First process pose | Same Cartesian position and orientation | Same Cartesian position and orientation |
| Initial IK search | One starting IK configuration | Several distinct feasible starting IK configurations |
| Process-path generation | Generate one joint path | Generate a complete joint path from each candidate start |
| Selection | Use the feasible baseline path | Choose the feasible candidate with the largest whole-path minimum joint margin |
| Timing | TCP-speed retiming; target 10 mm/s | Same timing method and target |
| Application / scoring | Same surfacing preset | Same surfacing preset |

Keep the actual robot state before the approach, robot model, tool transform, scene, Cartesian samples, validation tolerances and scoring weights consistent. The **first process joint configuration is allowed to change**: exploring alternative configurations at the same TCP pose is the purpose of multi-IK. Plan and validate a separate approach from the common actual robot state to each candidate start.

If an archived baseline used a different application preset or weights, record that difference before treating it as an isolated IK comparison.

## 2. Shared reference trajectory

These settings are carried over from the original experiment record.

| Parameter | Value |
| --- | --- |
| Reference frame / topic | `fr3_link0` / `/fr3_reference/cartesian_path` |
| Path | Raster |
| Start position, XYZ | (0.307, 0.025, 0.487) m |
| Fixed orientation, XYZW quaternion | (1.0, 0.0, 0.0, 0.0) |
| Width / height | 0.100 / 0.020 m |
| Line spacing / sampling step | 0.005 / 0.005 m |
| Target working-pass TCP speed | 10 mm/s |
| Recorded process fractions | Start 0.1; end 0.9 |

Recorded T3 reference command for the local raster-enabled build:

~~~bash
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
~~~

The checked-in [generator](../../../../panda_reference_trajectories/src/reference_generator_node.cpp) at [8531e8276ffa](https://github.com/ytang19-glitch/panda_franka_robot/commit/8531e8276ffa4525d824d6866187746ac5108cbe) dispatches only linear and arc paths. This recorded raster command requires the user's local raster-enabled revision; record that revision with the results.

The original surfacing scoring weights are retained below. Apply the same values to A and B to isolate the effect of IK selection.

~~~yaml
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
~~~

The earlier record also specified `tcp_speed_cost_weight: 1.0`, `tcp_acceleration_cost_weight: 0.01` and `tcp_minimum_joint_margin_rad: 0.01`. Save the effective local timing configuration for both runs; these entries are not part of the checked-in [surfacing preset](../../../config/applications/surfacing.yaml). A minimum-margin threshold is a feasibility setting, not evidence that the margin was maximized.

## 3. How multi-IK can improve the margin

For joint $j$ at process sample $k$, define the distance to its nearer position limit:

$$
d_{k,j}=\min\left(q_{k,j}-q_j^{\min},\ q_j^{\max}-q_{k,j}\right).
$$

Here $q_{k,j}$ is the joint angle and $q_j^{\min},q_j^{\max}$ are its model limits; all are in radians. For candidate joint path $Q_i$, its sampled minimum margin is

$$
M(Q_i)=\min_{k,j}d_{k,j},
\qquad
Q^*=\operatorname*{arg\,max}_{Q_i\in\mathcal F}M(Q_i),
$$

where $\mathcal F$ contains candidates that pass pose, bounds, collision, continuity and timing checks.

1. Solve the **same first process TCP pose** from multiple seeds. Keep distinct feasible configurations.
2. Generate the full process path from each start, using the preceding joint solution to seed the next waypoint.
3. Validate each approach and process path. Reject incomplete paths, pose errors, collisions and joint discontinuities.
4. Retime each candidate and check joint velocity, acceleration and working-pass TCP speed.
5. Compare the **whole-path** minimum, including the first process point. Retain the feasible baseline if no candidate improves it.

![Illustrative comparison of initial margin, whole-path margin and speed feasibility across IK candidates](../../Relevant%20theory/multi_ik_joint_margin/figures/04_candidate_selection.svg)

*Method schematic from the theory guide; the candidate values are synthetic, not results of this experiment.*

A larger starting margin does not guarantee a larger path minimum: a later waypoint may become the bottleneck. Multi-start searches a finite set of candidates and may find no improvement.

In the earlier local test, the reported first-point margin was **0.23125247 rad** and that point was fixed. Then $M(Q)\leq m(q_0)$, so improving later points could not lift the minimum. Multi-IK explores a different $q_0$ for the same TCP pose. This value belongs to the earlier diagnosis, not a new A/B result; see the [joint-margin incident](../../Incidents/FR3_JOINT_MARGIN_COST_NO_IMPROVEMENT_2026-12-07.md).

**Implementation provenance:** this record describes the user's local multi-IK workflow. At the linked main-branch snapshot, [reference_tracker.cpp](../../../src/reference_tracker.cpp) still reports `SCORING ONLY` and does not contain the multi-start selector. Record the local code revision, exact command, seed, attempts, distinct IK count and feasible path count with each run.

## 4. Evaluation and result record

Compute planned metrics from the final retimed trajectories and measured metrics from Gazebo feedback. Use identical process sampling and the same declared working-pass window for A and B; report approach, acceleration, turns and deceleration separately. A 0.1–0.9 window alone does not exclude internal raster turns.

| Metric | Unit / interpretation |
| --- | --- |
| Minimum joint margin $M(Q)$ | rad; primary metric, larger is better |
| First-point margin and bottleneck sample / joint / bound | Identifies whether the limiting point moved |
| Mean and 5th-percentile minimum-joint margin | rad; describes the rest of the path |
| TCP speed RMSE and time within the declared speed band | mm/s and %; target 10 mm/s on working passes |
| TCP position and orientation error | mm and degrees; check the same reference |
| Maximum Jacobian condition number | Same Jacobian convention for both runs |
| Minimum clearance and joint-rate peaks | m, rad/s and rad/s²; feasibility checks |
| Planning time and candidate counts | s and count; search cost and coverage |

| Result | A — single-start | B — multi-start |
| --- | --- | --- |
| Run ID / local code revision | N/A | N/A |
| Seed / attempts / distinct IK starts / feasible paths | N/A | N/A |
| Planned CSV / measured CSV | N/A | N/A |
| Planned / measured minimum joint margin (rad) | N/A | N/A |
| Bottleneck sample / joint / bound | N/A | N/A |
| Working-pass speed RMSE / time in speed band | N/A | N/A |

Paired CSVs and run metadata are not attached to this record, so no numerical improvement is asserted here. Report $\Delta M=M_B-M_A$ for planned and measured data separately. Accept the comparison only when the path, pose and timing requirements are also met.

## 5. Existing experiment plots

The original **Baseline** and **Surfacing** labels are retained because the embedded images have no paired run IDs in this record. Associate each plot with its source CSV and planning mode before using it as A/B evidence for multi-IK.

### TCP speed

**Baseline — original label**

![Original baseline TCP-speed plot](https://github.com/user-attachments/assets/36a585db-8b56-459e-a695-ea5b6cbd69d1)

**Surfacing — original label**

![Original surfacing TCP-speed plot](https://github.com/user-attachments/assets/11efa5f1-ac70-42a1-80ac-302d2d8be036)

### Orientation error

**Baseline — original label**

![Original baseline orientation-error plot](https://github.com/user-attachments/assets/4f6556b7-5bee-40b7-900d-c7d7ff658223)

**Surfacing — original label**

![Original surfacing orientation-error plot](https://github.com/user-attachments/assets/9efe3de5-6cf9-410d-aebc-860ed1f90984)

### Jacobian condition number

**Baseline — original label**

![Original baseline condition-number plot](https://github.com/user-attachments/assets/f3ae4f69-dc68-462e-8eee-796d28d0b823)

**Surfacing — original label**

![Original surfacing condition-number plot](https://github.com/user-attachments/assets/dad84da8-4b45-4029-9c79-611425508e72)

### Joint margin

**Baseline:** no joint-margin figure was attached in the original record.

**Surfacing — original label**

![Original surfacing joint-margin plot](https://github.com/user-attachments/assets/de70c6a5-29a1-4a47-b336-8f76842e826c)

## 6. Interpretation

The method being tested is **multi-start IK with whole-path minimum-margin selection**, followed by TCP-speed retiming. The evidence needed is a larger minimum joint margin for the same TCP task, with acceptable orientation, clearance, continuity and working-pass speed. A lower weighted cost, a better first pose alone, or a slower trajectory does not establish that result.

For the derivation and integration design, see [Multi-IK and joint-margin optimization](../../Relevant%20theory/multi_ik_joint_margin/README.md).
