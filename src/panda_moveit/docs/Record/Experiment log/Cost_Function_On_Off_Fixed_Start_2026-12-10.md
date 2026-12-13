# Cost Function On/Off: Fixed-Start Limitations

**Record created:** 2026-12-07  
**Context:** Franka FR3 / ROS 2 / MoveIt 2; supplied plots use elapsed simulation time.  
**Evidence:** user-provided plots and a user-reported fixed first process configuration. No new experiment was executed for this record.

> **Key finding — fixed-start limitation:** Enabling the joint-margin and singularity cost functions cannot change the joint margin or Jacobian conditioning of the first process configuration because its joint values are fixed. If this configuration determines the worst-case metric of the trajectory, increasing either cost weight cannot improve that metric, even if subsequent configurations improve. In this experiment, the supplied joint-margin plots show no clear improvement; a paired singularity comparison has not yet been established.

**Engineering implication:** Optimize or select the first process IK configuration before generating the remaining Cartesian trajectory. Keep the actual robot start state fixed for a fair comparison, but allow alternative feasible joint configurations for the same first process TCP pose.

## 1. Physical intuition: the fixed-start bottleneck

![Two computed FR3 arm configurations with the same hand TCP pose and different joint margins](../figures/fixed_start_fr3_configurations.svg)

*Figure 1. URDF-based FR3 configuration comparison, computed for illustration rather than measured in the recorded surfacing experiment. Both arms reach the same hand TCP position and orientation. The locked configuration (A) has J3 near its upper limit; the alternative configuration (B) changes the arm posture without moving the TCP. Joint-center locations are projected into 2D; the link thickness, TCP marker and dashed process path are schematic.*

| First process configuration | A: locked IK | B: alternative IK |
| --- | ---: | ---: |
| Minimum joint margin (rad) | 0.141 | 0.410 |
| Limiting joint | J3 | J6 |
| Scaled Jacobian condition number | 4.249 | 4.130 |

The numerical example uses the [FR3 simulation URDF](../../../config/fr3_sim/fr3_gazebo.urdf), its revolute joint limits and the `fr3_hand_tcp` frame. The configurations, in joint order J1–J7 and radians, are:

```text
q_A = [-1.59839065, 0.83544736, 2.75998565, -2.01000983, -0.02590324, 0.88564698, 1.23407394]
q_B = [ 0.40000000,-0.75000000, 0.20000000, -2.00000000,  0.12000000, 0.85000000, 0.50000000]
```

A numerical bounded IK solve matches the target pose from configuration B with configuration A. Both reach approximately $(0.1261,0.1478,0.5855)$ m in the base frame, with the same rotation. The geometric Jacobian is scaled as $\widetilde J=[J_v/\ell;J_\omega]$, using characteristic length $\ell=0.4$ m; its condition numbers are illustrative and should not be compared directly with the experimental plots unless their scaling matches. Both configurations satisfy URDF joint-position limits; self-collision, environmental clearance and approach feasibility have not been checked.

**Physical interpretation:** With configuration A locked, cost ON and cost OFF must begin with the same joint margin and singularity metric. Allowing configuration B as an initial IK candidate increases the starting margin and slightly improves conditioning in this example. This does not guarantee an improvement along the full trajectory.

![Two conceptual plots comparing cost-on and cost-off trajectories with the same fixed first configuration](../figures/fixed_start_metric_bounds.svg)

*Figure 2. AI-authored vector schematic, not measured data. Left: later joint margins increase, but the minimum remains at the locked first waypoint. Right: later Jacobian condition numbers decrease, but the maximum remains at the same waypoint. Both panels assume the first process configuration is the bottleneck.*

Joint margin measures proximity to joint limits; singularity metrics measure the loss of Cartesian motion capability through the Jacobian. Both depend on the joint configuration. A cost weight changes the optimization objective, not the set of configurations that the optimizer is allowed to modify.

For example, a cost-aware geometric optimization may be written as

$$
\begin{aligned}
\min_{q_1,\ldots,q_N}\quad & C_{\mathrm{base}}(q_{0:N})+
w_m C_{\mathrm{limit}}(q_{0:N})+w_s C_{\mathrm{sing}}(q_{0:N})\\
\text{subject to}\quad & q_0=q_{\mathrm{fixed}},\\
& \mathrm{FK}(q_k)=T_k,\quad k=0,\ldots,N.
\end{aligned}
$$

Here $q_k\in\mathbb R^7$ is the FR3 joint configuration at process waypoint $k$ (radians), $T_k$ is the required TCP pose, $N$ is the final waypoint index, and $w_m,w_s\geq0$ are cost weights. $C_{\mathrm{base}}$ denotes the other objective terms; $C_{\mathrm{limit}}$ and $C_{\mathrm{sing}}$ denote trajectory-level joint-limit and singularity penalties. This is an illustrative optimization formulation, not a claim that the recorded tracker implements this solver. Joint limits, collision clearance and other applicable constraints must also be enforced.

The first waypoint is excluded from the decision variables. Consequently, changing either weight cannot change its joint margin or Jacobian conditioning. The worst-case trajectory metric remains unchanged if that waypoint is the limiting sample.

## 2. Comparison being recorded

| Item | Cost off | Cost on |
| --- | --- | --- |
| Intended treatment | Additional cost term(s) under test disabled | Additional cost term(s) enabled |
| Exact term(s), weights, and thresholds | N/A | N/A |
| Run ID, command, and local code revision | N/A | N/A |
| Source CSV and planned/measured provenance | N/A | N/A |
| Plot-to-run assignment | Not confirmed | Not confirmed |

The user reports a comparison with and without cost. The exact plot assignment and whether the added term is joint-limit cost, singularity cost, or both were not supplied. Original filenames are retained below rather than assigning unverified treatment labels. “Cost off” does not imply that collision checks, joint limits, or the planner's own objectives were disabled.

Keep the Cartesian reference, tool orientation, robot model, scene, timing target, and actual robot state before the approach consistent in a controlled comparison. Their equality is not established by these screenshots.

## 3. Supplied evidence

### Joint-margin trace: joint_margin(6).png

![User-supplied joint-margin trace from joint_margin(6).png; treatment assignment not confirmed](../figures/cost_fixed_start_joint_margin_6.png)

*Figure 3. Minimum-joint-margin time history. The visible minimum is approximately 0.23 rad. Treatment assignment is not confirmed.*

### Joint-margin trace: joint_margin(7).png

![User-supplied joint-margin trace from joint_margin(7).png; treatment assignment not confirmed](../figures/cost_fixed_start_joint_margin_7.png)

*Figure 4. A second joint-margin trace reaches a visually similar minimum, with some timing differences. The images are not sufficient for a sample-aligned numerical comparison.*

### Condition-number trace: condition_number(3).png

![User-supplied condition-number trace from condition_number(3).png; treatment assignment not confirmed](../figures/cost_fixed_start_condition_number_3.png)

*Figure 5. One condition-number trace is available. A paired cost-off/cost-on singularity comparison cannot be calculated from it.*

The additional upload `joint_margin(8).png` is byte-for-byte identical to `joint_margin(6).png` and is represented by Figure 3. It is not independent repeat-trial evidence.

| Original upload | Archived figure | Evidence note |
| --- | --- | --- |
| `joint_margin(6).png` | Figure 3 | Distinct joint-margin trace |
| `joint_margin(7).png` | Figure 4 | Second distinct joint-margin trace |
| `condition_number(3).png` | Figure 5 | Only supplied condition-number trace |
| `joint_margin(8).png` | Figure 3 | Exact duplicate of `joint_margin(6).png` |

## 4. Results supported by the plots

All numbers below are approximate visual readings, not CSV-derived statistics.

| Observation | Evidence | Interpretation |
| --- | --- | --- |
| Minimum joint margin is about **0.23 rad** in both distinct margin traces | Figures 3–4 | No clear visible improvement of the minimum |
| Initial displayed margin is about **0.72 rad**, above the later minimum | Figures 3–4 | The first displayed sample is not the minimum-margin bottleneck |
| Margin profiles have similar shapes but different timing | Figures 3–4 | Compare corresponding process samples, not elapsed time alone |
| Condition number spans roughly **4.51–5.37** in the supplied trace | Figure 5 | Describes this trace only; no paired improvement is established |
| The highest displayed condition number occurs later, not at the beginning | Figure 5 | A fixed first displayed configuration does not explain that maximum by itself |

Exact changes in minimum margin, worst condition number, minimum singular value, and speed error remain **N/A** until the corresponding source data and run labels are recorded. The plots do not verify a 10 mm/s working-pass speed.

## 5. Why a fixed process start can cap improvement

### Joint-margin bound

For bounded joint `j` at process sample `k`, define

$$
d_{k,j}=\min(q_{k,j}-q_j^{\min},\;q_j^{\max}-q_{k,j}),\qquad
m(q_k)=\min_j d_{k,j}.
$$

Here `q` is a joint angle and the limits and margins are in radians. For the evaluated process samples `W`,

$$
M=\min_{k\in W}m(q_k).
$$

If the first process configuration `q_0` is fixed and included in `W`, then

$$
M\leq m(q_0).
$$

If the baseline already satisfies `M = m(q_0)`, improving later samples cannot increase `M`. If a later sample is worse, improvement is still possible up to the fixed-start bound.

The earlier [joint-margin incident](../../Incidents/FR3_JOINT_MARGIN_COST_NO_IMPROVEMENT_2026-12-07.md) reports a locked first-point margin of **0.23125247 rad** in a local patch. That is earlier reported evidence, not a newly measured exact value extracted from these screenshots.

**Distinguish three starts:** the actual robot state before the approach, the first process joint configuration, and the first displayed sample need not be the same. The plotted initial margin of about 0.72 rad must not be substituted for the reported first-process margin without segment labels.

**Fixed TCP pose does not necessarily mean fixed joints.** A redundant arm can have different joint configurations at the same Cartesian position and orientation. A valid multi-start approach can explore those alternatives while keeping the actual pre-approach robot state common across runs.

### Singularity bounds

For a consistently defined and scaled Jacobian `J_tilde`, define

$$
S=\min_{k\in W}\sigma_{\min}(\widetilde J(q_k)),
\qquad
K=\max_{k\in W}\kappa(\widetilde J(q_k)).
$$

Larger `S` and smaller `K` are the respective improvement directions. A fixed `q_0` gives

$$
S\leq\sigma_{\min}(\widetilde J(q_0)),
\qquad
K\geq\kappa(\widetilde J(q_0)).
$$

These bounds block further improvement when the first process point is the limiting sample. They do **not** imply that every unchanged singularity metric is caused by the start. Figure 5's later peak makes identifying the actual worst process sample essential.

Improving joint margin also does not automatically improve singularity: distance from joint limits and Jacobian conditioning describe different properties.

## 6. Other explanations that must be separated

The checked-in [tracker at this source snapshot](https://github.com/ytang19-glitch/panda_franka_robot/blob/b75b385b029e28523f177500227b7ff98543f872/src/panda_moveit/src/reference_tracker.cpp#L346) provides additional explanations. These observations describe that code; the local revision used for the supplied plots was not attached.

| Mechanism | Why a larger cost weight may not improve the worst metric |
| --- | --- |
| **Scoring after planning** | The tracker calls `computeCartesianPath()` and retiming before `scoreProcess()`, and logs `SCORING ONLY`. The diagnostic cost does not update or select the path. |
| **Inactive joint-limit penalty** | The checked-in threshold is 0.20 rad. The penalty is zero for margins at or above that threshold. If this threshold was active and every evaluated margin stayed near or above 0.23 rad, raising its weight would still multiply zero. |
| **Aggregate cost versus worst sample** | Lowering an average or weighted sum can improve other samples or trade one objective against another while leaving the minimum margin or worst condition number unchanged. |
| **Restricted search and task constraints** | A local optimizer may not explore another IK branch. Pose, clearance, continuity, and timing constraints can restrict feasible alternatives. Their active role requires run logs. |

The implemented joint-limit term is

$$
C_{\mathrm{limit}}
=\sum_j\left[\max\left(0,\;1-\frac{d_j}{m_{\mathrm{desired}}}\right)\right]^2.
$$

Its default threshold comes from [cost_weights.yaml](../../../config/cost_weights.yaml); the [surfacing preset](../../../config/applications/surfacing.yaml) supplies weight overrides. These checked-in values are not confirmation of the effective settings in the uploaded runs.

A cost must participate in candidate selection or configuration updates to change the trajectory. A lower reported cost alone does not establish an improvement in the sampled worst metric.

## 7. Next controlled comparison

1. **Identify the treatments:** save the cost-off and cost-on commands, effective weights, thresholds, run IDs, source revision, and CSVs. Confirm whether the extra term is used by an optimizer or only reported.
2. **Identify the bottleneck:** tag approach and process segments; record the first process configuration, minimum-margin sample/joint/bound, minimum-singular-value sample, and maximum-condition-number sample.
3. **Test the fixed-start hypothesis:** compare a locked first process configuration with multiple feasible starting IK configurations for the **same first TCP pose**. Validate each approach from the common actual robot state.
4. **Isolate the additional cost:** use the same feasible candidate pool or paired seeds where practical. For the earlier multi-start study, compare maximum-margin selection with maximum-margin selection plus the stated singularity term.
5. **Verify the final result:** evaluate final retimed trajectories and feedback separately, using the same process window, Jacobian convention, and sampling. Report margin, singularity, pose error, clearance, and working-pass speed together.

### Validation criteria (proposed; not yet executed)

| Check | Expected outcome |
| --- | --- |
| Locked-start cost OFF vs ON | Identical first process joint configuration, margin and Jacobian metrics within numerical tolerance |
| Worst-sample location | If the first sample is worst in both runs, the corresponding worst-case metric stays unchanged |
| Multi-start IK at the same TCP pose | Find a feasible candidate with improved first-point margin and/or conditioning, if one exists |
| Full-trajectory verification | Confirm that any first-point improvement survives along the full process path without violating pose, clearance, joint or timing constraints |

Record the exact waypoint indices and metric values in the CSV for each treatment. If the worst sample occurs later, the fixed-start hypothesis alone is insufficient to explain a stalled result.

**Conclusion:** The fixed first process joint configuration is not a decision variable, so neither the joint-margin cost nor the singularity cost can improve its kinematic properties. When that point is the bottleneck, it fixes the best achievable worst-case joint margin or singularity metric for the trajectory. Increasing cost weights alone cannot remove this limitation. The next step is multi-start IK selection and cost-aware trajectory optimization, while preserving the required TCP pose and validating the approach. The supplied plots show no clear joint-margin gain; paired singularity data and process-sample identification are still required to establish whether the fixed start explains the observed whole-path results.

## Related records

- [Fixed-first-point and scoring-only diagnosis](../../Incidents/FR3_JOINT_MARGIN_COST_NO_IMPROVEMENT_2026-12-07.md)
- [Single-start versus multi-start joint-margin comparison](../Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/README.md)
- [Multi-start IK and singularity-aware selection](../Third%20Multi-start%20IK%20%2B%20Singularity-aware%20Trajectory%20Selection/README.md)
- [ROS 2 C++ application architecture](../../Architecture/README.md)

