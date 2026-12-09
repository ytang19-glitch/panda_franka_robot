# Multi-IK and Joint-Margin Optimization for Robotic Surfacing

**Platform:** Franka FR3 (7-DoF), ROS 2 / MoveIt 2, Gazebo.  
**Scope:** fixed Cartesian process path and tool orientation; nominal process speed 10 mm/s.  
**Status:** theory and proposed integration, not a validated implementation.

## 1. Definition and engineering purpose

**Multi-start inverse kinematics (Multi-IK)** repeatedly solves the same target pose using different initial joint guesses (seeds), collects distinct feasible configurations, and compares the resulting complete trajectories. It is a search strategy built on an IK solver, not a new solver by itself.

A joint configuration determines its distance to joint limits. A cost function only measures or guides a search for better configurations; it cannot change a fixed state or a trajectory when used solely as a post-processing score.

![Same terminal pose reached by three different planar redundant arm configurations](figures/01_same_tcp_different_ik.svg)

*Figure 1. AI-authored vector schematic of a planar four-revolute-joint analogy with fixed link lengths and terminal pose. This demonstrates redundancy, not actual FR3 kinematics; posture appearance alone cannot establish joint-margin ranking.*

## 2. Why several IK solutions exist

Let $\mathbf q\in\mathbb R^7$ contain the FR3 joint angles (rad), and $T(\mathbf q)\in SE(3)$ be the TCP forward kinematics in the robot base/model frame. For a specified pose $T_k^{\mathrm{ref}}$:

$$
T(\mathbf q_k)=T_k^{\mathrm{ref}},\qquad
\mathbf q^{\min}\leq\mathbf q_k\leq\mathbf q^{\max}.
$$

A six-dimensional TCP twist obeys

$$
\begin{bmatrix}\mathbf v\\\boldsymbol\omega\end{bmatrix}
=J(\mathbf q)\dot{\mathbf q},\qquad J\in\mathbb R^{6\times7}.
$$

At a regular configuration with $\operatorname{rank}J=6$, the null space has dimension one. Locally, redundant motion can change the joints without first-order change in TCP pose:

$$
\dot{\mathbf q}=J^\dagger\boldsymbol\xi+
(I_7-J^\dagger J)\mathbf z.
$$

Here $\boldsymbol\xi=[\mathbf v^T,\boldsymbol\omega^T]^T$ is the commanded twist in a consistent frame, $J^\dagger$ is the Moore–Penrose pseudoinverse, $I_7$ is the identity and $\mathbf z\in\mathbb R^7$ is an arbitrary secondary joint-rate command. The null-space term can guide joint-limit avoidance. For finite steps, re-solve or correct IK and recheck constraints; a local differential identity does not guarantee global pose preservation. Joint bounds and obstacles may eliminate the redundancy in practice.

Numerical IK typically starts from a seed and updates the configuration to reduce a local pose error. Different seeds may converge to different solutions, the same solution, or fail. Multi-start increases search coverage, not a guarantee of a global optimum.

## 3. Joint margin, threshold cost and the fixed-start bottleneck

For bounded revolute joint $j$ at waypoint $k=0,\ldots,N-1$, define

$$
d_{k,j}=\min(q_{k,j}-q_j^{\min},q_j^{\max}-q_{k,j}),
\quad m(\mathbf q_k)=\min_j d_{k,j},
\quad M(Q)=\min_k m(\mathbf q_k).
$$

$Q=(\mathbf q_0,\ldots,\mathbf q_{N-1})$ is the sampled process path; $d$, $m$ and $M$ are in radians. Negative means a limit is violated, zero means at a limit, and larger positive values leave more position headroom. Use the model's actual bounded joints; position headroom is not itself a safety certification.

![Joint distance to the nearer bound and the zero region of the threshold penalty](figures/02_margin_and_threshold.svg)

*Figure 2. AI-authored schematic and analytic penalty curve for the default 0.20 rad scale.*

The repository's threshold cost, averaged by the tracker over bounded joints and samples, has the form

$$
C_\ell(Q)=\frac{1}{NB}\sum_{k=0}^{N-1}\sum_{j=1}^{B}
\left[\max\left(0,1-\frac{d_{k,j}}{m_{\mathrm{des}}}\right)\right]^2,
$$

where $B$ is the number of bounded arm joints and $m_{\mathrm{des}}=0.20$ rad is the default scoring scale. If every margin exceeds that scale, the penalty is zero regardless of its weight. A smaller averaged cost can also leave the worst point unchanged. The separate joint-movement cost penalizes increments, not distance to limits. A soft-min, $-\beta^{-1}\log\sum_{k,j}e^{-\beta d_{k,j}}$ ($\beta>0$ in inverse radians), is a smooth approximation to the hard minimum; optimizing it with other penalties need not improve the exact minimum.

### Fixed initial configuration

If $\mathbf q_0$ is fixed, then every candidate satisfies

$$
M(Q)\leq m(\mathbf q_0).
$$

If the baseline first waypoint already realizes the minimum, no change to later points can increase the baseline path minimum. More iterations or a larger cost weight cannot remove this boundary condition.

![Three illustrative margin profiles showing a fixed first point and an alternative initial IK](figures/03_fixed_start_bottleneck.svg)

*Figure 3. AI-authored synthetic profiles. Only the original first-point value (0.23125247 rad) is user-reported; the other values are illustrative.*

### FR3 incident: evidence versus hypothesis

| Observation | Interpretation |
| --- | --- |
| Checked-in tracker calls planning and retiming before scoring and logs SCORING ONLY | Weights affect diagnostics, not the planned joint states |
| Reported local optimizer fixed the worst first point at 0.23125247 rad | Whole-path minimum cannot exceed that value |
| Reported local search limited per-joint deviation to 0.15 rad | Other IK regions may be missed |
| Default limit threshold is 0.20 rad | A path entirely above it has zero limit penalty |
| Reported candidate peaked at 5.551 mm/s with no cruise time | Candidate fails the nominal 10 mm/s process-speed requirement; specific limiting constraint remains unknown |

The local patch and full raw data were not verified here. The checked-in source and incident are linked below. No new experiments have been run.

## 4. Working principle: candidate generation and whole-path selection

1. Keep the TCP poses, tool transform, reference frame and process window fixed.
2. Generate multiple seeds (include the measured or baseline seed and sampled bounded states). Solve IK at the first **process** pose; check FK error, bounds, collision and remove near-duplicate configurations.
3. For each feasible first configuration, plan a collision-checked approach from the actual robot state, then generate the process path using the preceding joint state as the next IK seed. Do not independently randomize each waypoint.
4. Reject incomplete paths, discontinuities, insufficient clearance and pose errors. Optionally refine with active trajectory optimization.
5. Retime and check joint rates, accelerations and TCP speed. Recheck the actual retimed samples and interpolation. Select the largest feasible whole-path minimum; retain the feasible baseline if no better candidate is found.

![Example candidate ranking by initial margin, whole-path minimum and process-speed feasibility](figures/04_candidate_selection.svg)

*Figure 4. AI-authored synthetic candidate comparison. The best first-point margin is not necessarily the best path margin; speed-infeasible candidates are rejected.*

### Max-min formulation

For the sampled process poses, a proposed direct objective is

$$
\begin{aligned}
\max_{Q,\rho}\quad &\rho\\
\text{subject to}\quad
&q_j^{\min}+\rho\leq q_{k,j}\leq q_j^{\max}-\rho,\ \forall k,j,\\
&\|p(\mathbf q_k)-p_k^{\mathrm{ref}}\|_2\leq\epsilon_p,\\
&\theta(R(\mathbf q_k),R_k^{\mathrm{ref}})\leq\epsilon_R,\\
&d_{\mathrm{collision}}(\mathbf q_k)\geq d_{\mathrm{safe}},\\
&\|\mathbf q_{k+1}-\mathbf q_k\|_\infty\leq\Delta q_{\max}.
\end{aligned}
$$

$\rho\geq0$ is the minimum-margin decision variable (rad), $p,R$ are TCP position (m) and rotation, $\theta$ is the geodesic rotation error (rad), $\epsilon_p,\epsilon_R$ are task tolerances, $d_{\mathrm{collision}}$ is signed or conservatively evaluated separation (m), $d_{\mathrm{safe}}$ is required clearance (m), and $\Delta q_{\max}$ is a discretization-dependent continuity bound (rad). The last constraint applies only to adjacent samples. Include self-collision, attached tool and world geometry. The discrete constraints alone do not certify continuous feasibility.

The feasible set also requires a reachable approach and feasible timing. In the timed process window, for arc length $s(t)$ and joint path $\mathbf q(s)$,

$$
\dot{\mathbf q}=\mathbf q'(s)\dot s,\qquad
\ddot{\mathbf q}=\mathbf q''(s)\dot s^2+\mathbf q'(s)\ddot s,
\qquad v_{\mathrm{TCP}}=\|J_v(\mathbf q)\dot{\mathbf q}\|_2.
$$

$s$ is Cartesian arc length (m), primes denote derivatives with respect to $s$, and $J_v$ is the translational Jacobian at the actual TCP. The working-pass requirement is $|v_{\mathrm{TCP}}-0.010|\leq\epsilon_v$ in m/s while satisfying the configured joint velocity and acceleration bounds. Entry/exit ramps and sharp raster corners require separate treatment; a discontinuous tangent cannot be followed at nonzero speed with bounded acceleration. Smoothing the reference changes the task and must be explicitly allowed.

For a finite set $\mathcal F$ of fully validated candidates, choose

$$
Q^*=\arg\max_{Q\in\mathcal F}M(Q).
$$

This is optimal over the sampled feasible candidates only. With the unchanged feasible baseline included, selection cannot worsen the planned sampled margin; it may yield no improvement. Use consistent path sampling and report measured outcomes separately.

## 5. MoveIt 2 integration

![MoveIt multi-start planning architecture from reference through candidate validation and execution gate](figures/05_moveit_architecture.svg)

*Figure 5. AI-authored proposed architecture; not a diagram of functionality already implemented in the repository.*

| Interface | Responsibility |
| --- | --- |
| RobotState::setToRandomPositions | Sample bounded initial guesses |
| RobotState::setFromIK | Solve the same start pose using the candidate state as seed |
| RobotState::satisfiesBounds / update | Verify position bounds and update transforms |
| PlanningScene | Validate collisions and clearance, including approach |
| MoveGroupInterface::setStartState | Set a hypothetical planning start; does not move the robot |
| MoveGroupInterface::computeCartesianPath | Generate a candidate process path from that start; verify fraction and continuity |
| Project retiming and scoring | Evaluate timing and geometric quality; select only feasible candidates |

### Minimal C++ integration sketch

This is a partial example inside an existing initialized MoveIt node, not a standalone executable. The model-frame target pose, actual state, joint group, solver-supported tip, planning scene, and validation helpers must be provided by the caller. Use the actual TCP transform if the solver tip and TCP differ.

~~~cpp
// Example only: search first process-pose IK; do not execute here.
std::vector<moveit::core::RobotState> starts;
for (int i = 0; i < 30; ++i) {
  moveit::core::RobotState candidate(actual_state);
  if (i > 0) candidate.setToRandomPositions(group);
  if (!candidate.setFromIK(group, start_pose_model, tip, 0.05))
    continue;
  candidate.update();
  if (!candidate.satisfiesBounds(group)) continue;
  // Project-specific helpers, not MoveIt API:
  if (!poseAndSceneValid(candidate) || isDuplicate(candidate, starts))
    continue;
  starts.push_back(candidate);
}

// For each start:
// 1. Plan approach from actual_state to candidate joint target.
// 2. move_group.setStartState(candidate);
// 3. computeCartesianPath(remaining_waypoints, ...);
// 4. Require full fraction; validate FK, collisions, joint jumps.
// 5. Retime; validate velocity, acceleration, process speed.
// 6. Evaluate M(Q) INCLUDING the first process point.
// 7. Keep best feasible candidate; restore actual-state planning start.
~~~

Use a solver plugin compatible with the active FR3 configuration. The sample counts and 0.05-second timeout are proposed experiment settings, not production values. API overloads differ across MoveIt releases; compile against the installed ROS 2 Jazzy headers. Do not rely on legacy jump-threshold arguments alone; validate explicit joint increments and interpolated motion.

**Project mapping (checked-in vs. proposed):**

| Component | Status |
| --- | --- |
| [reference_tracker.cpp](../../../src/reference_tracker.cpp) | Existing planning, retiming, scoring and execution-time replanning |
| [joint_limit_cost.cpp](../../../src/cost_functions/joint_limit_cost.cpp) | Existing threshold penalty |
| [cost_weights.yaml](../../../config/cost_weights.yaml) and [surfacing.yaml](../../../config/applications/surfacing.yaml) | Existing scoring scales and weights |
| Multi-start candidate generator / selector | Proposed new module in src/optimization |
| Approach planning, retiming and feasibility gates | Proposed integration using existing interfaces |
| Candidate diagnostics and reproducible tests | Proposed addition |

The checked-in tracker currently scores rather than optimizing joint states; it must explicitly call the new search and selection before scoring. Execution-time replanning must preserve or rerun selection, then check actual state against the selected approach and process start. No runtime files are changed by this note.

## 6. Alternative methods and limitations

| Method | Role | Trade-off |
| --- | --- | --- |
| Multi-start existing IK | Broadens initial configuration search with minimal integration | Can miss solutions; cost grows with seed count |
| Local null-space / trajectory optimization | Refines configurations while preserving task pose | Local convergence; fixed boundary or small radius can limit improvements |
| PickIK | Optional MoveIt solver with local and evolutionary global search modes | Greater solve time; no whole-path optimality guarantee |
| Layered IK graph / dynamic programming | Explores IK alternatives at every waypoint with transition costs and constraints | More computation; edges require validation |

![Layered IK graph with candidate configurations and a continuous selected sequence](figures/06_layered_ik_graph.svg)

*Figure 6. AI-authored graph schematic. Edges represent validated transitions, not arbitrary switches. For acceleration or timing constraints, augment the graph state with prior velocity or timing, or validate the final path separately.*

Joint margin alone does not establish dexterity or collision safety. Use the same scaled Jacobian convention as the [existing theory guide](../README.md): monitor minimum singular value, condition number, manipulability, clearance, tool orientation and speed. Near singularities, joint-rate amplification can rise even with large joint margins. A pose with little available redundancy may admit no better collision-free solution.

## 7. Applications and Gazebo validation

Use Multi-IK for long surfacing lines, raster paths, deburring and clamp avoidance when the same Cartesian geometry admits alternative postures. Begin with a fixed 100 mm straight process path, then test near-limit and near-singularity paths and a raster with clamps.

| Experiment | Multi-start | Active local margin refinement |
| --- | --- | --- |
| A — baseline | No | No |
| B — local | No | Yes |
| C — multi-start | Yes | No |
| D — combined | Yes | Yes |

Keep the path, pose, scene, TCP, controller, target speed, sampling, cost scales and predefined process window identical within each scenario. Repeat with recorded RNG seeds. Compare wall-clock planning time, number of distinct IK starts, feasible candidate count, path fraction, minimum margin (initial and whole process), bottleneck sample/joint/bound, minimum clearance, minimum singular value, maximum condition number, joint-rate peaks, TCP speed RMSE, fraction of working time within the speed band, and pose errors. Report approach margins separately and check both approach and process safety. Treat partial paths or timing failures as rejected, not as improved results.

Start with Gazebo preview (execute=false); only run simulated execution after validation. Compare planned diagnostics with measured joint/TCP feedback. Do not infer real-robot safety from Gazebo or a few sampled states.

## 8. References

- Lynch and Park, *Modern Robotics*, [Numerical inverse kinematics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/6-2-numerical-inverse-kinematics-part-1-of-2/).
- MoveIt 2 [RobotState API](https://moveit.picknik.ai/main/api/html/classmoveit_1_1core_1_1RobotState.html) and [MoveGroupInterface tutorial](https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html). These are rolling documentation; verify signatures against installed Jazzy.
- MoveIt 2 [PickIK solver guide](https://moveit.picknik.ai/main/doc/how_to_guides/pick_ik/pick_ik_tutorial.html).
- Repository [joint-margin incident](../../Incidents/FR3_JOINT_MARGIN_COST_NO_IMPROVEMENT_2026-12-07.md) and [surfacing costs and evaluation metrics](../README.md).

All six illustrations are original AI-authored SVG schematics or synthetic plots, not measured FR3 trajectories or official paper figures. The actual feasibility and performance of the proposed method remain to be tested.
