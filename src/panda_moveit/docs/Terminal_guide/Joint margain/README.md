# FR3 Joint Margin — Commands and A–E Objective Ablation

**Goal:** Compare the five experiments in the A–E study: single-start baseline, maximum joint margin, maximum minimum singular value, minimum maximum condition number, and a weighted cost function. Keep the same TCP geometry, orientation and target working-pass speed of **10 mm/s**.

This single guide covers setup, reference generation, Home reset, available execution commands, recording, plotting and the A–E objective comparison. Sections 4–5 define the experiment matrix and which comparisons answer each question.

## 1. Implementation prerequisites

Use the isolated FR3 Gazebo environment. The A/B commands require the locally installed execution-enabled multi-start workflow. C, D and E additionally require active objective selection and replay of a common candidate pool; their command-line interface is not present in the inspected repository.

| Capability | Checked-in source at [dd779522](https://github.com/ytang19-glitch/panda_franka_robot/tree/dd779522fe0539f08ab86d1c609b2c10a160f7dd) | Required local addition |
| --- | --- | --- |
| Robot startup | Separate Gazebo and MoveIt launches | Unified `fr3_experiment_bringup.launch.py` is optional |
| Raster | Raster geometry exists; generator dispatches only linear/arc | Raster-enabled generator |
| Multi-start IK | Reference tracker does not select among multiple starts | Multi-start executable and `multi_start_reference_tracking.launch.py` |
| TCP-speed timing | Reference launch exposes no timing arguments | Timing extension that supports raster |
| Trial manager / feedback logger / plotting | Not present in this source snapshot | `run_experiment.py`, `experiment_evaluation.launch.py`, `plot_experiment.py` |
| Joint-limit / singularity costs | Evaluated after planning; tracker logs `SCORING ONLY` | Active ranking must be verified independently |

A fresh clone cannot run the complete local A/B experiment below. Inspect the installed interfaces before execution. Accepted arguments alone do not prove that search, ranking or timing is active.

## 2. Terminal setup and startup

| Terminal | Role |
| --- | --- |
| T1 | Gazebo + MoveIt + controllers; keep running |
| T2 | Reference generator; keep unchanged within each comparison |
| T3 | Preview, experiment execution, recording and plotting |
| T4 | Return Home and diagnostics; use between trials |

Run this environment setup in **every terminal**:

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash

export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1

cd ~/panda_franka_robot
```

### T1 — Infrastructure

With the local unified launch installed:

```bash
ros2 launch panda_moveit fr3_experiment_bringup.launch.py
```

If it is missing, use these checked-in launches in **two separate tabs**, with the environment above. This adds one terminal:

```bash
# T1: Gazebo and controllers
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py auto_start_arm_controller:=true
```

```bash
# T1b: MoveIt, after Gazebo starts
ros2 launch panda_moveit fr3_moveit_gazebo.launch.py
```

Choose one startup route. Stop old Gazebo/MoveIt instances first. The split route does not supply the local multi-start or evaluation tools.

### T4 — Readiness and Home reset

```bash
ros2 node list
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once
```

Require `/move_group`, advancing simulation time, and active `joint_state_broadcaster` and `fr3_arm_controller`. Before each execution trial, while T3 is idle:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

After the Home preview passes:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=true
```

Wait for successful completion and a stationary robot. Record the achieved joint state. Home resets the actual configuration before the approach; different first-process IK configurations remain allowed. Do not execute Home and a trial concurrently.

### T2 — Fixed raster reference

Requires the local raster-enabled generator. Run exactly one publisher:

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

| Setting | Value |
| --- | --- |
| Start XYZ | (307, 25, 487) mm |
| Width × height / row spacing | 100 × 20 mm / 5 mm |
| Geometric sample spacing | 5 mm |
| Fixed orientation, XYZW | (1, 0, 0, 0) |
| Target working-pass speed, set in T3 | 10 mm/s |

Keep T2 unchanged for all members of a comparison. Spatial waypoint spacing and publication timestamps do not set execution speed. Sharp raster turns require deceleration or rounding; assess working-pass speed separately from turns.

### T3 — Verify local interfaces

```bash
export PLOT_SCRIPT="$PWD/src/panda_moveit/scripts/plot_experiment.py"
test -f "$PLOT_SCRIPT"

ros2 topic info /fr3_reference/cartesian_path -v
ros2 pkg executables panda_moveit
ros2 launch panda_moveit multi_start_reference_tracking.launch.py --show-args
ros2 launch panda_moveit experiment_evaluation.launch.py --show-args
python3 src/panda_moveit/scripts/run_experiment.py --help
python3 "$PLOT_SCRIPT" --help
```

Require one reference publisher. Confirm the manager supports all options used below and explicitly supports Gazebo execution. Verify raster TCP-speed validation in the installed version.

Capture the source revision, local changes, installed prefix and exact command with each trial:

```bash
git rev-parse HEAD
git status --short
git diff -- src/panda_moveit src/panda_reference_trajectories
ros2 pkg prefix panda_moveit
```

A Git commit alone does not capture uncommitted local additions. Preserve those additions and effective configuration with the results.

## 3. Available A/B commands — single-start vs maximum margin

**A** uses a single process-start IK solution. **B** explores alternatives for the same first TCP pose, generates complete paths and selects the largest whole-path minimum margin among feasible candidates.

These commands cover A and B from the matrix in Section 4. The repository does not establish C/D/E selector flags; do not relabel a B run as C, D or E.

Keep `--application surfacing` for both. Changing to `baseline` application also changes scoring weights and confounds the comparison.

### A/B previews — no motion

Return Home first. Run these sequentially in T3 with unique names.

**A — Single-start:**

```bash
python3 src/panda_moveit/scripts/run_experiment.py \
  --name joint_margin_A_preview_01 \
  --planner multi_ik \
  --mode baseline \
  --application surfacing \
  --ik-candidates 8 \
  --ik-attempts 64 \
  --ik-seed 42 \
  --search-seconds 300 \
  --timing-mode tcp_speed \
  --speed 10
```

**B — Multi-start:**

```bash
python3 src/panda_moveit/scripts/run_experiment.py \
  --name joint_margin_B_preview_01 \
  --planner multi_ik \
  --mode multi_start \
  --application surfacing \
  --ik-candidates 8 \
  --ik-attempts 64 \
  --ik-seed 42 \
  --search-seconds 300 \
  --timing-mode tcp_speed \
  --speed 10
```

Check both statuses and logs. A must actually use one start, even though the shared candidate-limit setting is 8. B must report attempted seeds, distinct starts, feasible full paths, selected candidate, objective and actual timing method. These counts need not equal 8.

Verify baseline inclusion before claiming B cannot be worse on the searched pool. Finite search does not guarantee a global optimum. A TOTG fallback does not count as a successful TCP-speed trial.

### A/B execution — Gazebo feedback

Proceed after both previews pass and the installed execution-enabled workflow is verified.

**A:** Return Home in T4, wait for completion, then run in T3:

```bash
python3 src/panda_moveit/scripts/run_experiment.py \
  --name joint_margin_A_execution_01 \
  --planner multi_ik \
  --mode baseline \
  --application surfacing \
  --ik-candidates 8 \
  --ik-attempts 64 \
  --ik-seed 42 \
  --search-seconds 300 \
  --timing-mode tcp_speed \
  --speed 10 \
  --plot-script "$PLOT_SCRIPT" \
  --execute
```

Wait for execution, recording and plotting to finish. **B:** Return Home again, then run:

```bash
python3 src/panda_moveit/scripts/run_experiment.py \
  --name joint_margin_B_execution_01 \
  --planner multi_ik \
  --mode multi_start \
  --application surfacing \
  --ik-candidates 8 \
  --ik-attempts 64 \
  --ik-seed 42 \
  --search-seconds 300 \
  --timing-mode tcp_speed \
  --speed 10 \
  --plot-script "$PLOT_SCRIPT" \
  --execute
```

The manager should record feedback during execution, close the logger, then plot. Confirm that sequence; do not add a competing logger. Execution may replan, so check candidate selection and timing in the execution log again.

### Results and process-window plots

```bash
cat results/joint_margin_A_execution_01/status.txt
cat results/joint_margin_B_execution_01/status.txt
ls -lh results/joint_margin_B_execution_01/
xdg-open results/joint_margin_B_execution_01/figures
```

Read `tracker.log`, `logger.log` when present, and the reported CSV paths. A planned cost summary is not a measured recording.

If the local plotter supports the documented window options, use the actual measured CSV path and independently verified bounds for each run:

```bash
read -r -p "Measured CSV path: " MEASURED_CSV
read -r -p "Verified process start and end in elapsed seconds: " PROCESS_START PROCESS_END

python3 "$PLOT_SCRIPT" "$MEASURED_CSV" \
  --out-dir "$PWD/results/joint_margin_B_execution_01/process_figures" \
  --start "$PROCESS_START" --end "$PROCESS_END" --target-mm-s 10
```

Use a separate output directory for A. For a full-recording overview, omit both time bounds and `--target-mm-s`. Select matching physical working regions; their elapsed-time bounds usually differ. An overall 0.1–0.9 crop still includes internal raster turns.

## 4. A–E ablation design

This is the intended experiment matrix. B–E change the **trajectory-selection objective**, using the same multi-start search and the same saved feasible candidate pool.

| Experiment | IK method | Optimization / selection objective | Improvement direction |
| --- | --- | --- | --- |
| **A** | Single-start IK | Baseline: one feasible process path | Reference |
| **B** | Multi-start IK | Maximum whole-path minimum **joint margin** | Larger $M$ |
| **C** | Multi-start IK | Maximum whole-path minimum **singular value** | Larger $S$ |
| **D** | Multi-start IK | Minimum whole-path maximum **condition number** | Smaller $K$ |
| **E** | Multi-start IK | Minimum **weighted cost function** | Smaller $J_w$ under the same fixed weights |

“Maximum joint margin” in B means the worst joint at the worst process sample, not the first-point margin or an average. C and D also use the worst sample over the complete process path.

### 4.1 Precise objectives

Let $Q_i=(q_{i,0},\ldots,q_{i,N_i-1})$ be candidate process trajectory $i$, where $q_{i,k}$ is its joint configuration at sample $k$. Let $\mathcal F$ be the **same saved set** of feasible candidates for B, C, D and E. Every candidate must pass the same approach, pose, joint-limit, collision, continuity and retiming checks.

For bounded joint $j$ with model limits $q_j^{\min},q_j^{\max}$, define

$$
d_{i,k,j}=\min(q_{i,k,j}-q_j^{\min},\;q_j^{\max}-q_{i,k,j}),
\qquad M_i=\min_{k,j}d_{i,k,j}.
$$

Use the same scaled full-pose TCP Jacobian for every candidate:

$$
\bar J(q)=
\begin{bmatrix}
J_v(q)\\
LJ_\omega(q)
\end{bmatrix},\qquad L=0.30\ {\rm m},
$$

where $J_v$ and $J_\omega$ map joint velocity to TCP linear and angular velocity in a common frame. Let $\sigma_{\min}$ and $\sigma_{\max}$ be its smallest and largest of six singular values. Define

$$
S_i=\min_k\sigma_{\min}(\bar J(q_{i,k})),\qquad
K_i=\max_k\frac{\sigma_{\max}(\bar J(q_{i,k}))}
{\sigma_{\min}(\bar J(q_{i,k}))}.
$$

At exact rank loss, use $K_i=\infty$. With radians treated as dimensionless, the scaled singular values have length units and $K_i$ is dimensionless. Keep the same TCP link, reference point, frame and $L$ across all runs.

| Experiment | Selection from $\mathcal F$ |
| --- | --- |
| B | $Q_B=\operatorname*{arg\,max}_{Q_i\in\mathcal F}M_i$ |
| C | $Q_C=\operatorname*{arg\,max}_{Q_i\in\mathcal F}S_i$ |
| D | $Q_D=\operatorname*{arg\,min}_{Q_i\in\mathcal F}K_i$ |
| E | $Q_E=\operatorname*{arg\,min}_{Q_i\in\mathcal F}J_w(Q_i)$ |

A uses its single-start baseline path. Include that path in $\mathcal F$ when feasible, so B–E can be compared against it. Record a deterministic tie-break rule, such as the smallest saved candidate ID.

**C and D are different objectives.** C raises the weakest singular value; D reduces a ratio. A lower condition number does not necessarily mean a larger minimum singular value because the maximum singular value can change too. Report both metrics for all five experiments.

### 4.2 E — weighted objective

For this study, define E using the existing normalized trajectory cost terms and the fixed surfacing coefficients:

$$
J_w(Q)=5C_{\rm joint}(Q)+10C_{\rm singularity}(Q)
+10C_{\rm clearance}(Q)+3C_{\rm smoothness}(Q)
+5C_{\rm limit}(Q)+10C_{\rm orientation}(Q)+0C_{\rm wrist}(Q).
$$

The terms respectively penalize joint movement, poor Jacobian conditioning, insufficient clearance, configuration roughness, insufficient joint-limit margin, orientation error and wrist restriction. Use the normalization and aggregation implemented in the [tracker](../../../src/reference_tracker.cpp), rather than summing quantities with arbitrary units.

This formula specifies the intended E treatment; the checked-in tracker currently **reports** it after planning. E requires the local selector to minimize it across the same saved pool. Save the effective formula, normalization, thresholds and configuration with each result.

The checked-in `desired_joint_margin` is **0.20 rad**, `desired_sigma` is **0.10** in the scaled units, and surfacing enables the singularity threshold mode. Threshold penalties can be zero for all candidates. Log each component and its weighted contribution; do not assume a nonzero weight produces a selection effect.

A weighted objective permits trade-offs. E need not have the best individual $M$, $S$ or $K$. Compare the same physical metrics across A–E; weighted totals from different weight configurations are different objectives.

### 4.3 Corresponding comparisons

| Comparison | What changes | Question answered |
| --- | --- | --- |
| **A → B** | Single-start baseline to multi-start maximum-margin selection | Does the complete multi-start margin strategy improve margin? |
| **B ↔ C** | Same candidates; margin objective vs weakest-singular-value objective | What margin/weak-direction trade-off does the objective create? |
| **C ↔ D** | Same candidates; absolute weakest singular value vs condition-number ratio | How do these two singularity criteria select different postures? |
| **B ↔ D** | Same candidates; margin objective vs condition-number objective | What is the margin/conditioning trade-off? |
| **E ↔ B/C/D** | Same candidates; weighted objective vs each individual objective | Does the weighted objective provide a useful compromise? |
| **A ↔ B/C/D/E** | Baseline vs each complete method | What is the overall benefit relative to single-start IK? |

A→B changes both search and selection. B–E isolate selection only when their candidate pool is identical. Technically, this A–E matrix is an **objective comparison** within the ablation study. A component-removal ablation of E would additionally compare E against E without the joint-limit term, E without the singularity term, etc.; those are separate optional experiments.

### 4.4 Execution sequence and command availability

1. Establish Home and keep the raster reference, orientation, TCP, scene, joint limits, timing target and validation settings fixed.
2. Generate the single-start A baseline and one multi-start pool using a recorded seed, attempt count and time limit. Save full candidate trajectories, baseline ID, validation outcomes and effective settings.
3. Evaluate every feasible candidate under all B–E metrics on equivalent process sampling. Rank the **same saved pool** four ways. Do not regenerate a different pool for each objective.
4. Save selected candidate IDs and the complete ranking table. Preview the selected A–E trajectories and validate their actual timing before execution.
5. Execute each selected trajectory from Home, with a new run ID and feedback recording. If execution replans, preserve the selected start/path or explicitly report the change; a replan to another candidate breaks the intended treatment.
6. Repeat with paired seeds, for example **42, 43, 44, 45, 46**. Balance execution order across repeats and retain failures and timeouts in the results.

| Experiment | Commands / support |
| --- | --- |
| A | Section 3: `--mode baseline` |
| B | Section 3: `--mode multi_start`, with verified maximum-margin selection |
| C | Requires local selector support for maximizing $S_i$ on the saved pool |
| D | Requires local selector support for minimizing $K_i$ on the saved pool |
| E | Requires local selector support for minimizing the specified $J_w$ on the saved pool |

The inspected repository contains no verified C/D/E CLI or saved-pool replay interface. This document defines their objectives and required procedure; it does not claim those modes are installed. Add their exact commands after inspecting the local selector. Do not pass invented mode names, change `application` to represent these objectives, or treat `SCORING ONLY` as active selection.

Keep candidate-count sweeps and score-only weight checks as secondary diagnostics. They do not replace the A–E matrix in this section.

## 5. Common evaluation and result table

Use the complete process, including the first process point and internal turns, for geometric and worst-case metrics. If the first joint configuration $q_0$ is fixed, then $M(Q)\leq\min_jd_{0,j}$; a bottleneck there can cap later improvement. A fixed TCP pose does not require identical joint configurations on a redundant arm.

Validate the approach separately. For speed, identify matching physical working-pass regions in each measured recording, exclude approach/waiting/Home, and report turns and ramps separately. An overall 0.1–0.9 crop does not remove internal raster turns.

**Fill planned and measured tables separately.** The entries below are pending results.

| Metric | A: baseline | B: joint margin | C: minimum singular value | D: condition number | E: weighted cost |
| --- | --- | --- | --- | --- | --- |
| Whole-path minimum joint margin $M$ (rad) ↑ | pending | pending | pending | pending | pending |
| 5th percentile / mean sample margin (rad) ↑ | pending | pending | pending | pending | pending |
| Whole-path minimum singular value $S$ ↑ | pending | pending | pending | pending | pending |
| Whole-path maximum condition number $K$ ↓ | pending | pending | pending | pending | pending |
| Weighted score $J_w$, using the same E definition ↓ | pending | pending | pending | pending | pending |
| Working-pass speed RMSE (mm/s) ↓ | pending | pending | pending | pending | pending |
| Time within 9.5–10.5 mm/s (%) ↑ | pending | pending | pending | pending | pending |
| Maximum TCP position/orientation error ↓ | pending | pending | pending | pending | pending |
| Minimum collision clearance (m) ↑ | pending | pending | pending | pending | pending |
| Peak joint velocity / acceleration | pending | pending | pending | pending | pending |
| Search time / ranking time / process duration (s) | pending | pending | pending | pending | pending |
| Execution success / attempted trials | pending | pending | pending | pending | pending |

Evaluate $J_w$ for every trajectory with the same fixed coefficients, even when a different objective selected it. Hard validity requirements still apply regardless of which scalar objective improves.

Save run IDs, source/local patch, pool ID, seed, attempted/distinct/feasible counts, selected candidate, tie-break rule, first-process margin, bottleneck sample/joint/bound, actual timing method, trajectory files, feedback CSVs and verified process windows.

Use the same Jacobian convention and spatial sampling across B–E. Time-weight feedback speed statistics when intervals are irregular. Report paired changes across seeds with variability and success counts; five seeds are an initial sample, not proof of statistical significance. A planned improvement does not establish measured tracking improvement.

## 6. Troubleshooting

| Symptom | Action |
| --- | --- |
| Missing multi-start, manager or logger | Check Section 1 and the installed overlay; a documentation update does not install local additions |
| `Invalid path_type: raster` | Installed generator lacks raster dispatch; use the required local revision |
| Accepted option but unchanged behavior | Inspect effective parameters and ranking/timing call paths |
| `SCORING ONLY` | Cost is diagnostic; Section 4.2 defines E's required active ranking |
| Minimum margin unchanged | Locate the bottleneck; check fixed first-process joints, inactive penalty and search diversity |
| TCP timing rejected or TOTG fallback | Record failure; resolve feasibility before calling it a successful TCP-speed trial |
| Plot script missing | Define `PLOT_SCRIPT` in T3 and check the actual file |
| Target comparison requires a process window | Supply verified start/end bounds; omit the target for a full overview |
| Existing experiment name or CSV | Choose a fresh suffix; preserve earlier results |
| Robot stationary in measured data | Confirm execution occurred while the correct feedback logger was active |
| Return Home fails | Inspect controllers and logs; wait for a valid reset before another trial |

If rebuilding is needed, stop running clients and use a fresh shell with the ROS and Franka underlays sourced, without the overlay being rebuilt:

```bash
cd ~/panda_franka_robot
if [ -d surfacing_patch_backups ]; then
  touch surfacing_patch_backups/COLCON_IGNORE
fi
colcon build --base-paths src --packages-select panda_moveit --symlink-install
source install/setup.bash
```

## 7. Sources and validation scope

- [Reference tracker](../../../src/reference_tracker.cpp) and [launch interface](../../../launch/reference_tracking.launch.py)
- [Surfacing weights](../../../config/applications/surfacing.yaml), [default thresholds](../../../config/cost_weights.yaml), [joint-limit penalty](../../../src/cost_functions/joint_limit_cost.cpp)
- [Single-start vs multi-start study](../../Record/Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/README.md)
- [Singularity-aware study](../../Record/Third%20Multi-start%20IK%20%2B%20Singularity-aware%20Trajectory%20Selection/README.md)
- [Cost on/off and fixed-start diagnosis](../../Record/Experiment%20log/Cost_Function_On_Off_Fixed_Start_2026-12-10.md)

Checked-in interfaces and scoring definitions were inspected at the snapshot in Section 1. C/D/E selection and candidate-pool replay are specified experiment requirements, not verified installed modes. The local manager, multi-start planner, evaluation and plotting interfaces require the installed-workspace preflight. These commands have not been rerun in Gazebo as part of this documentation update; raster timing feasibility and measured improvement remain to be established.
