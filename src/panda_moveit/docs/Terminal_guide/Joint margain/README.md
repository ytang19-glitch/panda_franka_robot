# FR3 Joint Margin — Commands and Ablation Experiments

**Goal:** Increase the minimum joint-limit margin over the complete process path while keeping the same TCP geometry, orientation and target working-pass speed of **10 mm/s**.

This single guide covers setup, reference generation, Home reset, preview, execution, recording, plotting and controlled ablations.

## 1. Implementation prerequisites

Use the isolated FR3 Gazebo environment. The main A/B procedure requires the user's locally installed execution-enabled multi-start workflow.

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

## 3. A/B commands — single-start vs multi-start

**A** uses a single process-start IK solution. **B** explores alternatives for the same first TCP pose, generates complete paths and selects the largest whole-path minimum margin among feasible candidates.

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

## 4. Ablation matrix

| Study | Treatments | Question |
| --- | --- | --- |
| Main A/B | Single-start vs multi-start, limit 8 | Does the combined search-and-selection strategy help? |
| Candidate count | Multi-start, limits 2 / 4 / 8 | How sensitive is performance to search size? |
| Scoring control | One saved trajectory, joint-limit weight 0 / 5 | Does only the reported score change? |
| Active cost, if implemented locally | Same saved feasible pool, ranking weight 0 / 5 | Does the joint-limit term change path selection? |
| Optional singularity objective | Same saved pool, margin ranking vs documented margin + singularity ranking | Does added conditioning improve while preserving margin and speed? |

Keep path, orientation, TCP, scene, Home, limits, sampling, timing mode and all unrelated weights fixed. The checked-in surfacing weights are joint **5**, singularity **10**, collision **10**, smoothness **3**, joint-limit **5**, orientation **10**, wrist **0**. Save effective local values and thresholds.

The last two studies require an actual ranking interface. The inspected manager documentation does not establish its flags. Do not assume a post-planning score is an optimizer input.

### 4.1 Candidate-count commands

Define this helper in T3. It runs previews only:

```bash
run_margin_preview() {
  local candidate_limit="$1"
  local ik_seed="$2"
  local repeat_label="$3"
  python3 src/panda_moveit/scripts/run_experiment.py \
    --name "joint_margin_K${candidate_limit}_seed${ik_seed}_${repeat_label}_preview" \
    --planner multi_ik \
    --mode multi_start \
    --application surfacing \
    --ik-candidates "$candidate_limit" \
    --ik-attempts 64 \
    --ik-seed "$ik_seed" \
    --search-seconds 300 \
    --timing-mode tcp_speed \
    --speed 10
}
```

Return Home, then run sequentially:

```bash
run_margin_preview 2 42 r01
run_margin_preview 4 42 r01
run_margin_preview 8 42 r01
```

For feedback comparisons, use the Section 3 execution command with the corresponding candidate count, seed and a new execution name. Reset Home before **every** execution.

The strongest count comparison takes the first 2/4/8 candidates from one saved pool with a common baseline. A common seed alone does not guarantee identical prefixes when stopping rules or validation failures differ. If the interface cannot replay a pool, report separate searches under the same attempt/time limits. Record actual feasible counts; larger requested counts need not produce better results.

### 4.2 Seeds and repeats

Use seeds **42, 43, 44, 45, 46** as an initial planning study. For every seed, repeat both Section 3 A/B commands with matching settings and unique names. The count-study previews can use:

```bash
for ik_seed in 43 44 45 46; do
  run_margin_preview 2 "$ik_seed" r01
  run_margin_preview 4 "$ik_seed" r01
  run_margin_preview 8 "$ik_seed" r01
done
```

For measured repeats, balance order, for example A→B then B→A, and reset Home each time. Same-seed repeats assess run variability; different seeds also assess search variability. Five seeds are an initial sample, not proof of statistical significance.

Report paired changes per seed, variability, runtime and success counts. Retain failed and timed-out trials in the denominator.

### 4.3 Weight 0 vs 5 — reproducible scoring control

The checked-in reference launch declares neither `joint_limit_cost_weight` nor timing arguments. Its tracker uses TOTG, then reports costs. Passing undeclared argument names does not establish an ablation.

Use this separate no-motion diagnostic with the checked-in tracker. In T2, stop the raster generator and start this supported linear reference:

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
  -p frame_id:=fr3_link0 \
  -p path_topic:=/fr3_reference/cartesian_path \
  -p path_type:=linear \
  -p orientation_x:=1.0 -p orientation_y:=0.0 \
  -p orientation_z:=0.0 -p orientation_w:=0.0 \
  -p start_x:=0.307 -p start_y:=0.025 -p start_z:=0.487 \
  -p goal_x:=0.307 -p goal_y:=0.125 -p goal_z:=0.487 \
  -p step_size:=0.005
```

Return Home, then in T3:

```bash
mkdir -p recording
test ! -e "$PWD/recording/joint_margin_score_control_01.csv" && \
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing execute:=false \
  repeat_count:=1 \
  cost_csv_path:="$PWD/recording/joint_margin_score_control_01.csv"
```

Use a new suffix if the file exists. After successful preview, rescore the **same** single-row process summary using the fixed surfacing weights:

```bash
python3 - "$PWD/recording/joint_margin_score_control_01.csv" <<'PY'
import csv
import math
import sys

with open(sys.argv[1], newline="", encoding="utf-8") as stream:
    rows = list(csv.DictReader(stream))
if len(rows) != 1:
    raise SystemExit("Expected one process-summary row; check the CSV schema.")
row = rows[0]

def number(key):
    value = float(row[key])
    if not math.isfinite(value):
        raise SystemExit(f"Non-finite field: {key}")
    return value

if number("invalid_samples") != 0:
    raise SystemExit("Invalid trajectory samples: not a valid trial.")
weights = {
    "joint": 5.0, "singularity": 10.0, "clearance": 10.0,
    "smoothness": 3.0, "orientation": 10.0, "wrist": 0.0,
}
base = sum(weight * number(term) for term, weight in weights.items())
penalty = number("joint_margin")
margin = number("min_joint_margin_rad")
print("joint_limit_weight,rescored_total,min_joint_margin_rad")
for weight in (0.0, 5.0):
    print(f"{weight:.1f},{base + weight * penalty:.10g},{margin:.10g}")
PY
```

Both rows must have the **same minimum margin**, because geometry is unchanged. The total difference is $5C_{\mathrm{limit}}$, which is zero when the penalty is inactive. Totals under different weights are different objectives; compare physical metrics when assessing paths.

This is a negative control for scoring, not an active optimization or 10 mm/s experiment. Keep it separate from the raster A/B study.

### 4.4 Active ranking-cost ablation

When a local selector really uses the term:

1. Save one feasible candidate pool, including its baseline, and the effective ranking formula.
2. Rank that same pool with joint-limit weight **0.0**, then **5.0**, keeping all other settings fixed. Save the exact supported command or configuration override.
3. Compare selected candidate identity and the physical metrics below. If the same path is selected, report no selection change.
4. For singularity ranking, reuse the pool and document its coefficient, normalization and joint-margin requirement. Do not also change search size or geometry.

A strict max-min-margin selector may ignore `joint_limit_cost_weight` altogether. Verify its call path before claiming a weight sweep. The checked-in tracker alone cannot perform this active ablation.

## 5. Evaluation and result sheet

For process sample $k$ and bounded joint $j$, with angles and limits in radians:

$$
d_{k,j}=\min(q_{k,j}-q_j^{\min},q_j^{\max}-q_{k,j}),\qquad
m_k=\min_j d_{k,j},\qquad M(Q)=\min_k m_k.
$$

The intended multi-start selection is $Q^*=\arg\max_{Q\in\mathcal F}M(Q)$ over the finite feasible pool $\mathcal F$. Include the first process point and all internal turns. If its joints $q_0$ are fixed, $M(Q)\leq m(q_0)$; a first-point bottleneck can cap improvement.

The soft penalty uses $[\max(0,1-d_{k,j}/m_{\mathrm{desired}})]^2$, with checked-in `desired_joint_margin=0.20` rad. It is zero above that threshold. Lowering its average is different from maximizing $M$, and the soft threshold is distinct from a hard feasibility margin.

| Record for each paired trial | A | B | Change |
| --- | --- | --- | --- |
| Run ID / revision and local patch / seed | pending | pending | — |
| Requested / distinct / feasible candidates; selected ID | pending | pending | — |
| Objective / effective weights / actual timing mode | pending | pending | — |
| Planned $M$ / measured $M$ (rad) | pending | pending | B − A |
| First-process margin / bottleneck sample, joint, bound | pending | pending | — |
| 5th percentile / mean of $m_k$ (rad) | pending | pending | B − A |
| Minimum singular value / maximum condition number | pending | pending | B − A |
| Working-pass speed RMSE (mm/s) / time in 9.5–10.5 mm/s (%) | pending | pending | B − A |
| TCP position/orientation error / minimum clearance | pending | pending | B − A |
| Joint velocity/acceleration peaks / process duration | pending | pending | B − A |
| Search time / execution success / failure reason | pending | pending | B − A |
| Trajectory, feedback CSV and verified process windows | pending | pending | — |

Larger margin and minimum singular value, and smaller maximum condition number, are desirable. Use the same TCP Jacobian, frame and scaling throughout. Joint margin alone does not establish singularity avoidance.

Evaluate full-process geometric validity and the approach separately. Assess speed on matching physical working-pass regions, reporting turns and ramps separately. Compare planned against planned and measured against measured; exclude waiting and Home. Match spatial sampling for geometry statistics and use time weighting when feedback intervals vary.

No results are asserted by this template. Report failed trials, fallback timing and unavailable pool replay explicitly.

## 6. Troubleshooting

| Symptom | Action |
| --- | --- |
| Missing multi-start, manager or logger | Check Section 1 and the installed overlay; a documentation update does not install local additions |
| `Invalid path_type: raster` | Installed generator lacks raster dispatch; use the required local revision |
| Accepted option but unchanged behavior | Inspect effective parameters and ranking/timing call paths |
| `SCORING ONLY` | Cost is diagnostic; use Section 4.3 to distinguish rescoring from selection |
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

Checked-in interfaces and the summary CSV schema were inspected at the snapshot in Section 1. The local manager, multi-start planner, evaluation and plotting interfaces require the installed-workspace preflight. These commands have not been rerun in Gazebo as part of this documentation update; raster timing feasibility and measured improvement remain to be established.
