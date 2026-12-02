# FR3 Gazebo — Terminal-by-terminal experiment guide

ROS 2 Jazzy · Gazebo · MoveIt 2 · Reference Tracker V4 · Return Home

For the longer, lower path associated with an unusual arm posture, see the [2026-11-28 incident record](../Incidents/FR3_UNEXPECTED_POSTURE_AFTER_REFERENCE_CHANGE_2026-11-28.md), including the original case and the user-confirmed working arc command and screenshot.

## 1. Workflow and version requirements

![Figure 1 — FR3 five-terminal architecture and repeatable experiment cycle](../figures/fr3_experiment_workflow.svg)

*Figure 1. Core five-terminal workflow. Terminal 6, added below, independently records measured joint-state data and generates plots. Panel B shows the experimental reset and repetition cycle.*

| Terminal | Module | Lifetime |
| --- | --- | --- |
| 1 | Gazebo + automatic controller activation | Keep running |
| 2 | MoveIt | Keep running |
| 3 | Reference Generator | Keep running |
| 4 | Reference Tracker | One invocation per experiment |
| 5 | Return Home and diagnostics | As needed; no concurrent motion |
| 6 | Experimental Evaluation and offline plotting | Start logger before Terminal 4 executes; plot after stopping logger |

**Version boundary:** Commit `48459f3` synchronized the V4 tracker, Return Home and automatic-controller launch to main. Rebuild and source the correct workspace; verify the installed executable and launch arguments before execution. Source availability is not proof of successful compilation or repeated motion.

**Simulation only:** Disconnect the physical FR3, stop any bridge to the real-robot domain, and use one motion-command owner. Never run Return Home, RViz Execute and Reference Tracker execution concurrently. Keep collision, start-state and endpoint checks enabled.

## 2. Common environment — run in every terminal

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
cd ~/panda_franka_robot
```

The discovery and Gazebo network settings above are intended for the local single-computer simulation setup. Apply consistently before starting processes, including every newly opened diagnostic or evaluation terminal. Do not use this environment for real FR3 communication. An unset ROS_DOMAIN_ID normally selects domain 0, not domain 10. Exporting variables in a new shell does not change already-running nodes.

After installing or changing local source files, rebuild before running experiments:

```bash
colcon build --symlink-install \
  --packages-select fr3_sim_bringup panda_reference_trajectories panda_moveit
source install/setup.bash
```

Verify the local features before attempting execution:

```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py --show-args
ros2 launch panda_moveit reference_tracking.launch.py --show-args
ros2 pkg executables panda_moveit
```

Look for auto_start_arm_controller, execute, repeat_count, repeat_mode, pause_between_cycles and return_home. Also verify that fr3_moveit_gazebo.launch.py and return_home.launch.py exist in the installed package. If absent, inspect the workspace version and rebuild the updated packages before proceeding. Do not overwrite uncommitted local fixes with main.

## 3. Terminal 1 — Gazebo and automatic controller

Local automatic-controller launch:

```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py \
  auto_start_arm_controller:=true \
  2>&1 | tee /tmp/fr3_gazebo_startup.log
```

Keep running. Expected startup sequence: robot spawn, joint state broadcaster activation, arm-controller load/configure/activation. No trajectory is commanded by bringup.

To start without automatic arm-controller activation:

```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py auto_start_arm_controller:=false
```

## 4. Terminal 2 — Controller verification and MoveIt

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

Expected for the local position-control setup:

```text
joint_state_broadcaster  active
fr3_arm_controller       active
```

Seven FR3 position command interfaces must be available and claimed by the arm controller. If automatic startup fails, inspect the startup log before attempting motion:

```bash
grep -Ei 'spawner|activated|failed|error|unload' /tmp/fr3_gazebo_startup.log
```

If the local YAML exists and the controller is absent, validate the YAML and, only in the isolated simulation with no competing arm controller, recover manually:

```bash
python3 -c 'import yaml; yaml.safe_load(open("src/panda_moveit/config/execution/fr3_gazebo_controllers.yaml")); print("YAML syntax: PASS")'
ros2 param set /controller_manager fr3_arm_controller.type \
  joint_trajectory_controller/JointTrajectoryController
ros2 run controller_manager spawner fr3_arm_controller \
  -c /controller_manager \
  -p "$PWD/src/panda_moveit/config/execution/fr3_gazebo_controllers.yaml"
ros2 control list_controllers
```

If already loaded but inactive, check that no competing controller owns the interfaces before activating:

```bash
ros2 control set_controller_state fr3_arm_controller active
```

Launch the local FR3 Gazebo MoveIt configuration:

```bash
ros2 launch panda_moveit fr3_moveit_gazebo.launch.py
```

Keep running. In Terminal 5 verify:

```bash
ros2 param get /move_group allow_trajectory_execution
ros2 action info /fr3_arm_controller/follow_joint_trajectory
ros2 action info /execute_trajectory
ros2 topic echo /clock --once
```

Execution requires an active arm controller, corresponding action servers, a running clock and execution permission True. Keep Gazebo and MoveIt URDF/SRDF, TCP, kinematics and joint limits consistent. Do not use a real-robot IP-address launch or click RViz Plan and Execute during tracking.

## 5. Terminal 3 — Reference Generator

The short linear path below retains the measured downward TCP orientation at the experimental home pose, avoiding the large approach rotation caused by the previous near-identity quaternion.


```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
  -p frame_id:=fr3_link0 \
  -p path_topic:=/fr3_reference/cartesian_path \
  -p path_type:=arc \
  -p orientation_x:=1.0 \
  -p orientation_y:=0.0 \
  -p orientation_z:=0.0 \
  -p orientation_w:=0.0 \
  -p start_x:=0.207 \
  -p start_y:=0.150 \
  -p start_z:=0.2 \
  -p goal_x:=0.207 \
  -p goal_y:=0.200 \
  -p goal_z:=0.2 \
  -p step_size:=0.005
```


| Property | Value |
| --- | --- |
| Reference frame | fr3_link0 |
| TCP | fr3_hand_tcp (local gripper-enabled model) |
| Start (m) | (0.307, 0.0, 0.487) |
| End (m) | (0.307, 0.1, 0.487) |
| Length | 100 mm |
| Waypoint spacing | 5 mm |
| Quaternion (xyzw) | (1, 0, 0, 0) |

Keep running. The generator republishes the same geometric path; it does not command motion or define repetition. To change the path, stop the tracker first, then replace the generator. Verify reachability for each new path.

Communication checks:

```bash
ros2 topic info /fr3_reference/cartesian_path -v
ros2 topic echo /fr3_reference/cartesian_path --once \
  --qos-durability transient_local --qos-reliability reliable
```

One publisher should exist. Zero subscribers is normal before the tracker starts.

## 6. Terminal 4 — Reference Tracker V4 and cost experiments

All commands in this section using execute or repeat parameters require a built and sourced V4 revision. Verify installed launch arguments and executable before proceeding.

### A. Preview first

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline \
  repeat_count:=2 execute:=false
```

Preview displays the first traversal only. Check Cartesian completion (100%), available planning metrics and TCP orientation. The strict interpolated execution preflight occurs when execution is requested. Each execution is independently planned and validated; the preview is not a guarantee of execution success. For measured evaluation, start Terminal 6 and confirm that its CSV contains data BEFORE running any execute:=true command.

### B. Four traversals (two round trips)

After the preview succeeds and the simulation is isolated:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo \
  application:=baseline \
  repeat_count:=4 \
  repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  execute:=true \
  cost_csv_path:=/tmp/fr3_repeat_test.csv \
  2>&1 | tee /tmp/fr3_repeat_v4.log
```



![Ping-pong reference tracking](../figures/fr3_ping_pong.svg)

The intended V4 behavior is to replan each traversal from fresh measured states, retime, validate, execute and verify the endpoint. Stop on any failure. Do not replay an old joint trajectory from the opposite endpoint.

### C. Ten baseline traversals (five round trips)

After the preceding finite repetition test has passed, return Home using Terminal 5, verify the starting state, and preview again:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo \
  application:=baseline \
  repeat_count:=10 \
  repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  execute:=true \
  cost_csv_path:=/tmp/fr3_repeat_test.csv \
  2>&1 | tee /tmp/fr3_repeat_v4.log
```
### D. Surfacing scoring experiment

Return Home and keep the same toolpath, controller settings and environment. Preview:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  repeat_count:=10 execute:=false
```

After validation:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  repeat_count:=10 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 execute:=true \
  cost_csv_path:=/tmp/fr3_repeat_surfacing.csv \
  2>&1 | tee /tmp/fr3_surfacing_execution.log
```

### E. Clamp clearance experiment (preview)

Add a collision object in MoveIt, keep it consistent with Gazebo geometry, and preview:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=clamp_avoidance \
  repeat_count:=2 repeat_mode:=ping_pong execute:=false \
  cost_csv_path:=/tmp/fr3_repeat_clamp.csv
```

Do not execute until the full simulated scene and path are validated. If the required TCP path intersects a fixture, reject it rather than relaxing the collision check.

**Cost status:** baseline, surfacing and clamp_avoidance currently select scoring presets, not an integrated active optimizer. CSVs describe planned trajectories, not measured control performance. Do not claim that changing weights improves actual motion until the weighted IK/candidate optimizer is connected and measured.

## 7. Terminal 5 — Return Home and monitoring

The local Return Home module uses MoveIt to plan a reset motion, not teleportation. Wait for the tracker to finish before commanding it.

### A. Reset the robot before a new experiment

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

Inspect the reset plan, then execute only after validation:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=true
```

Expected success indication: HOME REACHED, with measured joint position and velocity checks. The proposed home configuration is [0, -pi/4, 0, -3pi/4, 0, pi/2, pi/4] rad, defined in the local config/home_positions.yaml. Verify the actual pose before each experiment.

### B. Monitor TCP and controller feedback

Run these separately; use Ctrl+C to stop a continuous monitor:

```bash
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
ros2 topic echo /fr3_arm_controller/controller_state --field error
ros2 topic echo /joint_states --once
```

To record a run, start before motion in an additional sourced terminal:

```bash
ros2 bag record -o fr3_tracking_trial_01 \
  /joint_states /fr3_arm_controller/controller_state \
  /fr3_reference/cartesian_path /tf /tf_static /clock
```

Stop recording after execution. Use unique output paths for each trial.

### C. Inspect logs and CSV

```bash
grep -E 'TRAVERSAL|APPROACH|Replanning|START CHECK|completed|ERROR' \
  /tmp/fr3_repeat_execution.log
ls -lh /tmp/fr3_repeat_*.csv
```

V4 is intended to save per-traversal planned-cost CSVs when a path is supplied; verify the actual generated filenames and headers before analysis.

## 8. Terminal 6 — Experimental Evaluation and Data Analysis

### A. Open a new terminal and source the simulation environment FIRST

Keep Terminals 1–3 running. Disconnect the physical FR3 and stop the bridge to the real-robot domain. Do not run another motion client.

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash

export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1

cd ~/panda_franka_robot
```

Verify the domain and data sources before recording:

```bash
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
ros2 node list
ros2 topic info /joint_states --verbose
ros2 topic echo /clock --once
ros2 topic echo /joint_states --once --field header
ros2 pkg executables panda_moveit
ros2 launch panda_moveit experiment_evaluation.launch.py --show-args
```

Expected: domain 10, LOCALHOST discovery, the intended Gazebo joint-state source, advancing simulation time, and the installed experiment_logger executable. Verify the path publisher is also present in this domain. If /clock is absent or the graph contains the physical FR3 hardware interface, stop and correct the environment before proceeding.

**Local-version prerequisite:** Evaluation V1 has been built and used successfully on the user's Ubuntu workspace. At the time of this documentation update, the evaluation launch and plotting script are not present in the checked GitHub main tree. Install the local Evaluation V1 files and build the package first if they are missing; this documentation update does not upload those source files.

### B. Terminal 6 — Start a new experiment with a unique output directory

The logger is an independent, read-only ROS 2 node. Start it **before motion**, after sourcing the simulation environment and verifying the reference publisher. The logger refuses an empty output path or an existing output file to protect previous experiments.

**Recommended:** create a fresh timestamped directory for each experiment. A random suffix from mktemp also prevents conflicts if two directories are created in the same second. Use the same directory in every terminal for this trial.

```bash
mkdir -p "$HOME/fr3_experiments/evaluation"

RUN_DIR=$(mktemp -d "$HOME/fr3_experiments/evaluation/baseline_$(date +%Y%m%d_%H%M%S)_XXXXXX")

printf 'RUN_DIR=%q\n' "$RUN_DIR"
```

Copy the printed RUN_DIR assignment into Terminal 4 and, if needed, Terminal 5. Do not generate another timestamp in those terminals. If mktemp fails, stop rather than starting the logger.

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$RUN_DIR/baseline_measured.csv" \
  2>&1 | tee "$RUN_DIR/baseline_logger.log"
```

Keep Terminal 6 running. In an idle Terminal 5 (with the same environment from Section 2 and the copied RUN_DIR assignment), check:

```bash
ros2 node info /experiment_logger
ros2 param get /experiment_logger use_sim_time
wc -l "$RUN_DIR/baseline_measured.csv"
```

The CSV must contain more than one line and its row count should increase as simulation time advances. Verify the reference is received/frozen before motion; reference-dependent fields can be NaN before this happens. Restart the logger in a new directory after changing the reference.

### C. Terminal 4 — Execute while Terminal 6 records

Paste the RUN_DIR assignment printed by Terminal 6 into this shell. Check the selected recording:

```bash
echo "$RUN_DIR"
ls -lh "$RUN_DIR"
wc -l "$RUN_DIR/baseline_measured.csv"
```

Keep the logger running. Use a previously verified feasible reference and preview first:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline \
  repeat_count:=1 execute:=false \
  cost_csv_path:="$RUN_DIR/baseline_preview.csv"
```

Only after a successful preview, in isolated simulation with no competing motion owner and with measured data recording, execute one traversal. The check below also prevents accidentally reusing a directory that already contains execution output.

```bash
if [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ] \
  && [ -f "$RUN_DIR/baseline_measured.csv" ] \
  && [ "$(wc -l < "$RUN_DIR/baseline_measured.csv")" -gt 1 ] \
  && [ ! -e "$RUN_DIR/baseline_planned.csv" ] \
  && [ ! -e "$RUN_DIR/baseline_execution.log" ]; then
  (
    set -o pipefail
    ros2 launch panda_moveit reference_tracking.launch.py \
      profile:=fr3_gazebo \
      application:=baseline \
      repeat_count:=1 \
      execute:=true \
      cost_csv_path:="$RUN_DIR/baseline_planned.csv" \
      2>&1 | tee "$RUN_DIR/baseline_execution.log"
  )
else
  echo "Check RUN_DIR, measured CSV and existing outputs; do not execute."
fi
```

The file check is not a substitute for verifying the logger is still running, the simulated robot is stationary before dispatch, the preview is valid and no competing controller or real-robot bridge is active. Inspect execution and endpoint results:

```bash
grep -E 'TRAVERSAL|TCP error|completed|failed|ERROR' \
  "$RUN_DIR/baseline_execution.log"
```

Preserve failed trials and do not bypass preflight checks. A planned CSV alone does not prove execution success. After Terminal 4 finishes, stop the logger in Terminal 6 with Ctrl+C. Do not run Return Home until recording ends.

### D. Terminal 6 — Inspect and plot the same experiment

The original Terminal 6 retains RUN_DIR after the logger exits. If a new terminal is opened, paste the original assignment again.

```bash
echo "$RUN_DIR"
ls -lh "$RUN_DIR"
CSV="$RUN_DIR/baseline_measured.csv"
wc -l "$CSV"
head -n 3 "$CSV"
```

Generate full-recording plots without a target speed first:

```bash
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$CSV" \
  --out-dir "$RUN_DIR/plots"
```

```bash
xdg-open "$RUN_DIR/plots"
cat "$RUN_DIR/plots/summary.txt"
```

Install python3-matplotlib if missing. Each trial now has one directory:

| Output inside RUN_DIR | Meaning |
| --- | --- |
| baseline_preview.csv | Planned preview cost terms |
| baseline_planned.csv | Planned process cost terms; one traversal |
| baseline_execution.log | Execution status and endpoint checks |
| baseline_measured.csv | Measured joint-state time series and derived TCP/Jacobian metrics |
| baseline_logger.log | Logger diagnostics |
| plots/ | Full-recording figures and summary |
| process_plots/ | Optional verified-window speed comparison |

For older recordings, select the exact CSV explicitly, for example:

```bash
CSV="$HOME/fr3_experiments/evaluation/baseline_measured_05.csv"
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$CSV" \
  --out-dir "${CSV%.csv}_plots"
```

Alternatively, to find the most recently modified CSV in the **old flat directory**:

```bash
find "$HOME/fr3_experiments/evaluation" -maxdepth 1 -type f \
  -name 'baseline_measured_*.csv' -printf '%T@ %p\n' \
  | sort -nr | head -n 1
```

Confirm its filename, trial identity and nonempty data before plotting. The newest file may be from a failed or unfinished experiment; do not automatically pair it with an unrelated planned CSV. The shared RUN_DIR workflow above is preferred.

### D.1. Select the processing interval before target-speed comparison

The full-recording commands above intentionally omit `--target-mm-s`. The local plotting script rejects a target comparison unless both `--start` and `--end` are supplied:

```text
plot_experiment.py: error: Target comparison requires a manually verified process window
(--start and --end) and nonnegative target
```

This is an analysis-layer input validation, not a failure of Gazebo, motion execution or the CSV logger. First generate the full recording plots. Then identify the actual process segment using the reference, measured TCP positions and execution/phase evidence. Do not infer the segment solely from a flat speed trace or compare wall-clock log timestamps directly with elapsed simulation seconds.

**December 2 baseline observation — TCP speed**

![Approximate TCP speed trace reconstructed from the user's December 2 screenshot](../figures/fr3_baseline_tcp_speed_2026-12-02.svg)

*Figure. Trace reconstructed from the visible user-provided speed plot (not the original CSV or a new simulation). Time boundaries and speeds are approximate visual readings.*

| Elapsed simulation time | Approximate observed speed | Interpretation |
| --- | --- | --- |
| 0–7.7 s | Near zero | Stationary interval |
| 7.7–8.5 s | Transient with peak near 800 mm/s | Investigate; possible approach or feedback transient |
| 8.5–10.9 s | About 100–110 mm/s, with brief dips | First moving plateau; candidate approach or process segment |
| 10.9–12.3 s | Deceleration to zero and brief stop | Transition / settling candidate |
| 12.3–15.0 s | Accelerates, plateaus near 85 mm/s, then stops | Second moving segment; possible Cartesian process |
| 15–30 s | Near zero | Stationary interval |

The second plateau around 13.1–14.1 s is a **candidate** steady-speed evaluation window. The exact approach/process boundaries cannot be established from the speed image alone. Verify against the corresponding measured TCP path and execution evidence before using it. The 800 mm/s spike should not be discarded or labeled a controller fault without checking the underlying samples.

**Terminal 6 — inspect the recorded samples around the spike and plateaus:**

```bash
cd ~/fr3_experiments/evaluation
python3 - <<'PY'
import csv
import math

with open("baseline_measured_05.csv", newline="") as f:
    rows = list(csv.DictReader(f))
valid = [r for r in rows if math.isfinite(float(r["tcp_speed_m_s"]))]
for r in sorted(valid, key=lambda r: float(r["tcp_speed_m_s"]), reverse=True)[:5]:
    print("t_s =", r["time_s"],
          "speed_mm_s =", 1000 * float(r["tcp_speed_m_s"]),
          "velocity_source =", r["velocity_source"],
          "position_m =", [r[k] for k in ("tcp_x_m", "tcp_y_m", "tcp_z_m")])
PY
```

Compare reported Jacobian-based speed with timestamped TCP position differences, planned/controller velocity and the joint velocity curves. The first and second plateaus are approximately 10–11 and 8.5 times a 10 mm/s target respectively; if a plateau is verified to be the processing interval, the current baseline does not meet that target. No exact RMSE or peak magnitude is established without the CSV.

**Terminal 6 — compare only a verified interval:**

```bash
read -r -p "Enter verified process start and end (elapsed simulation seconds): " START END

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$RUN_DIR/baseline_measured.csv" \
  --out-dir "$RUN_DIR/process_plots" \
  --start "$START" --end "$END" \
  --target-mm-s 10
```

For the historical screenshot, 13.1 and 14.1 are illustrative candidate bounds only, not verified phase timestamps. To evaluate that older run instead, substitute its exact CSV and a separate output directory. Use the correct interval for the actual recording. Select comparable windows for different trials and also retain the full recording to document acceleration/deceleration and any speed spikes.

The target is an evaluation reference, **not** a command that sets the current robot speed. For measured joint velocities, TCP speed is computed as the norm of the translational Jacobian times joint velocity, $v=\|J_v(q)\dot q\|_2$. The target-speed RMSE is $\sqrt{\frac{1}{N}\sum_{k=1}^{N}(v_k-v_{\mathrm{target}})^2}$, using consistent units and the verified window. The current joint-limit-based MoveIt time parameterization does not guarantee constant TCP speed. A future Cartesian-speed-aware timing module must respect joint velocity/acceleration, pose tracking and collision constraints and pass the existing preflight checks.

Evaluation V1 does not automatically segment approach, process, pause and return-home motion. Its path error is geometric rather than a time-synchronized tracking error. Do not treat the complete recording's mean speed as the processing speed.

### E. Evidence and troubleshooting

#### Output collision — December 2 incident

```text
Output exists or is empty; choose a fresh output_csv
```

**Layer:** Evaluation / Data Storage. The launch started and the robot model loaded, but the logger exited with code 1 when reusing baseline_measured_05.csv. That file was already used in the previous trial. An empty output path triggers the same error. This is an intentional data-protection check, not a MoveIt planning or C++ build failure.

```bash
ls -lh "$HOME/fr3_experiments/evaluation/baseline_measured_05.csv"
```

Do not delete or truncate previous measurements. For a quick manual recovery, choose a genuinely unused name (06 is only an example):

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$HOME/fr3_experiments/evaluation/baseline_measured_06.csv"
```

A timestamped filename is also supported for standalone logging:

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$HOME/fr3_experiments/evaluation/baseline_measured_$(date +%Y%m%d_%H%M%S).csv"
```

For repeatable experiments use the shared RUN_DIR workflow in Sections 8B–8D instead, so the planned costs, measured data and logs have the same trial identity. No rebuild is required for an output-path conflict.

| Other log message | Interpretation |
| --- | --- |
| Publisher already registered for node name | Duplicate rosout registration; may arise from same-named nodes in one process or multiple nodes. Not the fatal error in this log. |
| Loaded robot model | Model loading succeeded. |
| No root/virtual joint specified in SRDF; assuming fixed joint | Model loader assumes fixed base; informational in this log. |
| Output exists or is empty | Fatal output-path validation for this launch. |

If duplicate-node warnings persist, inspect the graph and local processes before launching another logger:

```bash
ros2 node list | sort | uniq -c
pgrep -af '[e]xperiment_logger'
```

Stop only the confirmed previous logger in its own terminal. Do not terminate unrelated robot processes.

#### Earlier recording evidence


The user reported on December 1 that baseline_measured_04.csv contained 3,755 lines including its header (3,754 data samples, approximately 2.8 MB). The first two sample timestamps differ by 0.01 s (100 Hz for that interval). Initial reference-dependent fields were NaN, so verify later samples before drawing conclusions about path/orientation tracking.

| Symptom | Check |
| --- | --- |
| FileNotFoundError | Verify output path, trial number and logger startup |
| Output exists or is empty; choose a fresh output_csv | Create a fresh RUN_DIR or choose a new nonempty output path; preserve the old CSV |
| CSV has no measured data | Check row count, logger discovery, joint-state feedback and simulation clock |
| Target comparison requires a manually verified process window | Plot without a target first; then supply both --start and --end with a nonnegative --target-mm-s |
| ROS_DOMAIN_ID unset / SUBNET | Source environment and export domain 10 / LOCALHOST in the new terminal |
| Reference errors are NaN | Verify the path publisher and frozen reference; inspect later samples |
| No acceleration at first sample | Expected when finite differences need a previous velocity sample |

The previously observed empty CSV was followed by successful recording after the simulation environment was corrected and the logger was launched before execution. The earlier diagnostic terminal had no ROS_DOMAIN_ID set and did not discover /clock or /experiment_logger. This establishes the importance of checking both environment and recording order; it does not prove which filter rejected every earlier sample.

## 9. Repeatable experimental protocol

![Repeatable FR3 experiment protocol](../figures/fr3_experiment_cycle.svg)

| Variable | Experimental control |
| --- | --- |
| Initial joint configuration | Same measured home pose |
| Reference | Same geometry, frame, quaternion and spacing |
| Velocity and acceleration scaling | Same settings, initially 0.1 |
| Environment | Same model, payload, controller and obstacles |
| Number of traversals | Same; report forward/reverse separately |
| Application and weights | Experimental variable after optimizer integration |

Record path completion, measured TCP and joint error, minimum singular value, joint-limit margin, clearance, motion duration and failures. Preserve the distinction between measured and planned metrics. Restart the simulation if a trial changes the physical scene or other state that Return Home does not reset.

## 10. Troubleshooting

See the [illustrated posture and orientation incident](../Incidents/FR3_UNEXPECTED_POSTURE_AFTER_REFERENCE_CHANGE_2026-11-28.md) if the arm folds or the tool rotates unexpectedly after changing the reference target.

| Symptom | Check |
| --- | --- |
| Controller manager missing | ROS domain, discovery environment, Gazebo process |
| Arm controller missing | Spawner output, YAML syntax, controller type and interfaces |
| Tracker waits for path | Generator publisher, topic name, QoS, domain |
| Plan and Execute aborted | MoveIt and controller logs; active controller and action servers |
| Start state mismatch | Measured vs planned start; replan rather than disabling checks |
| Approach TCP error | Verify actual endpoint, controller tracking, model/frame and quaternion |
| Unexpected orientation flip | Compare reference quaternion with actual TCP and IK configuration |
| repeat_count unavailable | Local V4 launch/source not installed |
| return_home unavailable | Local Return Home module not installed |
| No cost-dependent trajectory change | Expected for scoring-only tracker |
| Logger exits with output-path error | See Section 8E; choose a fresh recording path |

**Validation:** The December 1 measured CSV excerpt and December 2 speed screenshot were supplied by the user. The full December 2 CSV was not available; the displayed trace is a screenshot-derived approximation, not a new experimental result. The newly documented commands were not rerun on the target Ubuntu machine during this documentation update. No source code, controller parameters or launch files were modified. Verify installed versions and individual trial results.


