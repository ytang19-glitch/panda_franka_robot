# FR3 Gazebo — Experiment Terminal Guide

ROS 2 Jazzy · MoveIt 2 · Reference Tracker V4 · Evaluation V1

![FR3 workflow](../figures/fr3_experiment_workflow.svg)

| Terminal | Function |
| --- | --- |
| T1 | Gazebo + controllers |
| T2 | MoveIt |
| T3 | Reference Generator |
| T4 | Planning, cost evaluation, execution |
| T5 | Return Home / diagnostics; optional logger for quick test |
| T6 | Measured data recording / plotting (full workflow) |

**Simulation only:** disconnect the physical FR3 and stop the real-robot bridge. Use one motion-command owner. Never bypass collision, trajectory or endpoint checks.

## 1. Environment — every terminal

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
cd ~/panda_franka_robot
```

```bash
echo "$ROS_DOMAIN_ID"
ros2 pkg prefix panda_moveit
ros2 pkg executables panda_moveit
```

After source changes, rebuild in a fresh shell with only the ROS and Franka underlays sourced:

```bash
colcon build --symlink-install \
  --packages-select fr3_sim_bringup panda_reference_trajectories panda_moveit \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

V4 tracking, automatic controller startup and Return Home are on GitHub main since 48459f3. Evaluation V1 was verified locally; confirm that experiment_logger, experiment_evaluation.launch.py and scripts/plot_experiment.py are installed/present. A docs update does not install missing code.

## 2. Terminal 1 — Gazebo

```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py \
  auto_start_arm_controller:=true
```

Keep running.

## 3. Terminal 2 — MoveIt

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

Expected: joint_state_broadcaster and fr3_arm_controller active, seven FR3 position command interfaces claimed by the arm controller.

```bash
ros2 launch panda_moveit fr3_moveit_gazebo.launch.py
```

Keep running. In T5 verify:

```bash
ros2 param get /move_group allow_trajectory_execution
ros2 action info /execute_trajectory
ros2 action info /fr3_arm_controller/follow_joint_trajectory
ros2 topic echo /clock --once
```

Execution requires True permission, available action servers and advancing simulation time.

## 4. Terminal 3 — Reference Generator

Working arc example: fixed downward TCP orientation.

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
  -p start_z:=0.200 \
  -p radius:=0.05 \
  -p start_angle:=0.0 \
  -p end_angle:=1.5707963267948966 \
  -p step_size:=0.005
```

| Property | Value |
| --- | --- |
| TCP | fr3_hand_tcp |
| Arc centre (m) | (0.207, 0.150, 0.200) |
| First / last point (m) | (0.257, 0.150, 0.200) / (0.207, 0.200, 0.200) |
| Arc length | 78.54 mm |
| Quaternion (xyzw) | (1, 0, 0, 0) |

In arc mode, start_* defines the centre; goal_* is unused. Keep one generator running. Stop the tracker before changing the reference.

```bash
ros2 topic info /fr3_reference/cartesian_path -v
ros2 topic echo /fr3_reference/cartesian_path --once \
  --qos-durability transient_local --qos-reliability reliable
```

See [unexpected posture incident](../Incidents/FR3_UNEXPECTED_POSTURE_AFTER_REFERENCE_CHANGE_2026-11-28.md).

## Quick test — TCP speed optimization (T4 + T5)

**Local TCP Speed V1 + Evaluation V1 required.** The GitHub main launch file currently lacks the timing_mode and speed_report arguments, and the evaluation launch is not yet in main. Verify the locally installed version with ros2 launch panda_moveit reference_tracking.launch.py --show-args. Use a fixed-orientation single straight line (e.g. 100 mm), not raster. Source Section 1 in both terminals; simulation only. Finish Return Home before recording.

### T5 — Start logger

Use a fresh numbered trial (02 is an example). No RUN_DIR synchronization is needed.

```bash
mkdir -p "$HOME/fr3_experiments/evaluation"
cd "$HOME/fr3_experiments/evaluation"

ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_02.csv"
```

Keep running. Use only one logger (T5 or T6, not both).

### T4 — Preview and execute

```bash
cd "$HOME/fr3_experiments/evaluation"
wc -l baseline_measured_02.csv
ros2 param get /experiment_logger output_csv
```

Confirm the logger points to this exact CSV, rows are increasing and the reference is frozen. Preview first:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_02.csv"
```

Only after successful preview and timing validation, with no competing motion owner, execute:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_02.csv"
```

Before execution, check that the planned CSV and its speed-report sidecars do not already exist. Choose a new number for each trial; use the same number in both terminals. The default repeat_count=1, repeat_mode=ping_pong and pause_between_cycles=0.5 are omitted. For a matched baseline trial, keep application:=surfacing and change timing_mode:=totg in both preview and execution.

If TCP timing V1 requires rest-to-rest baseline occurs, stop: the new timing module has rejected the boundary conditions. Resolve and verify the local fix in preview before retrying; do not bypass validation. Check that TCP SPEED selected indicates the intended optimization rather than a TOTG fallback. Require clean execution and endpoint verification.

### T5 — Plot after execution

Stop the logger with Ctrl+C after T4 finishes. Then:

```bash
CSV="$HOME/fr3_experiments/evaluation/baseline_measured_02.csv"
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$CSV" --out-dir "${CSV%.csv}_full"
xdg-open "${CSV%.csv}_full"
```

For a detailed time window and target comparison, use [Section 8](#8-terminal-6--plot-results-overview-first-zoom-second) with this CSV and the verified interval from its own overview. Do not reuse another trial's time bounds.

The following sections retain the full six-terminal workflow with automatically generated trial directories for larger experiments. The quick test is an alternative, not an additional recording process.

## 5. Terminal 5 — Return Home / diagnostics

Preview first; execute only in isolated simulation with no other motion owner.

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

```bash
ros2 launch panda_moveit return_home.launch.py execute:=true
```

Expected: HOME REACHED. Complete the reset before starting the logger.

```bash
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
ros2 topic echo /joint_states --once
ros2 topic echo /fr3_arm_controller/controller_state --once
```

Run continuous monitors separately; Ctrl+C stops monitoring. See [layer-based debugging commands](../Debugging/README.md).

## 6. Terminal 6 — Start recording BEFORE execution

Source Section 1 in the new terminal. Verify domain 10, the intended simulated joint-state publisher and an advancing clock.

```bash
echo "$ROS_DOMAIN_ID"
ros2 node list
ros2 topic info /joint_states --verbose
ros2 topic echo /clock --once
```

Create one unique directory per experiment:

```bash
mkdir -p "$HOME/fr3_experiments/evaluation"
RUN_DIR=$(mktemp -d "$HOME/fr3_experiments/evaluation/baseline_$(date +%Y%m%d_%H%M%S)_XXXXXX")
printf 'RUN_DIR=%q\n' "$RUN_DIR"
```

If directory creation fails, stop. T6 owns the experiment directory; T4 and T5 retrieve its path from the running logger in Section 7. Do not generate another timestamp in those terminals.

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$RUN_DIR/baseline_measured.csv" \
  2>&1 | tee "$RUN_DIR/baseline_logger.log"
```

Keep T6 running. In T5 verify:

```bash
ros2 node info /experiment_logger
ros2 param get /experiment_logger use_sim_time
ros2 param get /experiment_logger output_csv
```

Use Section 7 to obtain the directory in T5 if needed. Require a growing CSV with more than one line, use_sim_time=true and a received/frozen reference. Restart recording in a fresh directory when changing reference.

## 7. Terminal 4 — Preview and execute

### A. Synchronize experiment directory automatically

Keep T6 recording and use the same ROS domain. Run in T4 (or T5) before previewing:

```bash
unset CSV RUN_DIR
CSV=$(LC_ALL=C timeout 10s ros2 param get /experiment_logger output_csv \
  | sed -n 's/^String value is: //p')

if [[ "$CSV" == "$HOME/fr3_experiments/evaluation/"*/baseline_measured.csv \
      && -f "$CSV" && -w "$(dirname -- "$CSV")" ]]; then
  RUN_DIR=$(dirname -- "$CSV")
  printf 'RUN_DIR=%s\n' "$RUN_DIR"
  wc -l "$CSV"
else
  unset CSV RUN_DIR
  echo "STOP: logger output path unavailable or invalid."
fi
```

Require one intended logger, a valid printed directory and more than one CSV line. Confirm the row count grows and the reference is frozen. If the query fails or is ambiguous, stop; inspect the logger and domain or copy the exact T6 assignment manually. Never proceed with an empty RUN_DIR. See [shell/path debugging](../Debugging/README.md#81-missing-run_dir-across-terminals).

### B. Preview

```bash
if [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ] && [ -w "$RUN_DIR" ]; then
  ros2 launch panda_moveit reference_tracking.launch.py \
    profile:=fr3_gazebo application:=baseline \
    repeat_count:=1 execute:=false \
    cost_csv_path:="$RUN_DIR/baseline_preview.csv"
else
  echo "STOP: synchronize RUN_DIR first."
fi
```

Check 100% completion, valid sampled states and acceptable posture. Preview is not strict interpolated execution preflight.

### C. Execute

Only after preview passes, the logger is recording, and the simulation is isolated. The guard also checks that the live logger still points to the same trial:

```bash
if [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ] \
  && [ -f "$RUN_DIR/baseline_measured.csv" ] \
  && [ "$(wc -l < "$RUN_DIR/baseline_measured.csv")" -gt 1 ] \
  && [ -f "$RUN_DIR/baseline_preview.csv" ] \
  && [ "$(LC_ALL=C timeout 10s ros2 param get /experiment_logger output_csv | sed -n 's/^String value is: //p')" = "$RUN_DIR/baseline_measured.csv" ] \
  && [ ! -e "$RUN_DIR/baseline_planned.csv" ] \
  && [ ! -e "$RUN_DIR/baseline_execution.log" ]; then
  (
    set -o pipefail
    ros2 launch panda_moveit reference_tracking.launch.py \
      profile:=fr3_gazebo application:=baseline \
      repeat_count:=1 repeat_mode:=ping_pong \
      pause_between_cycles:=0.5 execute:=true \
      cost_csv_path:="$RUN_DIR/baseline_planned.csv" \
      2>&1 | tee "$RUN_DIR/baseline_execution.log"
  )
else
  echo "Check RUN_DIR, measured CSV and existing outputs."
fi
```

```bash
grep -E 'TRAVERSAL|TCP error|completed|failed|ERROR' \
  "$RUN_DIR/baseline_execution.log"
```

Require endpoint verification and clean completion. Stop T6 with Ctrl+C after T4 finishes, before Return Home.

### D. Repeat and compare applications

![Ping-pong traversal](../figures/fr3_ping_pong.svg)

Start a fresh trial for each application or repeat count. Change the application in both preview and execution commands. Preview shows only the first traversal.

| Parameter | Options |
| --- | --- |
| repeat_count | 1; then 4 (two round trips), 10 (five round trips); maximum 100 |
| application | baseline, surfacing, welding, deburring, polishing, clamp_avoidance, pick_and_place |
| repeat_mode | ping_pong |
| pause_between_cycles | 0.5 s |

Repeated execution saves per-cycle planned CSVs with _cycle_001, etc. Preserve each trial separately. The execution guard above also rejects an existing execution log.

**SCORING ONLY:** application weights evaluate planned trajectories; they do not yet optimize IK. Compare common metrics, not weighted totals across different objectives. For clamp tests, verify actual fixture geometry in the planning scene before planning.

## 8. Terminal 6 — Plot results: overview first, zoom second

Stop the logger after execution. Use the exact CSV for the selected trial. Offline plotting needs neither Gazebo nor a running ROS node.

### A. Full-process overview

For the current trial, use CSV="$RUN_DIR/baseline_measured.csv" in the original T6 shell. For an earlier trial, specify its saved path.

**Example 1 — December 2, 14:59:41:**

```bash
CSV="$HOME/fr3_experiments/evaluation/baseline_20261202_145941_JYYPMY/baseline_measured.csv"

wc -l "$CSV"
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$CSV" \
  --out-dir "${CSV%.csv}_full"

xdg-open "${CSV%.csv}_full"
```

**Example 2 — December 2, 14:56:28:**

```bash
CSV="$HOME/fr3_experiments/evaluation/baseline_20261202_145628_xVT0Ix/baseline_measured.csv"

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$CSV" \
  --out-dir "${CSV%.csv}_full"

xdg-open "${CSV%.csv}_full"
```

Inspect the full TCP speed, joint velocity, acceleration, singularity and error curves. Identify motion intervals, stationary periods and rapid changes. Install python3-matplotlib if missing.

### B. Zoom into a selected time interval

Return to the same CSV used for the first overview. The following example selects elapsed simulation time 590–620 s, a 30 s window. Confirm the interval exists in that recording and contains the event of interest.

```bash
CSV="$HOME/fr3_experiments/evaluation/baseline_20261202_145941_JYYPMY/baseline_measured.csv"
PLOT_DIR="${CSV%.csv}_zoom_590_620"

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$CSV" \
  --out-dir "$PLOT_DIR" \
  --start 590 \
  --end 620

xdg-open "$PLOT_DIR"
```

Use zoomed plots to examine speed spikes, rapid joint changes, low singular values and small joint margins. The window is user-selected, not automatically identified as the machining phase.

### C. Compare with the target TCP speed

If the selected 590–620 s interval is verified to be the relevant process/steady-speed window, add the target-speed argument:

```bash
CSV="$HOME/fr3_experiments/evaluation/baseline_20261202_145941_JYYPMY/baseline_measured.csv"
PLOT_DIR="${CSV%.csv}_zoom_590_620"

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  "$CSV" \
  --out-dir "$PLOT_DIR" \
  --start 590 \
  --end 620 \
  --target-mm-s 10

xdg-open "$PLOT_DIR"
cat "$PLOT_DIR/summary.txt"
```

| Parameter | Purpose |
| --- | --- |
| --out-dir | Separate output directory for each view |
| --start / --end | Elapsed simulation time in seconds |
| --target-mm-s 10 | Compare against 10 mm/s; does not command robot speed |

Both time bounds are mandatory for target comparison. If the zoom includes approach, pause or return-home motion, choose a narrower verified processing interval before computing speed RMSE. V1 does not automatically segment motion phases. Use a separate output directory if preserving the earlier zoom plots.

The two CSV paths and the 590–620 s example were supplied by the user. Their contents and phase boundaries have not been independently verified.

### Baseline observation

![December 2 TCP speed](../figures/fr3_baseline_tcp_speed_2026-12-02.svg)

*Approximate reconstruction of the user's screenshot, not original CSV data.*

| Observation | Result |
| --- | --- |
| Speed spike near 8.4 s | ~800 mm/s; investigate feedback and planned velocity |
| First plateau | ~100–110 mm/s |
| Second plateau | ~85 mm/s |
| Candidate steady window | 13.1–14.1 s; verify phase before using |

The screenshot alone does not establish which plateau is the process or the exact RMSE. Compare Jacobian-based speed with timestamped TCP position differences. Constant TCP speed is a future timing improvement.

## 9. Experiment outputs

```text
evaluation/baseline_<timestamp>_<suffix>/
├── baseline_preview.csv
├── baseline_planned.csv
├── baseline_measured.csv
├── baseline_execution.log
├── baseline_logger.log
├── baseline_measured_full/
└── baseline_measured_zoom_590_620/  # example zoom
```

![Repeatable experiment protocol](../figures/fr3_experiment_cycle.svg)

Keep initial joint state, reference, model, scene, limits and controller settings fixed for comparison. Record failures as well as successes. Planned costs are not measured tracking performance.

## 10. Troubleshooting

| Error / symptom | Layer | Action |
| --- | --- | --- |
| Package not found / old binary | Build / environment | Source correct overlay; verify package prefix |
| No clock / missing logger | Communication / simulation | Verify domain 10, publisher and advancing clock |
| Cartesian completion <100% | Motion planning | Check reachability, IK, collision and limits |
| Sampled joint limit violation | Trajectory validation | Inspect position, velocity and acceleration; replan |
| Stops at segment 1/2 | Execution / control | Check action servers, controller state and MoveIt logs |
| Output exists or is empty | Evaluation / storage | Fresh RUN_DIR or unused nonempty CSV path |
| Cannot open cost CSV | Shell / storage | [Synchronize RUN_DIR from the live logger](../Debugging/README.md#81-missing-run_dir-across-terminals) |
| CSV has no measured data | Evaluation | Check logger, clock, feedback and row count |
| FileNotFoundError | Analysis | Check exact CSV path |
| Target comparison requires process window | Analysis | Supply verified --start and --end |
| Publisher already registered | ROS logging | Check duplicate nodes; not the output-path failure |
| Assuming fixed joint | Robot model | Fixed-base model-loader message |

### CSV conflict — quick recovery (T6)

```text
Output exists or is empty; choose a fresh output_csv
```

The December 2 logger launch reused baseline_measured_05.csv and exited. The safeguard prevents overwriting old data. Use the fresh RUN_DIR workflow above, or for standalone recording:

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$HOME/fr3_experiments/evaluation/baseline_measured_$(date +%Y%m%d_%H%M%S).csv"
```

No rebuild or deletion needed. If duplicate-node warnings persist:

```bash
ros2 node list | sort | uniq -c
pgrep -af '[e]xperiment_logger'
```

Stop only the confirmed old logger in its own terminal.

**Evidence:** December 1 recording: 3,754 data rows (2.8 MB), first sample interval 0.01 s; initial reference fields were NaN. December 2 plot succeeded; phase timing and spike cause remain unverified. Documentation commands have not been rerun on the target Ubuntu machine.
