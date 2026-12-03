# FR3 Gazebo — Experiment Terminal Guide

ROS 2 Jazzy · MoveIt 2 · Reference Tracker V4 · Evaluation V1

![FR3 workflow](../figures/fr3_experiment_workflow.svg)

| Terminal | Function |
| --- | --- |
| T1 | Gazebo + controllers |
| T2 | MoveIt |
| T3 | Reference Generator |
| T4 | Planning, cost evaluation, execution |
| T5 | Return Home / diagnostics; optional logger |
| T6 | Measured data recording / plotting |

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

## 6. Terminal 6 — Record measured data

Use the same simulation environment (Section 1). Finish Return Home first. T5 may be used instead of T6; run only one logger.

```bash
mkdir -p ~/fr3_experiments/evaluation
cd ~/fr3_experiments/evaluation
```

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_02.csv"
```

Keep running. Use a new, unused number for each experiment (02, 03, 04, ...). No RUN_DIR, timestamp or tee is required.

## 7. Terminal 4 — Preview and execute

```bash
cd ~/fr3_experiments/evaluation
ros2 param get /experiment_logger output_csv
wc -l baseline_measured_02.csv
```

Confirm the exact matching CSV, increasing data rows, simulation time and frozen reference. Use the same trial number in every command.

### A. Original planning — TOTG

Preview:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline execute:=false \
  cost_csv_path:="$PWD/baseline_preview_02.csv"
```

Execute only after successful preview, with the logger running, real robot disconnected and no competing motion owner:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline execute:=true \
  cost_csv_path:="$PWD/baseline_planned_02.csv"
```

### B. TCP speed optimization — 10 mm/s

Use a separate unused trial number (03 here); start the logger with baseline_measured_03.csv. TCP Speed V1 and Evaluation V1 must be installed locally; the new timing arguments and evaluation launch are not yet on GitHub main. Verify with ros2 launch panda_moveit reference_tracking.launch.py --show-args. Use a fixed-orientation single straight line, not raster.

Preview:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_03.csv"
```

Execute only after successful preview and validation, with the matching logger recording:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_03.csv"
```

Before any execution, verify the preview succeeded, the intended CSV is recording and planned output files (including speed-report sidecars) do not exist. If TCP timing V1 requires rest-to-rest baseline occurs, stop and resolve the boundary-condition problem in preview. Check the selected timing candidate; TOTG fallback is not an optimization success.

For a fair timing comparison, repeat with application:=surfacing, speed_report:=true and timing_mode:=totg, using the same reference, initial state and controller settings but a fresh trial number.

### C. Repeat and compare

![Ping-pong traversal](../figures/fr3_ping_pong.svg)

| Parameter | Default / options |
| --- | --- |
| repeat_count | 1; 4 or 10 for repeated traversals (maximum 100) |
| repeat_mode | ping_pong |
| pause_between_cycles | 0.5 s |

Defaults can be omitted. Multiple traversals save per-cycle planned CSVs. Application weights score trajectories but do not yet optimize IK; the local TCP timing module is a separate active optimization.

Require clean execution and endpoint verification. Stop the logger with Ctrl+C before Return Home. ROS launch already writes diagnostic logs under ~/.ros/log; saving a separate terminal log is optional.

## 8. Terminal 6 — Plot results: overview first, zoom second

Stop the logger after execution. Use the exact CSV for the selected trial. Offline plotting needs neither Gazebo nor a running ROS node.

### A. Full-process overview

For a numbered trial:

```bash
cd ~/fr3_experiments/evaluation
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_02.csv --out-dir baseline_measured_02_full
xdg-open baseline_measured_02_full
```

For an earlier trial, specify its saved path.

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
evaluation/
├── baseline_measured_02.csv
├── baseline_preview_02.csv
├── baseline_planned_02.csv
├── baseline_measured_02_full/
├── baseline_measured_03.csv
├── baseline_preview_03.csv
└── baseline_planned_03.csv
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
| Output exists or is empty | Evaluation / storage | Choose an unused numbered CSV path |
| Cannot open cost CSV | Shell / storage | Check directory and write permission; [historical RUN_DIR issue](../Debugging/README.md#81-missing-run_dir-across-terminals) |
| CSV has no measured data | Evaluation | Check logger, clock, feedback and row count |
| FileNotFoundError | Analysis | Check exact CSV path |
| Target comparison requires process window | Analysis | Supply verified --start and --end |
| Publisher already registered | ROS logging | Check duplicate nodes; not the output-path failure |
| Assuming fixed joint | Robot model | Fixed-base model-loader message |

### CSV conflict — quick recovery (T6)

```text
Output exists or is empty; choose a fresh output_csv
```

The December 2 logger launch reused baseline_measured_05.csv and exited. The safeguard prevents overwriting old data. Choose a new unused number:

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$HOME/fr3_experiments/evaluation/baseline_measured_04.csv"
```

No rebuild or deletion needed. If duplicate-node warnings persist:

```bash
ros2 node list | sort | uniq -c
pgrep -af '[e]xperiment_logger'
```

Stop only the confirmed old logger in its own terminal.

**Evidence:** December 1 recording: 3,754 data rows (2.8 MB), first sample interval 0.01 s; initial reference fields were NaN. December 2 plot succeeded; phase timing and spike cause remain unverified. Documentation commands have not been rerun on the target Ubuntu machine.
