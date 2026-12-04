# FR3 Gazebo — Experiment Terminal Guide

ROS 2 Jazzy · MoveIt 2 · Reference Tracker V4 · Evaluation V1

![FR3 workflow](../figures/fr3_experiment_workflow.svg)

| Terminal | Function |
| --- | --- |
| T1 | Gazebo + controllers |
| T2 | MoveIt |
| T3 | Reference Generator |
| T4 | Planning, cost evaluation, execution |
| T5 | Return Home / diagnostics |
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

V4 tracking, automatic controller startup and Return Home are on GitHub main since 48459f3. This A/B workflow requires the locally installed TCP Speed V1 and Evaluation V1. Verify the launch arguments before testing:

```bash
ros2 launch panda_moveit reference_tracking.launch.py --show-args
ros2 launch panda_moveit experiment_evaluation.launch.py --show-args
```

Require timing_mode, target_tcp_speed_mm_s and speed_report in the tracking launch. A documentation update does not install missing source code.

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

For the A/B constant-speed experiment, use the 100 mm line that passed the latest TCP timing preview.

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
  -p frame_id:=fr3_link0 \
  -p path_topic:=/fr3_reference/cartesian_path \
  -p path_type:=linear \
  -p orientation_x:=1.0 \
  -p orientation_y:=0.0 \
  -p orientation_z:=0.0 \
  -p orientation_w:=0.0 \
  -p start_x:=0.307 \
  -p start_y:=0.025 \
  -p start_z:=0.487 \
  -p goal_x:=0.307 \
  -p goal_y:=0.125 \
  -p goal_z:=0.487 \
  -p step_size:=0.005
```

| Property | Value |
| --- | --- |
| TCP | fr3_hand_tcp |
| Reference frame | fr3_link0 |
| Length / spacing | 100 mm / 5 mm |
| Reference poses | 21 |
| Target speed | 10 mm/s |
| Ideal duration without ramps | 10 s |

Keep T1–T3 running for both trials. Stop the old generator before starting this one.

```bash
ros2 topic info /fr3_reference/cartesian_path -v
```

Require one publisher and verify the first/last waypoints in T4's preview. The old low-Z line caused insufficient Joint 4 margin. Do not substitute the arc/raster path into this V1 comparison.

<details>
<summary>Previous arc example (general planning only)</summary>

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

</details>

## 5. Experiment A — Original TOTG (09)

| Parameter | A — TOTG | B — TCP speed |
| --- | --- | --- |
| timing_mode | totg | tcp_speed |
| application | surfacing | surfacing |
| target_tcp_speed_mm_s | 10.0 (reference only) | 10.0 |
| Initial state | Home | Same Home |
| Reference | Section 4 | Same |
| Trial ID | 09 | 10 |

Use unused numbers throughout; verify the measured, preview, planned and speed-report files do not already exist. Keep the same model, limits, scaling factors and scene. Only the timing algorithm changes. Separate runs can choose different IK solutions, so verify comparable joint paths.

### T5 — Return Home

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

After successful preview, in isolated simulation with no other motion owner:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=true
```

Require HOME REACHED and verify the initial joint state.

### T6 — Record data

```bash
mkdir -p ~/fr3_experiments/evaluation
cd ~/fr3_experiments/evaluation
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_09.csv"
```

Keep T6 running. No RUN_DIR, mktemp or tee.

### T4 — Preview

```bash
cd ~/fr3_experiments/evaluation
ros2 param get /experiment_logger output_csv
wc -l baseline_measured_09.csv
```

Confirm the matching logger is recording growing data rows and has received/frozen the reference; use simulation time.

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_09.csv"
```

Require 100% Cartesian completion, valid samples, acceptable joint margin and clean preview exit. Preview does not guarantee execution feasibility.

### T4 — Execute

Only after successful preview, with the correct logger running, fresh output paths, real robot disconnected and no competing motion client:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_09.csv"
```

Require clean execution and endpoint verification. Stop the T6 logger with Ctrl+C. Do not include Return Home in the measured trial.

### T6 — Plot A

```bash
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_09.csv --out-dir baseline_measured_09_full
xdg-open baseline_measured_09_full
```

## 6. Experiment B — TCP Speed Optimization (10)

Keep T1–T3 unchanged.

### T5 — Return Home again

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

After successful preview and with no active motion goal:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=true
```

Verify the same measured initial joint configuration as A.

### T6 — Record new data

```bash
cd ~/fr3_experiments/evaluation
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_10.csv"
```

### T4 — Preview

```bash
cd ~/fr3_experiments/evaluation
ros2 param get /experiment_logger output_csv
wc -l baseline_measured_10.csv
```

Require the matching active logger, growing data rows and frozen reference.

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_10.csv"
```

Check TCP SPEED selected, selected_Cv, mean_mm_s, rmse_mm_s, in_band and clean preview exit. A TOTG fallback is not proof of optimization. Rejected candidates can be normal if a different candidate passes all checks.

### T4 — Execute

Only after successful preview, with the same recording and fresh output paths, isolated simulation and all validation checks enabled:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_10.csv"
```

Check timing selection again after replanning, clean traversal completion and endpoint verification. Stop T6 with Ctrl+C.

### T6 — Plot B

```bash
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_10.csv --out-dir baseline_measured_10_full
xdg-open baseline_measured_10_full
```

## 7. Latest planning evidence and diagnostics

Successful December 2 preview on the Section 4 line (execute=false):

| Planned metric | Value |
| --- | --- |
| Selected candidate | local_0.750000_1.000000_rest_to_rest |
| Original Cv | 64.55969331 |
| Selected Cv | 0.00701453 |
| Mean TCP speed | 10.08817 mm/s |
| Speed RMSE | 0.83753 mm/s |
| Time within target band | 41.2% |
| Process trajectory duration | 11.22606 s |
| Minimum joint margin | 0.72303791 rad |
| Minimum singular value | 0.16238222 |
| Invalid samples | 0 |

Earlier failures on the low-Z line were caused by Joint 4 margin (0.00445 rad at the start, below the required 0.01 rad). On the new line, some candidates violated Joint 3 acceleration limits but a valid candidate was selected. No constraints were relaxed. Preview finished cleanly; actual optimized execution and measured improvement are not yet established by the supplied evidence.

If preview or execution rejects all candidates, inspect the first constraint failure. Time scaling cannot repair an invalid joint waypoint. Do not disable validation.

<details>
<summary>Additional diagnostic commands (T5)</summary>

```bash
ros2 node info /experiment_logger
ros2 param get /experiment_logger use_sim_time
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
ros2 topic echo /joint_states --once
ros2 topic echo /fr3_arm_controller/controller_state --once
```

Stop continuous commands with Ctrl+C. See [layer-based debugging](../Debugging/README.md).

</details>

For general repeated tracking (not the A/B test), repeat_count defaults to 1, repeat_mode to ping_pong and pause_between_cycles to 0.5 s. Multiple traversals produce per-cycle planned CSVs.

![Ping-pong traversal](../figures/fr3_ping_pong.svg)

## 8. Terminal 6 — Plot results: overview first, zoom second

Stop the logger after execution. Use the exact CSV for the selected trial. Offline plotting needs neither Gazebo nor a running ROS node.

### A. Full-process overview

For a numbered trial:

```bash
cd ~/fr3_experiments/evaluation
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_09.csv --out-dir baseline_measured_09_full
xdg-open baseline_measured_09_full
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

### D. Constant TCP speed comparison — A vs. B

After **both** runs have completed, generate their full recordings in T6:

```bash
cd ~/fr3_experiments/evaluation
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_09.csv --out-dir baseline_measured_09_full
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_10.csv --out-dir baseline_measured_10_full

xdg-open baseline_measured_09_full
xdg-open baseline_measured_10_full
```

Use measured TCP position and execution evidence to locate the same physical processing region in each trial (for example, the middle 80 mm if the configured process fractions are 0.1 and 0.9). The two time windows will generally be different. Do not select windows merely because their speeds look flat.

```bash
read -r -p "TOTG process start and end (s): " A_START A_END
read -r -p "Optimized process start and end (s): " B_START B_END

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_09.csv --out-dir baseline_measured_09_process \
  --start "$A_START" --end "$A_END" --target-mm-s 10

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_10.csv --out-dir baseline_measured_10_process \
  --start "$B_START" --end "$B_END" --target-mm-s 10

xdg-open baseline_measured_09_process
xdg-open baseline_measured_10_process
```

For the local V1 comparison script, if installed, first verify that the execution produced both planned speed reports for B:

```bash
ls -lh baseline_planned_10.csv*
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_speed_comparison.py \
  --totg baseline_planned_10.csv.totg_tcp_speed.csv \
  --planned baseline_planned_10.csv.tcp_speed.csv \
  --measured baseline_measured_10.csv \
  --start "$B_START" --end "$B_END" \
  --out tcp_speed_comparison_10.png
xdg-open tcp_speed_comparison_10.png
```

This figure compares target, original TOTG planned speed, optimized planned speed and B's measured speed by spatial progress. It is not a time-synchronized tracking error, nor does it contain A's measured speed. Compare the two measured process summaries separately. The within-run planned comparison controls IK waypoint differences; separate execution trials may replan to different IK configurations, so verify comparable joint paths.

For the measured comparison, use the same physical processing region and consistent units:

$v=\|J_{\mathrm{lin}}(q)\dot q\|_2,\qquad v^*=10\ \mathrm{mm/s}$

$C_v=\frac{\sum_k m_k\Delta t_k ((v_k-v^*)/v^*)^2}{\sum_k m_k\Delta t_k}$

Here m_k marks the predefined process region. Use time weighting for irregular samples; do not include idle or approach data. The ±5% band is a proposed evaluation criterion, not a guaranteed constraint.

| Measured metric | A: TOTG | B: TCP speed | Desired |
| --- | --- | --- | --- |
| Mean TCP speed (mm/s) | Pending | Pending | 10 |
| Speed RMSE (mm/s) | Pending | Pending | Lower |
| Time within 9.5–10.5 mm/s | Pending | Pending | Higher |
| Joint velocity / acceleration peaks | Pending | Pending | Within limits |
| TCP path / orientation error | Pending | Pending | Within configured tolerance |
| Joint margin / singularity | Pending | Pending | No unacceptable degradation |
| Execution success | Pending | Preview passed; execution unverified | Both pass |

No measured improvement can be claimed until matched runs succeed. If planned speed is not constant, investigate retiming; if planned speed is constant but measured speed is not, investigate controller tracking and feedback. Repeat matched trials to assess repeatability.

### Baseline observation

![December 2 TCP speed](../figures/fr3_baseline_tcp_speed_2026-12-02.svg)

*Approximate reconstruction of the user's screenshot, not original CSV data.*

| Observation | Result |
| --- | --- |
| Speed spike near 8.4 s | ~800 mm/s; investigate feedback and planned velocity |
| First plateau | ~100–110 mm/s |
| Second plateau | ~85 mm/s |
| Candidate steady window | 13.1–14.1 s; verify phase before using |

The screenshot alone does not establish which plateau is the process or the exact RMSE. Compare Jacobian-based speed with timestamped TCP position differences. The local TCP timing V1 is an experimental improvement; its measured benefit remains unverified.

## 9. Experiment outputs

```text
evaluation/
├── baseline_measured_09.csv
├── baseline_preview_09.csv
├── baseline_planned_09.csv
├── baseline_measured_09_full/
├── baseline_measured_10.csv
├── baseline_preview_10.csv
└── baseline_planned_10.csv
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
| TCP timing: no validated candidate | Timing feasibility | Inspect joint margin and scaled dynamics; see Section 7 |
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
