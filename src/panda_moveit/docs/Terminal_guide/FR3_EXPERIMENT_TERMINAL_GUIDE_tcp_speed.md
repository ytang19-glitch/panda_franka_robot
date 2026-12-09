# FR3 Gazebo — Six-Terminal Experiment Guide

ROS 2 Jazzy · MoveIt 2 · Reference tracking · Measured evaluation

![Six-terminal architecture](../figures/fr3_six_terminal_system.svg)

*Figure 1. Terminal roles and data flow. T6 receives the reference and measured feedback, then plots the saved CSV after recording closes.*

| Terminal | Purpose | When to stop |
| --- | --- | --- |
| T1 | Gazebo + simulated controllers | After the experiments |
| T2 | MoveIt planning and execution server | After the experiments |
| T3 | Fixed Cartesian reference | After the experiments; keep unchanged for A/B |
| T4 | Preview, trajectory costs, execution | Wait for each command to finish |
| T5 | Return Home / diagnostics | Finish Home before recording |
| T6 | Measured CSV recording, then offline plotting | Stop the logger after motion, before Home |

**Run order:** T1 → T2 → T3 → T5 Home → T4 preview → T6 record → T4 execute → T6 stop and plot. Repeat from Home for the next trial.

**Simulation only:** disconnect the physical FR3 and its communication bridge. T4 execution and T5 Return Home must not run together. Keep collision, trajectory and endpoint checks enabled.

## 1. Common environment — all six terminals

Run this once in each new terminal, including T6 before starting the ROS logger:

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
cd ~/panda_franka_robot
```

### Standard experiment directory — T4 and T6

All new planned CSVs, measured CSVs and plots go in:

```text
/home/yujietang/panda_franka_robot/recording/
```

After sourcing the common environment, run in **both T4 and T6**:

```bash
mkdir -p ~/panda_franka_robot/recording
cd ~/panda_franka_robot/recording
pwd
```

Use this working directory throughout the experiment. ROS launch commands use "$PWD/filename.csv" to pass an absolute output path. Python plotting commands use filenames relative to this directory. No RUN_DIR, timestamps or tee are needed.

| Path | A — TOTG | B — TCP speed |
| --- | --- | --- |
| Linear trial | 069 | 070 |
| Arc trial | arc_0test1 | arc_0test2 |

Choose unused suffixes and use the same suffix in measured, preview, planned and plotted outputs for each trial. Check for existing files before launching. Earlier CSVs in the workspace root or ~/fr3_experiments/evaluation remain where they were recorded; they are not automatically moved.

### Local implementation required

The evaluation launch and plotting script used on the Ubuntu PC were absent from the inspected GitHub `main`; its reference-tracking launch also lacked the local TCP timing arguments. This guide documents the reported local workflow. A fresh checkout needs the corresponding implementation installed before these commands can work.

Check the local interfaces once:

```bash
ros2 pkg prefix panda_moveit
ros2 launch panda_moveit reference_tracking.launch.py --show-args
ros2 launch panda_moveit experiment_evaluation.launch.py --show-args
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py --help
```

The local tracker must expose `timing_mode`, `target_tcp_speed_mm_s` and `speed_report`. Documentation changes alone do not add these arguments.

## 2. T1 — Gazebo and controllers

```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py \
  auto_start_arm_controller:=true
```

Keep T1 running. Wait for Gazebo and the arm controller to start.

## 3. T2 — MoveIt

Check the controllers before launching MoveIt:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

Expected: `joint_state_broadcaster` and `fr3_arm_controller` are active; the arm controller claims the seven FR3 position command interfaces.

```bash
ros2 launch panda_moveit fr3_moveit_gazebo.launch.py
```

Keep T2 running.

## 4. T3 — Common 100 mm linear reference

Use one generator for both A and B. The TCP orientation stays fixed. This is the higher-Z line from the latest documented successful TCP timing preview.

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
| Base / TCP | `fr3_link0` / `fr3_hand_tcp` |
| Start → goal (m) | `(0.307, 0.025, 0.487)` → `(0.307, 0.125, 0.487)` |
| Path length / waypoint spacing | 100 mm / 5 mm |
| Orientation, quaternion xyzw | `(1, 0, 0, 0)` |
| Target process speed | 10 mm/s |
| Nominal time at steady speed | 0.5 s per 5 mm; 10 s for 100 mm, excluding ramps |

The previous low-Z line starting at `(0.207, 0.150, 0.200)` failed Joint 4 margin checks. Keep the higher-Z reference above for this comparison. Stop any old generator before starting it; verify one publisher:

```bash
ros2 topic info /fr3_reference/cartesian_path -v
```

The generator defines geometry; its publication timestamps do not set trajectory speed. A complete Cartesian path does not establish timing feasibility. If this line fails validation, choose a feasible reference and repeat both trials with it. Stop the tracker and logger before changing the reference; do not substitute an arc or raster into this linear A/B test.

## 5. T5 — Return Home and diagnostics

Before each trial, finish any T4 execution and stop the previous T6 logger. Preview Home, then execute it:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

```bash
ros2 launch panda_moveit return_home.launch.py execute:=true
```

Wait for `HOME REACHED`. Use the same initial joint configuration for A and B; exclude Home motion from their measured recordings.

If startup or execution needs checking, run these in T5:

```bash
ros2 param get /move_group allow_trajectory_execution
ros2 action info /execute_trajectory
ros2 action info /fr3_arm_controller/follow_joint_trajectory
ros2 topic echo /clock --once
ros2 topic echo /joint_states --once
ros2 topic echo /fr3_arm_controller/controller_state --once
```

Expected: execution permission is true, action servers are available, and simulation time advances. For a continuous TCP monitor, run the following separately and stop it with Ctrl+C when finished:

```bash
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
```

For logger diagnostics while T6 is running:

```bash
ros2 node info /experiment_logger
ros2 param get /experiment_logger use_sim_time
```

## 6. T4 + T6 — Experiment A: TOTG

![A and B recording sequence](../figures/fr3_ab_recording_sequence.svg)

*Figure 2. Run A first, then B from the same Home. The green region shows when T6 must remain active. Trial numbers 069/070 are examples; choose unused numbers.*

Keep the reference, Home configuration, scene, joint limits, scaling factors, `application:=surfacing` and single traversal fixed. Change only `timing_mode` between A and B, along with output filenames.

### A1. T4 — Preview

Run in the recording directory (Section 1).

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_069.csv"
```

Proceed only after successful planning and validation. In TOTG mode, `10.0` is the speed comparison reference; it does not impose constant 10 mm/s motion.

### A2. T6 — Start recording

Run in the recording directory (Section 1).

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_069.csv"
```

Keep T6 running. Confirm the exact output path in `READ-ONLY logger ready`, then wait for `First measured sample recorded`. `Frozen reference: 21 poses` means the reference was received; it does not mean motion was executed.

### A3. T4 — Execute while T6 records

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_069.csv"
```

Wait for successful execution and endpoint verification. Then press **Ctrl+C in T6**, wait for `Logger closed` and clean exit, and check the saved file:

```bash
ls -lh baseline_measured_069.csv
wc -l baseline_measured_069.csv
```

Starting and stopping the logger without executing T4 can produce a stationary recording. Run only one logger, and keep each recording active until the trajectory finishes.

## 7. T4 + T6 — Experiment B: TCP speed optimization

First repeat T5 Return Home and verify the same initial configuration. Keep T1–T3 running unchanged.

### B1. T4 — Preview

Remain in the recording directory.

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_070.csv"
```

Require a validated TCP timing candidate. Check the reported selection and speed metrics (`baseline_Cv`, `selected_Cv`, `mean_mm_s`, `rmse_mm_s`, `in_band`) when available. Rejected candidates can be normal if another candidate passes all checks. A TOTG fallback is not a successful TCP speed optimization. If no candidate is validated, keep the failure record and resolve it before executing.

### B2. T6 — Start a new recording

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_070.csv"
```

Wait for the matching output path and first measured sample; leave T6 running.

### B3. T4 — Execute while T6 records

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_070.csv"
```

Check timing selection again during execution, because the execution command replans. After successful execution and endpoint verification, press **Ctrl+C in T6**. Wait for the file to close before plotting or returning Home.

### Latest documented preview evidence

Reported December 2 planning evidence for the higher-Z line, with `execute:=false`:

| Planned metric | Reported value |
| --- | --- |
| Selected candidate | `local_0.750000_1.000000_rest_to_rest` |
| Original / selected Cv | 64.55969331 / 0.00701453 |
| Mean TCP speed | 10.08817 mm/s |
| Speed RMSE | 0.83753 mm/s |
| Time within target band | 41.2% |
| Process trajectory duration | 11.22606 s |
| Minimum joint margin | 0.72303791 rad |
| Minimum singular value | 0.16238222 |
| Invalid samples | 0 |

The earlier low-Z start had a Joint 4 margin of 0.00445 rad, below the required 0.01 rad. On the higher-Z line, some candidates failed Joint 3 acceleration checks and another candidate passed; the documented run did not relax constraints. These are reported planned results, not measured execution performance. Optimized execution and measured improvement remain unverified by the supplied evidence.

## 8. T6 — Plot a recording: full overview, zoom, target comparison

Plotting reads an existing CSV and does not move the robot. Gazebo and ROS nodes are not required for offline plotting. Run each plotting command separately from `ros2 launch`. The examples below read the historical 068 CSV from the workspace root but save all new plots inside recording/. For new trials, use the matching CSV in recording/.

```bash
mkdir -p ~/panda_franka_robot/recording
cd ~/panda_franka_robot/recording
```

![Full, zoom and target-comparison views](../figures/fr3_plotting_views.svg)

*Figure 3. Plotting options for one saved CSV. The 10–20 s zoom is an example; verify the actual processing window before adding the target-speed comparison.*

### 8.1 Full recording — no target-speed argument

```bash
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  ~/panda_franka_robot/baseline_measured_068.csv \
  --out-dir baseline_measured_068_full

xdg-open baseline_measured_068_full
```

Use the full graph to locate motion, pauses and spikes. `--target-mm-s` must be omitted here: the local script rejects target comparison without both time bounds.

### 8.2 Zoom — example: 10–20 seconds

```bash
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  ~/panda_franka_robot/baseline_measured_068.csv \
  --out-dir baseline_measured_068_zoom \
  --start 10 --end 20

xdg-open baseline_measured_068_zoom
```

`10` and `20` are an example interval, not verified phase boundaries for recording 068. Replace them with values from **that recording's elapsed simulation time axis**, in seconds. These values are neither the computer clock time nor necessarily time since motion began. Do not reuse the older 590–620 s example unless that range exists in the selected CSV.

### 8.3 Compare with 10 mm/s — verified process window required

Identify the actual processing region from measured TCP position, reference geometry and execution evidence. Exclude approach, stationary periods and Return Home. Enter its verified start and end times when prompted:

```bash
read -r -p "Verified process start and end (seconds): " PROCESS_START PROCESS_END

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  ~/panda_franka_robot/baseline_measured_068.csv \
  --out-dir baseline_measured_068_process \
  --start "$PROCESS_START" --end "$PROCESS_END" \
  --target-mm-s 10

xdg-open baseline_measured_068_process
```

| Argument | Meaning |
| --- | --- |
| CSV positional argument | Existing measured CSV; use its actual path |
| `--out-dir` | Plot destination; does not create measured data |
| `--start` / `--end` | Selected elapsed simulation time interval, in seconds |
| `--target-mm-s 10` | Compare measured speed with 10 mm/s; requires both bounds and a nonnegative target |

The plotting target does not change robot speed. Phase labels are not available in the reported logger, so a speed spike or visually flat segment alone does not identify the processing phase. Use separate `_full`, `_zoom` and `_process` directories to preserve each view.

## 9. T6 — Compare the new A/B pair

After both recordings close, plot their full histories:

```bash
cd ~/panda_franka_robot/recording
python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_069.csv \
  --out-dir baseline_measured_069_full

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_070.csv \
  --out-dir baseline_measured_070_full

xdg-open baseline_measured_069_full
xdg-open baseline_measured_070_full
```

Select the **same physical processing region** in both runs. Its time bounds will generally differ. If the configured region is the middle 80 mm, for example, locate that region in each recording instead of selecting equal clock intervals or only flat-looking speeds.

```bash
read -r -p "A / TOTG verified process start and end (seconds): " A_START A_END
read -r -p "B / TCP speed verified process start and end (seconds): " B_START B_END

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_069.csv \
  --out-dir baseline_measured_069_process \
  --start "$A_START" --end "$A_END" --target-mm-s 10

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_070.csv \
  --out-dir baseline_measured_070_process \
  --start "$B_START" --end "$B_END" --target-mm-s 10

xdg-open baseline_measured_069_process
xdg-open baseline_measured_070_process
```

Compare mean speed, speed RMSE, time within 9.5–10.5 mm/s, joint velocity/acceleration peaks, TCP position/orientation error, joint margin, singularity metrics and execution success. The ±5% band is an evaluation criterion, not a guaranteed constraint. Confirm comparable joint paths: separate executions may replan to different IK configurations.

Planned costs are not measured tracking performance. Application weights score trajectories; the local TCP timing module performs the timing optimization. If planned speed varies, inspect retiming; if planned speed is constant but measured speed varies, inspect controller tracking and feedback. Do not claim improvement from the `067`/`068` filenames or from a preview alone.

For the method explanation, see [trajectory time parameterization](../Experiment/Trajectory%20Time%20Parameterization_two%20method.md).

For later repeated tracking, the documented defaults are `repeat_count:=1`, `repeat_mode:=ping_pong` and `pause_between_cycles:=0.5`; multiple traversals produce per-cycle planned CSVs. Keep the A/B commands above at one traversal.

## 9.1 Arc comparison — 0test1 vs 0test2

Use the arc reference in [Reference_trajectory.md](Reference_trajectory.md#2-arc). Stop the previous generator before changing geometry, and keep the same arc for A and B. Local TCP Speed V1 originally supported only straight lines; the arc B trial requires an installed curved-path extension that passes preview. Do not execute a rejected candidate or label a TOTG fallback as TCP optimization.

Both T4 and T6:

```bash
mkdir -p ~/panda_franka_robot/recording
cd ~/panda_franka_robot/recording
```

### Test 1 — TOTG

T5: Return Home as in Section 5. T4 preview:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_arc_0test1.csv"
```

After preview passes, T6 record:

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_arc_0test1.csv"
```

T4 execute only with the matching logger running, fresh output paths, isolated simulation and no competing motion owner:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_arc_0test1.csv"
```

Wait for verified completion and stop T6 with Ctrl+C.

### Test 2 — TCP speed

T5: Return Home again. T4 preview:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=false \
  cost_csv_path:="$PWD/baseline_preview_arc_0test2.csv"
```

Only if the curved-path preview selects a valid optimized candidate, start T6:

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$PWD/baseline_measured_arc_0test2.csv"
```

T4 execute under the same checks as Test 1:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_arc_0test2.csv"
```

Confirm optimization selection after replanning and verified endpoint completion. Stop T6.

### T6 — Plot and compare

```bash
cd ~/panda_franka_robot/recording

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_arc_0test1.csv --out-dir baseline_measured_arc_0test1_full

python3 ~/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py \
  baseline_measured_arc_0test2.csv --out-dir baseline_measured_arc_0test2_full

xdg-open baseline_measured_arc_0test1_full
xdg-open baseline_measured_arc_0test2_full
```

Plot only completed recordings. For target-speed comparison, select matching physical arc regions in both trials and use their separately verified time bounds (Section 8.3).

### Standard output structure

```text
panda_franka_robot/
└── recording/
    ├── baseline_preview_arc_0test1.csv
    ├── baseline_planned_arc_0test1.csv
    ├── baseline_measured_arc_0test1.csv
    ├── baseline_measured_arc_0test1_full/
    │   └── tcp_speed.png
    ├── baseline_preview_arc_0test2.csv
    ├── baseline_planned_arc_0test2.csv
    ├── baseline_measured_arc_0test2.csv
    └── baseline_measured_arc_0test2_full/
        └── tcp_speed.png
```

Optional planned-speed report sidecars also use the corresponding planned CSV path. Existing recordings are not moved or deleted.

## 10. Troubleshooting current commands

| Symptom | Meaning / next action |
| --- | --- |
| `FileNotFoundError: baseline_measured_068.csv` | A relative path is searched in the terminal's current directory. Use the actual historical input path or cd into recording/ for new trials. |
| CSV may be in a historical directory | Check the saved path in the logger output; list the locations with the command below. Do not assume matching numbers contain identical recordings. |
| `Target comparison requires a manually verified process window` | For a full graph or simple zoom, omit `--target-mm-s`. For target comparison, provide verified `--start` and `--end` plus `--target-mm-s 10`. |
| Plot shows only stationary data | The logger records feedback but does not execute a trajectory. Start T6, run T4 execution, then stop T6 after motion finishes. |
| Zoom is empty or misses motion | Inspect the full graph first; select an interval within this CSV's time range. |
| `ros2 launch` appears inside a Python command | Cancel the malformed command and paste recording and plotting as separate commands. A continuation backslash must be the final character on its line. |
| Output CSV already exists | Choose a new unused trial number; keep the existing recording. |
| `Publisher already registered` | Check for duplicate nodes/loggers. This warning alone did not prevent the reported `067` save. |
| `rejected samples` / `decimated samples` | The logger filtered or subsampled feedback. The counts alone do not identify the reason; inspect the local logger implementation. |
| `Frozen reference: 21 poses` | Reference received; still execute T4 while T6 records. |
| `No root/virtual joint ... Assuming fixed joint` | Fixed-base robot-model loader message. |
| `TCP timing: no validated candidate` | Do not execute that candidate. Inspect joint position margins and scaled velocity/acceleration feasibility. Retiming cannot repair a joint waypoint outside its position margin. |
| Missing timing arguments, launch file or plotting script | Source the correct local overlay and check implementation availability using Section 1. |

List new recordings and earlier recording locations:

```bash
ls -lh ~/panda_franka_robot/recording/baseline_measured_*.csv \
  ~/panda_franka_robot/baseline_measured_*.csv \
  ~/fr3_experiments/evaluation/baseline_measured_*.csv
```

If one directory has no matching files, `ls` may print a missing-pattern message for that location; inspect the files listed from the other location.

For duplicate logger diagnostics:

```bash
ros2 node list | sort | uniq -c
pgrep -af '[e]xperiment_logger'
```

Stop only a confirmed old logger in its own terminal. See [layer-based debugging](../Debugging/README.md) and the [reference-change incident](../Incidents/FR3_UNEXPECTED_POSTURE_AFTER_REFERENCE_CHANGE_2026-11-28.md) for deeper diagnosis.

**Verification scope:** command syntax and available GitHub launch/generator interfaces were checked for this documentation update. Local evaluation behavior is based on the supplied help/error output, logger output and screenshots. The commands were not executed on the Ubuntu PC; timing feasibility, phase windows and measured A/B improvement remain to be verified there.
