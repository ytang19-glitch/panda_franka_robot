# FR3 Joint Margin Experiment — Four-Terminal Guide

**Objective:** Compare single-start IK (baseline) and multi-start IK (optimization) on the same FR3 surfacing raster path, with a target TCP cruise speed of 10 mm/s and fixed TCP orientation.

> Simulation only. Disconnect real hardware and use the isolated Gazebo ROS domain. This guide assumes the local FR3 multi-start IK execution update, unified bringup launch file, experiment logger and plotting script have already been installed. These local additions were not all present on GitHub main when this guide was written; a fresh clone alone is not sufficient. Do not enable execution on a preview-only version.

## 1. Terminal architecture

| Terminal | Role | When to use |
| --- | --- | --- |
| T1 | Gazebo + MoveIt2 + RViz + controllers | Start once |
| T2 | Reference trajectory generation | Start once per reference path |
| T3 | Experiment manager: planning, execution, logging, plotting | Run for each trial |
| T4 | Return Home and diagnostics | Before each execution trial, after T3 has finished |

```mermaid
flowchart TD
    T1["T1: Gazebo + MoveIt2"] --> T2["T2: Fixed raster reference"]
    T1 --> H["T4: Return Home"]
    T2 --> A["T3: A — Single-start IK"]
    H --> A
    A --> R["T4: Return Home again"]
    R --> B["T3: B — Multi-start IK"]
    T2 --> B
    B --> E["Compare planned and measured joint margins"]
    A --> E
```

## 2. Terminal 1 — Robot infrastructure

### Environment setup

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash

export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1

cd ~/panda_franka_robot
```

### Start simulation and MoveIt2

Stop any previous standalone Gazebo and MoveIt2 instances first.

```bash
ros2 launch panda_moveit fr3_experiment_bringup.launch.py
```

Keep this terminal running. The unified launch starts Gazebo and MoveIt2 together; a timed startup delay is not proof that controllers are ready.

## 3. Terminal 2 — Reference trajectory generation

### Environment setup

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash

export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1

cd ~/panda_franka_robot
```

### Check infrastructure

```bash
ros2 node list
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once
```

Confirm that `/move_group` exists, simulation time advances, and both `joint_state_broadcaster` and `fr3_arm_controller` are active.

### Generate the original raster reference

```bash
ros2 run panda_reference_trajectories reference_generator \
  --ros-args \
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

| Parameter | Value |
| --- | --- |
| Reference frame | fr3_link0 |
| Start position (x, y, z) | (307, 25, 487) mm |
| Raster width × height | 100 × 20 mm |
| Line spacing | 5 mm |
| Waypoint step | 5 mm |
| Orientation quaternion (x, y, z, w) | (1, 0, 0, 0) |
| Target TCP cruise speed (set in T3) | 10 mm/s |

Keep T2 running and unchanged for the entire A/B comparison.

## 4. Terminal 3 — Automated experiment manager

### Environment setup (every new terminal)

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash

export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1

cd ~/panda_franka_robot

export PLOT_SCRIPT="$PWD/src/panda_moveit/scripts/plot_experiment.py"
test -f "$PLOT_SCRIPT" && echo "$PLOT_SCRIPT"
```

The shell variable must be defined in T3 itself; exporting it in a different terminal does not initialize T3.

### Preflight checks

```bash
ros2 node list
ros2 control list_controllers
ros2 topic info /fr3_reference/cartesian_path
ros2 pkg executables panda_moveit | grep multi_start
ros2 launch panda_moveit multi_start_reference_tracking.launch.py --show-args
ros2 launch panda_moveit experiment_evaluation.launch.py --show-args
python3 src/panda_moveit/scripts/run_experiment.py --help
python3 "$PLOT_SCRIPT" --help
```

Stop if required files, launch arguments, controller state or reference publisher are missing. Verify that the installed version explicitly supports Gazebo execution before using `--execute`. Experiment names must be unique; change the suffix for subsequent trials.

### A/B planning previews (no motion)

Use T4 to establish Home first. Run A and B sequentially; both are previews and should leave the robot stationary.

**A — Single-start IK**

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

**B — Multi-start IK**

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

Inspect both results and logs before proceeding. B compares up to eight distinct starts under a finite search budget, including the baseline; it does not guarantee global optimality. A valid preview does not by itself establish measured motion performance.

### A/B Gazebo execution

Only proceed when both previews pass, the controllers are ready, real hardware is disconnected, and the local execution-enabled update is installed.

**Experiment A — Single-start IK**

Return Home in T4 first and wait for completion.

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

Wait until T3 finishes execution, recording and plotting. Then return Home in T4 again.

**Experiment B — Multi-start IK**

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

Keep T1 and T2 unchanged. The experiment manager should stop the logger and generate figures automatically after successful execution.

### Inspect results

```bash
cat results/joint_margin_A_execution_01/status.txt
cat results/joint_margin_B_execution_01/status.txt
ls -lh results/joint_margin_B_execution_01/
xdg-open results/joint_margin_B_execution_01/figures
```

If a trial fails, inspect the corresponding `tracker.log`, `logger.log` (if present), and `status.txt`. Do not treat a failed or incomplete experiment as a successful sample.

## 5. Terminal 4 — Return Home / reset initial configuration

### Environment setup

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash

export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1

cd ~/panda_franka_robot
```

### Check and preview the return motion

Make sure T3 is idle and no trajectory goal is active. Confirm the simulation is isolated and controllers are active.

```bash
ros2 control list_controllers
ros2 launch panda_moveit return_home.launch.py execute:=false
```

### Execute Return Home

After the preview succeeds:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=true
```

Wait for successful completion and confirm the robot is stationary before starting the next T3 experiment. Check the joint state if needed:

```bash
ros2 topic echo /joint_states --once
```

This resets the robot's joint configuration, not the entire Gazebo world. Do not execute Return Home concurrently with an experiment.

## 6. Experimental controls and evaluation

| Variable | A | B |
| --- | --- | --- |
| Application / cost configuration | surfacing | surfacing |
| Reference path and orientation | Same | Same |
| Initial robot configuration | Home | Home |
| Timing mode | tcp_speed | tcp_speed |
| Target cruise speed | 10 mm/s | 10 mm/s |
| IK search mode | baseline | multi_start |

The independent variable is the IK search mode, not the cost-function weights. Repeat trials with unique names and keep the scene, controller settings and software version unchanged.

For a planned process trajectory, define the sampled minimum joint margin as

$$
m_{\min}=\min_{k,j}\left\{q_{k,j}-q_{j,\min},\;q_{j,\max}-q_{k,j}\right\}.
$$

A larger value means the sampled trajectory stays farther from the joint limits. Compare planned against planned and measured against measured; use equivalent **process-only** time windows for measured comparisons. The approach, planning wait and return-home phases are not part of the surfacing process window. Check TCP speed, position/orientation tracking, collision clearance and execution validity before claiming an improvement.

## 7. Troubleshooting

| Symptom | Action |
| --- | --- |
| Plot script not found | Re-run T3 environment setup and verify `ls "$PLOT_SCRIPT"` |
| Duplicate package names | Add `COLCON_IGNORE` to backup directory and build with `--base-paths src` |
| Multi-start launch not found | Verify source installation, rebuild and source the overlay |
| Experiment already exists | Use a new experiment name; preserve previous data |
| Tracker success not confirmed | Read the trial's `tracker.log` |
| Robot does not move | Check whether the command is a preview or the installed planner is preview-only |
| Return Home fails | Inspect its terminal output and controller state; do not start the next trial |

If rebuilding is needed, stop running clients and use a fresh build shell with the ROS and Franka underlays sourced (not the overlay being rebuilt):

```bash
cd ~/panda_franka_robot
# If the installer-created backup directory exists:
if [ -d surfacing_patch_backups ]; then
  touch surfacing_patch_backups/COLCON_IGNORE
fi
colcon build --base-paths src --packages-select panda_moveit --symlink-install
source install/setup.bash
```

**Validation status:** This is an operational guide for the user's locally installed execution-enabled workflow. The commands have not been rerun in Gazebo as part of this documentation update. The Return Home launch interface was verified against the repository; the local multi-start and experiment-manager additions must be verified in the installed workspace.
