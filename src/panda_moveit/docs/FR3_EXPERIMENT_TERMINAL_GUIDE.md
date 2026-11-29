# FR3 Gazebo — Terminal-by-terminal experiment guide

ROS 2 Jazzy · Gazebo · MoveIt 2 · Reference Tracker V4 · Return Home

For the longer, lower path associated with an unusual arm posture, see the [2026-11-28 incident record](Incidents/FR3_UNEXPECTED_POSTURE_AFTER_REFERENCE_CHANGE_2026-11-28.md), including the original case and the user-confirmed working arc command and screenshot.

## 1. Workflow and version requirements

![Figure 1 — FR3 five-terminal architecture and repeatable experiment cycle](figures/fr3_experiment_workflow.svg)

*Figure 1. Panel A shows terminal responsibilities, command paths and measured feedback. Panel B shows the experimental reset and repetition cycle. The diagram describes the local development setup; the version requirements below still apply.*

| Terminal | Module | Lifetime |
| --- | --- | --- |
| 1 | Gazebo + automatic controller activation | Keep running |
| 2 | MoveIt | Keep running |
| 3 | Reference Generator | Keep running |
| 4 | Reference Tracker | One invocation per experiment |
| 5 | Return Home and diagnostics | As needed |

**Version boundary:** This guide records the local FR3 development workflow. At the time of writing, GitHub main still has a planning-only tracker and the Gazebo bringup only spawns the joint state broadcaster. The simulation-specific MoveIt launch, automatic arm-controller startup, V4 repeated execution and Return Home module must already be installed in the local workspace to use their commands. This documentation does not install those features.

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

The discovery and Gazebo network settings above are intended for the local single-computer simulation setup. Apply consistently before starting processes. Do not use this environment for real FR3 communication.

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

Look for auto_start_arm_controller, execute, repeat_count, repeat_mode, pause_between_cycles and return_home. Also verify that fr3_moveit_gazebo.launch.py and return_home.launch.py exist in the installed package. If absent, use the planning-only main workflow in [README](../README.md), or install the corresponding local revisions first. Do not overwrite uncommitted local fixes with main.

## 3. Terminal 1 — Gazebo and automatic controller

Local automatic-controller launch:

```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py \
  auto_start_arm_controller:=true \
  2>&1 | tee /tmp/fr3_gazebo_startup.log
```

Keep running. Expected startup sequence: robot spawn, joint state broadcaster activation, arm-controller load/configure/activation. No trajectory is commanded by bringup.

On main the plain launch command starts Gazebo and the broadcaster only:

```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py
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
  -p path_type:=linear \
  -p orientation_x:=1.0 \
  -p orientation_y:=0.0 \
  -p orientation_z:=0.0 \
  -p orientation_w:=0.0 \
  -p start_x:=0.307 \
  -p start_y:=0.0 \
  -p start_z:=0.487 \
  -p goal_x:=0.307 \
  -p goal_y:=0.1 \
  -p goal_z:=0.487 \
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

All commands in this section using execute or repeat parameters require the local V4 revision. Verify installed launch arguments and executable before proceeding.

### A. Preview first

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline \
  repeat_count:=2 execute:=false
```

Preview displays the first traversal only. Check Cartesian completion (100%), collision/limit validation and TCP orientation. Each subsequent execution is independently planned and validated; the preview is not a guarantee of execution success.

### B. Two traversals (one round trip)

After the preview succeeds and the simulation is isolated:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline \
  repeat_count:=2 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 execute:=true \
  cost_csv_path:=/tmp/fr3_repeat_two.csv \
  2>&1 | tee /tmp/fr3_repeat_execution.log
```

```text
Traversal 1: A ----------------> B
Traversal 2: A <---------------- B
```

The intended V4 behavior is to replan each traversal from fresh measured states, retime, validate, execute and verify the endpoint. Stop on any failure. Do not replay an old joint trajectory from the opposite endpoint.

### C. Ten baseline traversals (five round trips)

After two traversals have passed, return Home using Terminal 5, verify the starting state, and preview again:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline \
  repeat_count:=10 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 execute:=true \
  cost_csv_path:=/tmp/fr3_repeat_baseline.csv \
  2>&1 | tee /tmp/fr3_baseline_execution.log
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

## 8. Repeatable experimental protocol

```mermaid
flowchart TD
    A[Start Gazebo and MoveIt] --> B[Return Home and verify]
    B --> C[Select reference and application]
    C --> D[Preview and validate]
    D --> E[Execute finite repetitions]
    E --> F[Verify endpoints and save results]
    F --> B
```

| Variable | Experimental control |
| --- | --- |
| Initial joint configuration | Same measured home pose |
| Reference | Same geometry, frame, quaternion and spacing |
| Velocity and acceleration scaling | Same settings, initially 0.1 |
| Environment | Same model, payload, controller and obstacles |
| Number of traversals | Same; report forward/reverse separately |
| Application and weights | Experimental variable after optimizer integration |

Record path completion, measured TCP and joint error, minimum singular value, joint-limit margin, clearance, motion duration and failures. Preserve the distinction between measured and planned metrics. Restart the simulation if a trial changes the physical scene or other state that Return Home does not reset.

## 9. Troubleshooting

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

**Validation:** The commands document the local development setup and were not executed on the target Ubuntu machine in this documentation update. No source code, controller parameters or launch files are modified by this guide. Repeated execution and Return Home need local compilation and Gazebo validation before use.


