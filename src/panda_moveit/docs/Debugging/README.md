# FR3 Gazebo / MoveIt 2 — Debugging Commands by Layer

Simulation only: disconnect physical FR3 and stop the real-robot bridge. Run commands individually in a separate diagnostic terminal while the relevant nodes are alive. Stop continuous echo/hz commands with Ctrl+C. All runtime checks below are observational; the planning preview does not execute motion.

## 0. Environment / workspace (B)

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
echo "$ROS_DISTRO"
echo "$AMENT_PREFIX_PATH" | tr ':' '\n'
ros2 pkg prefix panda_moveit
ros2 pkg executables panda_moveit
```

## 1. Source / build / version (B)

```bash
colcon list | grep panda_moveit
git status --short -- src/panda_moveit/
grep -nE 'repeat_count|execution v4|TRAVERSAL' src/panda_moveit/src/reference_tracker.cpp
```

After package lookup succeeds:

```bash
strings "$(ros2 pkg prefix panda_moveit)/lib/panda_moveit/reference_tracker" | grep -E 'execution v4|TRAVERSAL|repeat_count'
```

## 2. Application / launch parameters (L)

```bash
ros2 launch panda_moveit reference_tracking.launch.py --show-args
ros2 node info /reference_tracker
ros2 param get /reference_tracker execute
ros2 param get /reference_tracker repeat_count
ros2 param get /reference_tracker keep_current_orientation
ros2 param get /reference_tracker tcp_link
```

## 3. Communication / TF / state (C)

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /fr3_reference/cartesian_path --verbose
ros2 topic echo /fr3_reference/cartesian_path --once --qos-durability transient_local --qos-reliability reliable
ros2 topic info /joint_states --verbose
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
```

## 4. Motion planning / cost evaluation (P)

Run preview only after the previous motion goal is confirmed finished or canceled; use the same reference and initial state.

```bash
ros2 node info /move_group
ros2 param get /move_group use_sim_time
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  repeat_count:=1 execute:=false \
  cost_csv_path:=/tmp/fr3_debug_preview.csv \
  2>&1 | tee /tmp/fr3_debug_preview.log
```

```bash
grep -Ei 'completion|fraction|invalid_samples|SCORING ONLY|Metrics|error|failed' /tmp/fr3_debug_preview.log
cat /tmp/fr3_debug_preview.csv
```

## 5. Execution management / action routing (X)

**Current incident priority:** tracker stops after `Gazebo execution: segment 1/2`, immediately before the blocking `move_group.execute()` call. Check this layer and layers 6–7 first; start-state checks passed in the supplied log, but the action result is unknown.

```bash
ros2 param get /move_group allow_trajectory_execution
ros2 param list /move_group | grep controller
ros2 param get /move_group moveit_simple_controller_manager.controller_names
ros2 action list -t
ros2 action info /execute_trajectory
ros2 action info /fr3_arm_controller/follow_joint_trajectory
```

While the issue is occurring:

```bash
ros2 topic echo /execute_trajectory/_action/status --once
ros2 topic echo /fr3_arm_controller/follow_joint_trajectory/_action/status --once
```

Inspect Terminal 2 (move_group) for goal receipt, controller selection, rejection, timeout or result. Action discovery alone does not establish goal acceptance or completion. Status echo may wait if no status message is available.

## 6. Control / ros2_control (H)

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic info /fr3_arm_controller/controller_state --verbose
ros2 topic echo /fr3_arm_controller/controller_state --once
```

Expected: joint_state_broadcaster and fr3_arm_controller active; verify reference, feedback and error in controller state.

## 7. Simulation backend / clock (S)

```bash
ros2 topic echo /clock
ros2 topic hz /joint_states
ros2 param get /controller_manager use_sim_time
```

Verify that clock values advance, not just that messages arrive. Check Gazebo is not paused.

## 8. Evaluation / logging

```bash
ros2 node info /experiment_logger
wc -l ~/fr3_experiments/evaluation/baseline_measured.csv
tail -n 3 ~/fr3_experiments/evaluation/baseline_measured.csv
```

If the logger is installed locally, compare the same simulation experiment with it off/on, using identical starting states. Do not start another motion while a previous goal may remain active.

## 9. Inspect execution logs

```bash
grep -Ei 'START CHECK|Gazebo execution|accepted|success|completed|TRAVERSAL|TCP error|failed|aborted|timeout' ~/fr3_experiments/evaluation/baseline.log
```

Substitute the actual saved log path if different (for example /tmp/fr3_repeat_v4.log).

## Quick classification

| Symptom | Layer |
| --- | --- |
| Package missing / old binary | B — Build / environment |
| Incorrect effective parameters | L — Application / launch |
| Missing or incorrect path, TF or state | C — Communication |
| Partial path, poor IK configuration, cost scoring | P — Planning |
| Stops at segment 1/2 | X — Execution, inspect H and S |
| Inactive controller / tracking mismatch | H — Control |
| Clock not advancing | S — Simulation |
| Missing measured CSV | Evaluation |

Root cause of the current execution stall remains unconfirmed. Commands match the project interfaces inspected in source; they have not been run against the user's live ROS graph. No algorithm or controller source changes are required for these checks.
