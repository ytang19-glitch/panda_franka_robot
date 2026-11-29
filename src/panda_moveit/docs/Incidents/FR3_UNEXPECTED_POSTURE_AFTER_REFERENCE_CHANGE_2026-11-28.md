# FR3: unusual posture after changing the reference path

**Date:** 2026-11-28 · **Result:** User confirmed the revised arc has the correct orientation. The original linear-path cause remains unconfirmed.

## Original case

The longer linear reference produced an unusual folded arm posture.

![Original unusual FR3 posture](../figures/fr3_unexpected_posture_2026-11-28.png)

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
  -p frame_id:=fr3_link0 \
  -p path_topic:=/fr3_reference/cartesian_path \
  -p path_type:=linear \
  -p orientation_x:=1.0 \
  -p orientation_y:=0.0 \
  -p orientation_z:=0.0 \
  -p orientation_w:=0.0 \
  -p start_x:=0.207 \
  -p start_y:=0.0 \
  -p start_z:=0.200 \
  -p goal_x:=0.207 \
  -p goal_y:=0.550 \
  -p goal_z:=0.200 \
  -p step_size:=0.005
```

## Working arc

The user reported correct orientation with this command:

![User-confirmed correct orientation with the arc reference](../figures/fr3_correct_orientation_arc_2026-11-28.png)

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

## What changed

| Property | Original linear path | Working arc |
| --- | --- | --- |
| Actual first point (m) | `(0.207, 0.000, 0.200)` | `(0.257, 0.150, 0.200)` |
| Actual final point (m) | `(0.207, 0.550, 0.200)` | `(0.207, 0.200, 0.200)` |
| Length | 550 mm | Approximately 78.54 mm |
| Quaternion, ROS `xyzw` | `(1, 0, 0, 0)` | `(1, 0, 0, 0)` |
| Observed result | Unusual posture | Correct orientation reported by user |

**Arc parameter detail:** In the inspected [generator](../../../panda_reference_trajectories/src/reference_generator_node.cpp) and [arc implementation](../../../panda_reference_trajectories/src/generators/arc_path.cpp), `start_*` defines the centre and `goal_*` is unused in arc mode. This command uses the default 0.05 m radius and angles from 0 to π/2, producing a quarter-circle in XY at constant Z. Its first point is offset from the centre.

For explicit arc settings, replace the three `goal_*` arguments with:

```bash
  -p radius:=0.05 \
  -p start_angle:=0.0 \
  -p end_angle:=1.5707963267948966
```

## Why the posture can look different

`reference_generator` defines the desired TCP path. `reference_tracker` and MoveIt choose the joint motion. A 7-DOF arm can change elbow and wrist configuration while keeping the same TCP orientation.

Both commands request the same quaternion. The arc changes the path shape, starting position and travel distance, so this working result does not isolate the cause of the earlier posture. An awkward arm configuration alone does not prove a TCP orientation error.

If it recurs, inspect the approach separately from the process path and compare the measured TCP orientation with the effective reference:

```bash
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
ros2 param get /reference_tracker keep_current_orientation
```

Run these separately in the same ROS domain while the tracker is alive. `keep_current_orientation=true` replaces the published orientation with the measured current orientation; `false` uses the path orientation.

*Arc geometry was checked against source at [48459f3a6be9](https://github.com/ytang19-glitch/panda_franka_robot/commit/48459f3a6be91fa6ed743cd2bdfdd365e897fa5e). Screenshots and the working outcome were supplied by the user; ROS/Gazebo was not rerun here. See the [terminal guide](../FR3_EXPERIMENT_TERMINAL_GUIDE.md) for setup.*
