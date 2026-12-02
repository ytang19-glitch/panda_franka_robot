# FR3: unusual posture after changing the reference path

**Date:** 2026-11-28 · **Result:** User confirmed the revised arc has the correct orientation. The original linear-path cause remains unconfirmed.


（Redundant IK）

## Original case

Singularity:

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

![Same TCP pose and different arm configurations; orientation diagnostic](../figures/fr3_posture_orientation_diagnosis.svg)

*Figure 3. Conceptual arm sketches and diagnostic branches; not computed FR3 configurations.*

`reference_generator` defines the desired TCP path. `reference_tracker` and MoveIt choose the joint motion. A 7-DOF arm can change elbow and wrist configuration while keeping the same TCP orientation.

Both commands request the same quaternion. The arc changes the path shape, starting position and travel distance, so this working result does not isolate the cause of the earlier posture. An awkward arm configuration alone does not prove a TCP orientation error.

### Mechanisms in the current V4 implementation

| Cause | Interpretation / relevant module |
| --- | --- |
| Requested quaternion | XYZ alone is not the target pose. Earlier near-identity reference versus downward home orientation required a rotation of about 176 degrees. This is distinct from the current incident: both the line and arc command (1,0,0,0). |
| Unconstrained approach | The [tracker](../../src/reference_tracker.cpp#L225-L263) calls setPoseTarget on the first waypoint and plans from the current state. It does not impose constant TCP orientation throughout the approach. |
| Redundant IK and path geometry | A 7-DOF arm generally has a local redundant degree of freedom for a full-rank 6D pose task. Lower, longer paths can induce folded or near-limit joint configurations even with identical TCP orientation. |
| Cost scoring only | The [tracker](../../src/reference_tracker.cpp#L398-L477) evaluates costs after planning. Joint, singularity, clearance and posture objectives are not yet integrated into IK selection. |
| Tracking or frame mismatch | Compare planned FK and measured TCP in the same frame. An unexpected actual rotation may instead arise from controller error or a mismatched TCP/model. |

The [FR3 profile](../../config/profiles/fr3_gazebo.yaml) sets keep_current_orientation=false and execution endpoint tolerances of 0.005 m and 0.02 rad. V4 verifies approach and process endpoints and replans each traversal from measured state; this does not enforce a preferred arm posture or constant approach orientation.

In a separate 600 mm linear preview, Cartesian completion was 98.76%, and the tracker rejected the incomplete path. Another baseline log recorded a minimum joint-limit margin of 0.0027203073 rad (about 0.156 degrees). These are useful diagnostic examples, not proof of the original screenshot's cause.

### Diagnostic and development priorities

If it recurs, inspect the approach separately from the process path and compare the measured TCP orientation with the effective reference:

```bash
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
ros2 param get /reference_tracker keep_current_orientation
```

Run these separately in the same ROS domain while the tracker is alive. `keep_current_orientation=true` replaces the published orientation with the measured current orientation; `false` uses the path orientation.

Compare the effective reference quaternion with TF using the sign-invariant rotation distance $e_R=2\\arccos(\\min(1,|q_{ref}^T q_{actual}|))$ for normalized quaternions. If orientation matches but the elbow is awkward, investigate joint posture/IK. If it differs, isolate the stage and compare planned versus measured motion. Return to the same home state and vary one geometry parameter at a time. Preview using:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  repeat_count:=1 execute:=false \
  cost_csv_path:=/tmp/fr3_posture_diagnosis.csv
```

Check completion, joint increments, minimum joint margin, singular values, clearance and nominal orientation error. Do not disable collision or endpoint validation.

Future improvements: orientation-constrained approach in `reference_tracker.cpp`; multi-seed pose-valid candidate selection in `optimization/weighted_ik.cpp`; continuity and preferred-posture cost in `optimization/trajectory_optimizer.cpp`; and active integration of existing singularity, joint-limit and clearance scores. These are proposals, not implemented fixes. Orientation error alone cannot rank exact IK solutions with identical tool orientation.

*Arc geometry was checked against source at [48459f3a6be9](https://github.com/ytang19-glitch/panda_franka_robot/commit/48459f3a6be91fa6ed743cd2bdfdd365e897fa5e). Screenshots and the working outcome were supplied by the user; ROS/Gazebo was not rerun here. See the [terminal guide](../FR3_EXPERIMENT_TERMINAL_GUIDE.md) for setup.*
