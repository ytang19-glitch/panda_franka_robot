# FR3 incident record: unexpected orientation or arm posture after changing the reference path

**Recorded:** 2026-11-28  
**Status:** User confirmed a working arc command and correct orientation; the cause of the original linear-path posture remains unisolated.  
**Context:** FR3 simulation, ROS 2 Jazzy, MoveIt 2, `reference_generator` and `reference_tracker`.

Changing the reference to a longer, lower linear path was followed by an unusual folded arm posture. The screenshot below records the observation. The command keeps the same quaternion as the short-path example in the terminal guide, so this incident must not automatically be classified as a changed tool-orientation command. Cartesian position, tool orientation, and the arm's joint configuration need separate checks.

**Working follow-up:** The user subsequently supplied an arc command and a second screenshot, reporting correct orientation. See [the working arc example](#6-user-confirmed-working-arc-configuration). The earlier linear-path command and image remain below for comparison.

## 1. Evidence supplied for this incident

![User-supplied screenshot showing the FR3 in an unusual folded posture after changing the reference path](../figures/fr3_unexpected_posture_2026-11-28.png)

*Figure 1. Original screenshot supplied with the report. It shows a folded arm configuration beside a green reference line. The image alone does not establish the TCP quaternion, joint angles, collision clearance, a singularity, or whether the displayed model is a planned preview or the simulated robot state.*

The supplied terminal output ends at the incomplete fragment `[INFO] [1795904641.95884`. No full generator result, tracker command, Cartesian completion fraction, initial joint state, TF measurement, or execution result was supplied. Those values are not reconstructed here.

### Exact reported generator command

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

This publishes a geometric `nav_msgs/msg/Path`; it does not specify a speed, a duration, or a joint posture. The command's geometry is

$$
\mathbf p(s)=(0.207,\;0.550s,\;0.200)\ \mathrm m,\qquad 0\le s\le1.
$$

The path length is 0.550 m. The current linear generator is expected to produce 111 waypoints, including both endpoints, with a nominal 5 mm spacing. This count is derived from source and parameters, not recovered from the truncated log.

### What changed relative to the documented short path

The comparison below uses the reference in [FR3_EXPERIMENT_TERMINAL_GUIDE.md](../FR3_EXPERIMENT_TERMINAL_GUIDE.md). That example is a comparison reference; a successful run immediately before the original incident was not supplied.

| Parameter | Documented short-path example | Reported incident command |
| --- | --- | --- |
| Frame | `fr3_link0` | `fr3_link0` |
| Topic | `/fr3_reference/cartesian_path` | `/fr3_reference/cartesian_path` |
| Start XYZ (m) | `(0.307, 0.000, 0.487)` | `(0.207, 0.000, 0.200)` |
| Goal XYZ (m) | `(0.307, 0.100, 0.487)` | `(0.207, 0.550, 0.200)` |
| Length | 0.100 m | 0.550 m |
| Quaternion, ROS `xyzw` | `(1, 0, 0, 0)` | `(1, 0, 0, 0)` |
| Nominal spacing | 0.005 m | 0.005 m |

The new line is 100 mm closer to the base along X, 287 mm lower, and 5.5 times as long. These changes alter the approach target and the sequence of feasible joint configurations even though the quaternion is unchanged. Endpoint distance alone cannot establish reachability of the complete fixed-orientation path.

## 2. Which module controls what

| Component | Responsibility | Relevance to this incident |
| --- | --- | --- |
| `reference_generator` | Creates and publishes the desired end-effector poses | Defines the line, frame and requested quaternion; does not select elbow or wrist posture |
| `reference_tracker` | Receives the path, prepares effective waypoints and calls MoveIt | Can preserve current orientation instead of using the published quaternion; plans approach and process segments |
| MoveIt / IK | Finds joint configurations for the effective Cartesian targets | A 7-DOF arm can have different joint configurations for the same TCP pose |
| Controller / Gazebo | Tracks a timed joint trajectory if execution is requested by an execution-capable client | Measured motion must be distinguished from RViz trajectory playback |

**Version boundary:** Source was inspected at [commit `d20a7124fd75`](https://github.com/ytang19-glitch/panda_franka_robot/commit/d20a7124fd756d0c08e72e334691175fe6a71479). At that revision, the repository's `reference_tracker` is planning-only and explicitly rejects `execute=true`. The terminal guide also describes a local V4 execution workflow that is not present in that source revision. The locally installed tracker version and its command were not supplied for this incident.

### Generator behavior verified in source

The [generator node](../../../panda_reference_trajectories/src/reference_generator_node.cpp) reads and normalizes the quaternion, copies it to the goal, and publishes the path every second. The [linear interpolation](../../../panda_reference_trajectories/src/generators/linear_path.cpp) assigns `pose.orientation = start.orientation` to every waypoint. There is no orientation change along this generated line and no live TF lookup in the generator.

The quaternion `(1, 0, 0, 0)` in ROS `xyzw` order is a 180-degree rotation about X relative to the reference frame, with rotation matrix `diag(1, -1, -1)`. It points the TCP +Z axis toward base -Z when the frame is `fr3_link0`. The physical tool direction still depends on the TCP/tool definition. A zero `w` component is valid here.

Do not replace it with identity `(0, 0, 0, 1)` as a generic fix. Also, `(0, 1, 0, 0)` points TCP +Z downward but has a different rotation about that axis. Both downward-pointing tools can require different wrist configurations. Negating all four quaternion components preserves the same physical rotation.

### Tracker behavior verified in source

The [tracker](../../src/reference_tracker.cpp) and [FR3 Gazebo profile](../../config/profiles/fr3_gazebo.yaml) distinguish two modes:

| Effective parameter | Orientation used for planning |
| --- | --- |
| `keep_current_orientation=false` | Normalized orientation from each received path pose |
| `keep_current_orientation=true` | Current measured TCP orientation copied into every waypoint |

The C++ fallback is `true`; the `fr3_gazebo` profile sets it to `false`. Therefore, inspect the effective runtime value rather than inferring behavior from the generator arguments alone. With current-orientation mode, the sampled orientation can differ between runs if the initial robot state differs.

With `move_to_start=true`, the tracker first uses a pose target to plan the approach to the first waypoint. It then seeds the Cartesian segment from the planned approach endpoint. The approach is not specified as a straight Cartesian line, and this code does not impose a constant-orientation path constraint on that approach. Inspect approach motion separately from motion along the reference line.

Application costs are evaluated **after** Cartesian planning and retiming. Changing joint, singularity or orientation scoring weights does not currently select a different posture or modify MoveIt's objective. A zero collision scoring weight also does not disable collision checking. The scoring implementation is not evidence that active posture optimization is connected.

## 3. Diagnostic interpretations to test

| Possible explanation | Evidence needed | Current conclusion |
| --- | --- | --- |
| TCP orientation is correct but the arm has a folded posture | FK/TF orientation matches the effective reference; joint configuration looks unusual | Plausible; screenshot alone is insufficient |
| The lower, longer path requires difficult joint configurations | Completion fraction, joint-limit margins, scaled Jacobian metrics and clearance along the full path | Plausible; feasibility is unconfirmed |
| Approach IK selects an undesirable configuration | Initial joints, approach endpoint joints and playback of the approach alone | Plausible; no approach trajectory supplied |
| A joint discontinuity or configuration change occurs | Adjacent planned joint samples and time-aligned measured joint states | Not established by a single image |
| Wrong frame, TCP link, publisher or orientation mode | Published message, TF, endpoint identity and effective parameters | Must be checked |
| Controller tracking differs from the plan | Compare planned FK with measured TCP and controller feedback | Applicable only if execution actually occurred |

For a normalized measured quaternion `q_measured` and effective target `q_target`, use the sign-invariant rotation error

$$
e_R=2\arccos\!\left(\min\!\left(1,\left|q_{\mathrm{target}}^Tq_{\mathrm{measured}}\right|\right)\right).
$$

Compare the same TCP in the same frame. A small orientation error with an awkward elbow posture points toward configuration selection; a large error calls for checking the effective reference, model and execution stage. During an unconstrained approach, a temporary orientation difference can occur even if the process segment follows its target orientation.

## 4. Capture the missing evidence

Use the isolated simulation environment from the terminal guide. The commands below assume Gazebo and MoveIt are already running in domain 10. Apply the same environment in each diagnostic terminal. No bridge to the physical FR3 is needed for this direct-topic setup.

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
cd ~/panda_franka_robot
```

### A. Identify the installed package and effective inputs

Stop the tracker before replacing the generator, and stop the old generator before starting another. While the new generator is running:

```bash
ros2 pkg prefix panda_moveit
ros2 pkg prefix panda_reference_trajectories
git rev-parse HEAD
git status --short
ros2 launch panda_moveit reference_tracking.launch.py --show-args
ros2 topic info /fr3_reference/cartesian_path --verbose
ros2 topic echo /fr3_reference/cartesian_path nav_msgs/msg/Path \
  --qos-reliability reliable --qos-durability transient_local \
  --once > /tmp/fr3_incident_reference.yaml
```

Confirm one intended publisher, frame `fr3_link0`, the reported endpoints, and quaternion `(1, 0, 0, 0)` throughout. A topic or domain remap does not transform coordinates. The source checkout's Git revision does not by itself prove which binary an overlay installed; preserve local modifications and package prefixes too.

While the tracker node is alive, use another terminal to query:

```bash
ros2 param get /reference_tracker tcp_link
ros2 param get /reference_tracker keep_current_orientation
ros2 param get /reference_tracker move_to_start
ros2 param get /reference_tracker execute
```

The one-shot tracker exits after preview; parameter queries must run before it exits.

### B. Record the initial measured state

Before starting each comparison:

```bash
ros2 topic echo /joint_states --once > /tmp/fr3_incident_initial_joints.yaml
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
```

Save a TF sample including its quaternion, then stop `tf2_echo` with Ctrl+C. Confirm the tracker actually uses `fr3_hand_tcp`; measuring `fr3_hand` while planning for another TCP introduces a tool-transform difference. Do not assume the documented home orientation is the current measurement.

### C. Preview and collect planned metrics

For the inspected repository version, use its supported planning-only launch:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  cost_csv_path:=/tmp/fr3_incident_planned_metrics.csv \
  2>&1 | tee /tmp/fr3_incident_preview.log
```

The profile supplies `execute=false`. This revision does not expose an `execute` launch argument. For a locally modified V4, verify its arguments and explicitly select preview mode using that version's interface.

`surfacing` enables orientation scoring in the inspected version. Inspect completion, approach playback, process playback, `invalid_samples`, joint-limit margin, minimum scaled singular value, maximum condition number and maximum nominal orientation error. The CSV summarizes the **planned process segment**, excluding the approach; it does not contain measured tracking errors or prove approach quality. Jacobian metrics use angular-row scaling by `characteristic_length`, so compare runs with the same scaling and model.

Capture `/display_planned_path` to retain joint samples for checking increments between adjacent points and computing FK along both segments. If a local execution-capable client is separately used, record measured feedback as well:

```bash
ros2 bag record -o /tmp/fr3_incident_trial_01 \
  /fr3_reference/cartesian_path /display_planned_path \
  /joint_states /fr3_arm_controller/controller_state \
  /tf /tf_static /clock
```

Start recording before planning, stop it after the observation, and choose a fresh output name per trial. A planning-only preview does not move the measured robot. Full Cartesian completion and sampled collision checks do not certify continuous clearance, constant approach orientation, or exact Cartesian tracking after retiming.

## 5. Controlled comparison plan

Begin each preview from the same measured initial joint configuration, with the same model, scene, effective orientation mode, planner settings and timing scales. On the inspected planning-only tracker the robot should remain stationary; if the initial state changes, restore and verify it before comparing.

| Trial | X (m) | Z (m) | Goal Y (m) | Quaternion `xyzw` | Purpose |
| --- | --- | --- | --- | --- | --- |
| A | 0.307 | 0.487 | 0.100 | `(1, 0, 0, 0)` | Re-establish the documented short-path comparison |
| B | 0.207 | 0.487 | 0.100 | Same | Change only X relative to A |
| C | 0.207 | 0.200 | 0.100 | Same | Change only height relative to B |
| D | 0.207 | 0.200 | 0.550 | Same | Change only length relative to C; reported incident geometry |

All trials start at Y = 0, end at the same X/Z as their start, and use `step_size=0.005`. Stop and inspect any incomplete or rejected preview. After identifying the first troublesome geometry, hold that geometry fixed and compare the requested orientation against a freshly measured orientation, with `keep_current_orientation=false` for both runs. Changing geometry and quaternion together would make the cause harder to identify.

Repeat suspect previews from the same state to assess planner variability. Record where the posture appears: during the approach, at the process start, along the line, or only during execution. A future remedy may involve choosing a better approach configuration, integrating posture-aware IK or candidate optimization, or revising an infeasible task pose. These are proposed follow-ups, not implemented fixes.

## 6. User-confirmed working arc configuration

**Follow-up on 2026-11-28:** The user supplied the following command and screenshot, stating that this is the correct command and orientation. This is a user-confirmed working example for the revised arc task. It does not establish which change caused the original long linear path to produce an undesirable posture.

![User-confirmed correct FR3 orientation with the revised arc reference](../figures/fr3_correct_orientation_arc_2026-11-28.png)

*Figure 2. User-supplied follow-up screenshot showing the posture reported as correct. The image records that observation; no numerical TCP error or complete execution log was supplied.*

### Exact user-confirmed command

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

### What this command generates

The [node](../../../panda_reference_trajectories/src/reference_generator_node.cpp) and [arc implementation](../../../panda_reference_trajectories/src/generators/arc_path.cpp) were checked at [commit `48459f3a6be9`](https://github.com/ytang19-glitch/panda_franka_robot/commit/48459f3a6be91fa6ed743cd2bdfdd365e897fa5e) for this follow-up. The arc branch calls `generateArcPath(start, radius, start_angle, end_angle, step_size)`. It does not pass `goal`.

| Property | Effective value in the inspected implementation |
| --- | --- |
| Arc plane | XY, with constant Z |
| Centre from `start_*` | `(0.207, 0.150, 0.200)` m |
| Default `radius` | `0.05` m |
| Default `start_angle` | `0.0` rad |
| Default `end_angle` | `1.5707963267948966` rad, or 90 degrees |
| Actual first waypoint | `(0.257, 0.150, 0.200)` m |
| Actual final waypoint | `(0.207, 0.200, 0.200)` m |
| Constant quaternion, ROS `xyzw` | `(1, 0, 0, 0)` |
| Arc length | Approximately 0.07854 m |
| Expected waypoint count | 17, including both endpoints |
| `goal_x`, `goal_y`, `goal_z` | Read by the node but unused by the arc branch |

Thus, in arc mode, `start_*` names the **centre**, not the first point on the curve. The supplied `goal_*` values happen to match this default quarter-circle's endpoint, but they do not determine it. Counts and coordinates above are derived from source, not from a captured published message.

The geometry is

$$
\mathbf p(\theta)=(0.207+0.05\cos\theta,\;0.150+0.05\sin\theta,\;0.200)\ \mathrm m,
\qquad 0\le\theta\le\frac{\pi}{2}.
$$

For a reproducible equivalent command under this implementation, replace the three unused `goal_*` arguments with explicit arc parameters, keeping every other argument unchanged:

```bash
  -p radius:=0.05 \
  -p start_angle:=0.0 \
  -p end_angle:=1.5707963267948966
```

This parameter block is an equivalent configuration derived from source; the complete command above is the one the user reported running. The generator keeps orientation fixed in the base frame throughout the arc; it does not rotate the tool to follow the arc tangent.

### Interpretation of the working result

| Item | Original reported case | User-confirmed working case |
| --- | --- | --- |
| Path type | Linear | Arc |
| Generated first point (m) | `(0.207, 0.000, 0.200)` | `(0.257, 0.150, 0.200)` |
| Generated final point (m) | `(0.207, 0.550, 0.200)` | `(0.207, 0.200, 0.200)` |
| Geometric length | 550 mm | Approximately 78.54 mm |
| Commanded quaternion | `(1, 0, 0, 0)` | `(1, 0, 0, 0)` |
| User observation | Unusual arm posture | Correct orientation/posture |

The quaternion is unchanged. Path shape, generated start position and path extent all changed, while the initial joint state and effective tracker parameters were not recorded. The new result supports keeping this arc as a working reference example; it does not prove a quaternion correction, isolate the original cause, or validate the entire long linear path. Sections 2–5 retain the earlier source-revision boundary and diagnostic plan.

## 7. Resolution record

| Item | State at documentation time |
| --- | --- |
| Original linear command and screenshot | Preserved in Section 1 |
| Working arc command and second screenshot | Supplied by user; preserved in Section 6 |
| Orientation/posture of the revised arc | Reported correct by user |
| Constant orientation in generator source | Confirmed by inspection |
| Same commanded quaternion as short-path guide | Confirmed by comparison |
| Actual published incident message | Not supplied |
| Installed tracker version and effective parameters | Not supplied |
| Measured initial state and TCP orientation | Not supplied |
| Complete-path feasibility / joint continuity | Not established |
| Original linear-path root cause | Open; several task parameters changed together |
| Working alternative reference | User-confirmed arc; same quaternion as original |

Update this section after collecting logs, TF, trajectories and controlled comparisons. Record the successful correction together with the original failing case and its measured outcome.

Related reading: [terminal workflow](../FR3_EXPERIMENT_TERMINAL_GUIDE.md), [application scoring limitations](../GAZEBO_APPLICATION_GUIDE.md), and [earlier orientation-mismatch investigation](../../../../docs/panda_Bugs%20and%20solution/FR3_Cartesian_Orientation_Flip.md). The earlier note describes historical generator defaults; the explicit quaternion and inspected source in this record take precedence for this incident.

**Validation of this documentation update:** Source and parameter inspection, plus the user's command, screenshots and reported working arc result. ROS/Gazebo was not run here; the original linear-path cause remains unconfirmed.

