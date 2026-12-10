# T3 Reference Commands — Line, Arc and Raster

Generate a fixed-orientation Cartesian reference for the FR3 using ROS 2 Jazzy. Run **one** of the three commands below in Terminal 3 and keep it running while Terminal 4 previews or tracks the path.

| Setting | Value |
| --- | --- |
| Executable | `panda_reference_trajectories reference_generator` |
| Reference frame | `fr3_link0` |
| Published topic / message | `/fr3_reference/cartesian_path` / `nav_msgs/msg/Path` |
| Fixed orientation, quaternion **xyzw** | `(1.0, 0.0, 0.0, 0.0)` |
| Position and spacing units | Metres |
| Angle units | Radians |
| `step_size:=0.005` | Approximately 5 mm between waypoints |

**Changing paths:** finish the current T4 command and stop its recording, press **Ctrl+C in T3**, then start the new generator. Parameters are read at startup. Keep the selected reference unchanged during an A/B comparison.

## 1. Prepare Terminal 3

Run once in each new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
cd ~/panda_franka_robot
```

## 2. Line — 100 mm along +Y

This is the command from the supplied terminal output: 21 waypoints, including both endpoints.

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
| First point (m) | `(0.307, 0.025, 0.487)` |
| Last point (m) | `(0.307, 0.125, 0.487)` |
| Length | 100 mm |
| Expected startup message | `linear Cartesian reference generated with 21 waypoints.` |

Use `path_type:=linear` for a line. Change `start_x/y/z` and `goal_x/y/z` to change its endpoints.

## 3. Arc — 50 mm radius, 90 degrees in XY

In arc mode, **`start_x/y/z` specify the circle centre**. The first waypoint is calculated from the radius and start angle. `goal_x/y/z` are unused.

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
  -p frame_id:=fr3_link0 \
  -p path_topic:=/fr3_reference/cartesian_path \
  -p path_type:=arc \
  -p orientation_x:=1.0 \
  -p orientation_y:=0.0 \
  -p orientation_z:=0.0 \
  -p orientation_w:=0.0 \
  -p start_x:=0.307 \
  -p start_y:=0.075 \
  -p start_z:=0.487 \
  -p radius:=0.050 \
  -p start_angle:=0.0 \
  -p end_angle:=1.5707963267948966 \
  -p step_size:=0.005
```

| Property | Value |
| --- | --- |
| Centre (m) | `(0.307, 0.075, 0.487)` |
| First point (m) | `(0.357, 0.075, 0.487)` |
| Last point (m) | `(0.307, 0.125, 0.487)` |
| Radius / sweep | 50 mm / 90 degrees counterclockwise viewed from +Z |
| Arc length | Approximately 78.54 mm |
| Expected waypoint count | 17 |

The generator uses `x = centre_x + radius * cos(angle)` and `y = centre_y + radius * sin(angle)` with constant Z. Increase or decrease `end_angle` relative to `start_angle` to choose the sweep direction. The fixed quaternion does not rotate the arc plane or make the tool follow the tangent.

## 4. Raster — five 100 mm rows, 5 mm apart

**Prerequisite:** at the source revision checked for this guide, GitHub `main` dispatches only `linear` and `arc` in [reference_generator_node.cpp](../../../../panda_reference_trajectories/src/reference_generator_node.cpp). The raster geometry function is already compiled into the executable, but the node still needs `width`, `height` and `line_spacing` declarations and a `path_type == "raster"` branch. An unmodified node exits with `Invalid path_type parameter: raster`.

If your local node already supports raster, use the command below. Otherwise, follow [Enable raster if missing](../Reference_trajectory.md#31-enable-raster-if-missing), rebuild `panda_reference_trajectories`, and source the updated overlay first. Documentation alone does not enable this mode.

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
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

These parameters match the existing [generateRasterPath() implementation](../../../../panda_reference_trajectories/src/generators/raster_path.cpp):

| Property | Value |
| --- | --- |
| First point (m) | `(0.307, 0.025, 0.487)` |
| Row length, `width` | 100 mm along alternating +X / -X |
| Total Y span, `height` | 20 mm toward +Y |
| Row spacing, `line_spacing` | 5 mm; five rows including both boundaries |
| X range (m) | `0.307` to `0.407` |
| Y range (m) | `0.025` to `0.045` |
| Last point (m) | `(0.407, 0.045, 0.487)` |
| Geometric length | 520 mm: five 100 mm rows and four 5 mm connectors |

`line_spacing` sets the distance **between rows**; `step_size` controls waypoint spacing **along the rows and connectors**. The current raster uses straight connectors with sharp corners. Smooth turns and separate row/connector speeds require additional implementation.

## 5. Check the reference and preview in Terminal 4

With T3 still running, use another terminal with the same ROS environment:

```bash
ros2 topic info /fr3_reference/cartesian_path -v
```

Confirm exactly one publisher. Inspect one full reference message if needed:

```bash
ros2 topic echo /fr3_reference/cartesian_path --once
```

With Gazebo and MoveIt running, preview the selected reference:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo \
  application:=surfacing \
  execute:=false
```

Check Cartesian completion, collisions, joint margins and posture before execution. The arc and raster dimensions above are example geometry; their motion feasibility has not been validated here.

## 6. Geometry and TCP speed

T3 publishes geometry once per second. Its message timestamps and `step_size` do not set the robot's TCP speed. At a target of 10 mm/s, a 5 mm segment has a nominal steady-speed duration of 0.5 s; the tracker must still generate feasible timing and handle acceleration and turns.

Use the [TCP speed experiment guide](README.md) for T4 timing, execution and T6 recording. Its `timing_mode`, `target_tcp_speed_mm_s` and `speed_report` commands require the local tracker extension described there; they are absent from the inspected GitHub launch file.

**Verification:** command syntax, generator parameter names, geometry and relative file links were checked against the repository source. No ROS or Gazebo execution was performed for this documentation update.
