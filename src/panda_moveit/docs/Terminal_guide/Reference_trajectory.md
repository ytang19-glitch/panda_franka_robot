# Reference Trajectories — Terminal 3

FR3 · ROS 2 Jazzy · Gazebo · MoveIt 2

| Path | Geometry | Application |
| --- | --- | --- |
| Linear | Straight line | Welding, TCP speed tests |
| Arc | Circular segment in XY | Curved seams, contour inspection |
| Raster | Alternating parallel rows | Surfacing, polishing, scanning |

All examples use metres, radians and a fixed TCP quaternion (xyzw) = (1, 0, 0, 0). Stop the previous generator with Ctrl+C before changing paths. Keep exactly one publisher.

## 0. Environment

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
```

## 1. Linear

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

```text
Start ● ───────────────────→ ● End
              100 mm
```

100 mm along +Y; 5 mm waypoint spacing. This path previously passed the local TCP Speed V1 planning preview.

## 2. Arc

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
  -p radius:=0.05 \
  -p start_angle:=0.0 \
  -p end_angle:=1.5707963267948966 \
  -p step_size:=0.005
```

```text
Y ↑
  End ●
      │ ╲
      │   ╲
      │     ● Start
      ●─────┘
    Centre       → X
```

| Parameter | Value |
| --- | --- |
| Centre | (0.307, 0.075, 0.487) |
| First / last point | (0.357, 0.075, 0.487) / (0.307, 0.125, 0.487) |
| Radius / angle | 50 mm / 90° |
| Arc length | 78.54 mm |

In arc mode, start_x/y/z define the centre, not the first waypoint. goal_x/y/z are unused.

## 3. Raster

**Version prerequisite:** GitHub main contains generateRasterPath() in raster_path.cpp and links it into the executable, but reference_generator_node.cpp currently dispatches only linear and arc. A locally extended raster node may already exist. Check its parameters before using this example:

```bash
ros2 param list /reference_generator
```

Run the command below only with a node supporting path_type=raster and the width, height and line_spacing parameters defined in Section 3.1.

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

```text
Y ↑
  End   ───────────────→ ●   Row 5
        ↑
        ←────────────────┘   Row 4
                         ↑
        ┌───────────────→┘   Row 3
        ↑
        ←────────────────┘   Row 2
                         ↑
  Start ●───────────────→┘   Row 1
                             → X
```

| Parameter | Value |
| --- | --- |
| Row direction | Alternating +X / -X |
| Rows | 5 |
| Row length | 100 mm |
| Row spacing | 5 mm |
| Total Y span | 20 mm |
| Total geometric length | 520 mm (including four connectors) |
| Last point | (0.407, 0.045, 0.487) |

The raster dimensions are suggested test values, not an already validated workpiece path.

### 3.1. Enable raster if missing

In [reference_generator_node.cpp](../../../../panda_reference_trajectories/src/reference_generator_node.cpp), declare the following parameters alongside the arc parameters (only if they are not already declared):

```cpp
const double width = declare_parameter<double>("width", 0.100);
const double height = declare_parameter<double>("height", 0.020);
const double line_spacing =
  declare_parameter<double>("line_spacing", 0.005);
```

Add this branch after the existing arc branch and before the final error branch:

```cpp
} else if (path_type == "raster") {
  waypoints = generateRasterPath(
    start, width, height, line_spacing, step_size);
```

Retain the existing final else block and closing braces. The geometry implementation and CMake source entry already exist in main. If your local raster uses different parameter names, use its actual interface instead; do not duplicate declarations.

Stop the generator and build in a fresh terminal with the ROS and Franka underlays sourced:

```bash
cd ~/panda_franka_robot
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
colcon build --symlink-install --packages-select panda_reference_trajectories
source install/setup.bash
```

Then start the raster generator using the Section 0 simulation environment.

## 4. Verify and preview — Terminal 4

```bash
ros2 topic info /fr3_reference/cartesian_path -v
```

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing execute:=false
```

Default timing is TOTG in the discussed versions. Check the actual first/last waypoints, 100% Cartesian completion, collision checks, joint margins and posture. Keep the physical FR3 disconnected. The generator only publishes geometry; it does not command motion. step_size is spatial spacing, not TCP speed.

For local TCP Speed V1, use the fixed-orientation linear path with timing_mode:=tcp_speed. Arc/raster require separate timing support and validation; use TOTG preview first. The example arc and raster have not been validated in Gazebo.

See [FR3 experiment terminal guide](FR3_EXPERIMENT_TERMINAL_GUIDE.md).
