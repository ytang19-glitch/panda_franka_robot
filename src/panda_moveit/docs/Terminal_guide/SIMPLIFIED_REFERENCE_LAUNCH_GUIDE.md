# FR3 — Simplified Reference Launch and Application Guide

ROS 2 Jazzy | Gazebo | MoveIt 2 | Simulation only

## 1. One command for geometry, another for application

```text
Terminal 3: reference_experiment.launch.py
  -> reference_generator_node.cpp (path_type)
  -> src/generators/{linear_path,arc_path,raster_path}.cpp
  -> /fr3_reference/cartesian_path (nav_msgs/Path)
Terminal 4: reference_tracking.launch.py
  -> config/applications/<application>.yaml
  -> MoveIt planning and scoring -> Gazebo (only if execute=true)
```

- **path_type** selects the geometry.
- **application** selects the MoveIt scoring preset; it does not generate geometry.
- Reference geometry does not specify TCP speed, force, or trajectory timing.

## 2. One-time setup

Follow [the full terminal guide](FR3_EXPERIMENT_TERMINAL_GUIDE.md) for Gazebo, controller and MoveIt startup. In every terminal use the same simulation environment; disconnect real hardware and stop domain bridges.

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
cd ~/panda_franka_robot
source install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
```

### Required local changes if not already implemented

The inspected main branch has a populated [reference launch](../../../panda_reference_trajectories/launch/reference_experiment.launch.py), but the C++ selector still accepts only linear and arc, and CMake does not install launch files. Raster is already compiled and declared.

In [reference_generator_node.cpp](../../../panda_reference_trajectories/src/reference_generator_node.cpp), declare before the path selection:

```cpp
const double width = declare_parameter<double>("width", 0.10);
const double height = declare_parameter<double>("height", 0.04);
const double line_spacing = declare_parameter<double>("line_spacing", 0.01);
```

Insert before the final invalid-path else:

```cpp
} else if (path_type == "raster") {
  waypoints = generateRasterPath(start, width, height, line_spacing, step_size);
```

In [CMakeLists.txt](../../../panda_reference_trajectories/CMakeLists.txt), before ament_package():

```cmake
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
```

Build from workspace root and verify:

```bash
colcon build --packages-select panda_reference_trajectories --symlink-install
source install/setup.bash
ros2 launch panda_reference_trajectories reference_experiment.launch.py --show-args
```

## 3. Start simulation (one command per terminal)

Terminal 1:
```bash
ros2 launch fr3_sim_bringup fr3_gazebo.launch.py auto_start_arm_controller:=true
```

Terminal 2:
```bash
ros2 control list_controllers
ros2 launch panda_moveit fr3_moveit_gazebo.launch.py
```

Verify joint_state_broadcaster and fr3_arm_controller are active.

## 4. Terminal 3 — Choose path

Run only one generator at a time. Stop the tracker before changing the reference. Defaults: frame fr3_link0, topic /fr3_reference/cartesian_path, start (0.207, 0.150, 0.200) m, quaternion xyzw (1,0,0,0), step_size 0.005 m.

### Linear — seam welding / deburring

```bash
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=linear goal_y:=0.250
```

### Arc — curved seam / contour inspection

```bash
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=arc radius:=0.05 start_angle:=0.0 end_angle:=1.5707963267948966
```

For arc, start_xyz is the center; goal_xyz is unused. Angles are radians.

### Raster — surfacing / polishing / cleaning

```bash
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=raster width:=0.10 height:=0.04 line_spacing:=0.01
```

```text
Y ↑   +--------------->  row 5
      ^ 
      <---------------+  row 4
                      ^
      +--------------->  row 3
      ^
      <---------------+  row 2
                      ^
start +--------------->  row 1
                         X →
```

| Argument | Meaning | Example |
|---|---|---|
| width | X travel per row | 0.10 m (100 mm) |
| height | total Y coverage | 0.04 m (40 mm) |
| line_spacing | Y distance between rows | 0.01 m (10 mm) |
| step_size | spacing between geometric waypoints | 0.005 m (5 mm) |
| start_z | working plane height | 0.20 m |

Rows = ceil(height / line_spacing) + 1 (five here). The final row is clamped to the requested height. Orientation stays fixed. Connectors are straight and corners sharp.

**About width:=1.0 height:=0.04 line_spacing:=0.1:** this generates two rows, not a dense raster. The first row extends from X=0.207 to X=1.207 m, well outside the usual FR3 reach. Do not execute it. Start with the small example above and preview feasibility.

## 5. Terminal 4 — Choose application independently

Preview first:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing execute:=false
```

Only after validating the entire approach and path (collision/limits, 100% Cartesian completion, correct TCP orientation), stop the preview tracker if still running and execute in isolated simulation:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing execute:=true \
  repeat_count:=1 cost_csv_path:=/tmp/fr3_raster_surfacing.csv
```

| Task | path_type | application (MoveIt) |
|---|---|---|
| Baseline comparison | linear / arc / raster* | baseline |
| Straight welding | linear | welding |
| Curved welding | arc | welding |
| Overlay / cladding | raster* | surfacing |
| Polishing | raster* | polishing |
| Edge deburring | linear / arc | deburring |
| Fixture clearance | any supported path | clamp_avoidance |

*Raster requires selector integration above. These are suggested pairings, not verified industrial recipes. Existing spline, point-to-point and approach/retract C++ generators are not exposed by the inspected selector. Reference-side config/applications files are separate from MoveIt scoring files; the inspected reference launch does not load application YAML (polishing and linear_welding YAML were empty). Do not pass application:= to the reference launch. The tracker presets currently score plans; changing application does not guarantee active trajectory optimization.

## 6. Terminal 5 — Verify and repeat

```bash
ros2 topic echo /fr3_reference/cartesian_path --once
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
ros2 topic echo /joint_states --field velocity
```

Run continuous monitors in separate terminals. A valid TF following an initial missing-frame warning indicates TF became available. Quaternion (1,0,0,0) is a 180-degree X rotation; compare orientation throughout surfacing, not only at home.

For each new trial stop the tracker, reset using the full guide, replace the generator, preview, then execute. Keep the same geometry when comparing baseline and surfacing costs. Planned cost CSVs are not measured TCP performance. Record TF and joint states separately. Constant surfacing speed requires timing and measurement, and sharp raster corners require slowdown or rounding.

## 7. Which file to edit?

| Change | File |
|---|---|
| Default experiment parameters / short commands | [reference_experiment.launch.py](../../../panda_reference_trajectories/launch/reference_experiment.launch.py) |
| Enable a new path_type | [reference_generator_node.cpp](../../../panda_reference_trajectories/src/reference_generator_node.cpp) |
| Raster geometry | [raster_path.cpp](../../../panda_reference_trajectories/src/generators/raster_path.cpp) |
| Other geometry | [generators directory](../../../panda_reference_trajectories/src/generators/) |
| Application scoring | [MoveIt application YAMLs](../../config/applications/) |
| Execution and repeat settings | [reference_tracking.launch.py](../../launch/reference_tracking.launch.py) |

Validation: documentation only; commands and example reachability have not been tested in the target Gazebo environment. No source or launch changes are included in this documentation commit.
