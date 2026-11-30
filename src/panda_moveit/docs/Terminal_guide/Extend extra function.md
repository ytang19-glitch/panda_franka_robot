# Extend reference trajectory generation

Add a new Cartesian path by defining its geometry, connecting it to the ROS 2 generator node, exposing its parameters, and checking the result in RViz before Gazebo execution.

**Scope:** This guide contains proposed edits and commands. This documentation update does not change the generator, launch files, controller, or tracker. Raster and sine commands below require the corresponding steps first. Source reviewed on **2026-11-30**, at [revision 58ec604](https://github.com/ytang19-glitch/panda_franka_robot/tree/58ec6041fed3ff71c15ed1b6eda471114e768986).

## 1. Choose the reference shape

![Reference shapes: linear, arc, raster, spline, sine and helix](../figures/reference_extension_shapes.svg)

*Figure 1. Analytic path illustrations, not measured robot trajectories. Linear and arc are selectable now; the other panels distinguish existing functions from tutorial and future extensions.*

| Shape | Current source status | What to extend | Typical experiment |
| --- | --- | --- | --- |
| Linear | Implemented, compiled, selectable | Parameters only | TCP tracking baseline |
| Arc / circle | Implemented, compiled, selectable as `arc` | Set radius and angular range | Curved contour tracking |
| Raster | Implemented and compiled; no node branch | Section 3: parameters and dispatch | Parallel surfacing passes |
| Catmull–Rom spline | Implemented and compiled; no node branch | Supply control poses and samples per segment | Smooth contour reference |
| Approach / retract | Implemented and compiled; no node branch | Compose with a working path | Entry / exit along reference-frame +Z |
| Sine | New example in this guide | Section 4: header, source, build and dispatch | Repeated curvature changes |
| Helix / rounded raster | Future work | Implement geometry, then use the same extension steps | 3D contours / blended turns |

The generator returns `PoseSequence`, an alias for `std::vector<geometry_msgs::msg::Pose>`. The node publishes these poses as `nav_msgs/msg/Path`. MoveIt chooses joint configurations and retimes the motion. A geometric reference alone does not guarantee reachability, collision clearance, constant TCP speed, or singularity avoidance.

## 2. Know which file to edit

All paths in commands are relative to the repository / ROS workspace root.

**For the existing raster generator, edit `reference_generator_node.cpp`; its `.cpp` is already listed in `CMakeLists.txt`. For a new generator such as sine, edit both files.** Adding the launch-directory installation is a separate, one-time CMake change when using `ros2 launch`.

![Numbered file edits for exposing raster and adding sine, with node and CMake code annotations](../figures/reference_extension_file_edits.svg)

*Figure 2. Read each row from steps 1 to 4. Green marks existing code you can keep, blue marks edits, and orange marks a new source file. The code panels show the two different jobs: the node selects a generator at runtime; CMake includes its source when building the executable. These are proposed edits to the reviewed source.*

The optional launch file forwards parameters to the node. It does not add a missing `path_type` branch or compile a new generator. After source or CMake changes, rebuild, source the workspace, restart the generator, and inspect the reference before preview.

Open the corresponding source files below:

| File | Responsibility | When to edit |
| --- | --- | --- |
| [path_generator.hpp](../../../panda_reference_trajectories/include/panda_reference_trajectories/generators/path_generator.hpp) | Function declarations and pose aliases | A new generator function |
| [src/generators/](../../../panda_reference_trajectories/src/generators) | Geometry calculations returning poses | A new shape or geometry change |
| [reference_generator_node.cpp](../../../panda_reference_trajectories/src/reference_generator_node.cpp) | Read parameters, select shape, publish path | Every newly selectable shape |
| [CMakeLists.txt](../../../panda_reference_trajectories/CMakeLists.txt) | Compile sources and install launch files | A new `.cpp` or launch installation |
| [reference_experiment.launch.py](../../../panda_reference_trajectories/launch/reference_experiment.launch.py) | Forwards experiment arguments; linear / arc / raster arguments now present | Section 5: add sine and simulation-time arguments |
| [package.xml](../../../panda_reference_trajectories/package.xml) | ROS package dependencies | Add launch runtime dependencies |
| [reference_tracker.cpp](../../src/reference_tracker.cpp) | Plan, score, preview and optionally execute | Only if the planner's input contract changes |

For another shape using the same `Path` topic and pose format, keep the tracker unchanged. Validate finite coordinates, nonzero normalized quaternions, frame consistency, connected segments and usable sampling in the generator.

## 3. First extension: expose the existing raster generator

![Raster top view with dimensions and side view with tool orientation](../figures/reference_extension_raster.svg)

*Figure 3. Top view: alternating X passes joined along Y, at fixed Z. Side view: quaternion `(1, 0, 0, 0)` makes the tool +Z axis point along reference −Z. This is a desired orientation, not a measured pose.*

For the illustrated example:

| Parameter | Value | Meaning |
| --- | --- | --- |
| `start_x/y/z` | `0.207, 0.150, 0.200` m | First raster corner in `fr3_link0` |
| `width` | `0.10` m | Length of each X pass |
| `height` | `0.04` m | Total Y coverage |
| `line_spacing` | `0.01` m | Maximum distance between rows |
| `step_size` | `0.005` m | Maximum pose spacing on each linear segment |
| `orientation_x/y/z/w` | `1, 0, 0, 0` | Fixed ROS quaternion, in **xyzw** order |

The existing raster code uses:

$$
N_{\mathrm{rows}}=\left\lceil\frac{H}{d_y}\right\rceil+1,
\qquad y_r=y_0+\min(r d_y,H).
$$

Even rows travel from $x_0$ to $x_0+W$; odd rows reverse direction. Each connector is a sampled linear segment, and shared endpoints are appended once. For a nondivisible height, the final row interval is shorter. This example has **5 passes**, with first pose `(0.207, 0.150, 0.200)` and last pose `(0.307, 0.190, 0.200)` m. Floating-point rounding can change sample counts; check the generated message rather than requiring one exact count.

### Step 3.1 — Declare raster parameters

Open the existing node:

```bash
code src/panda_reference_trajectories/src/reference_generator_node.cpp
```

Inside its constructor, below the arc parameter declarations, add:

```cpp
const double width = declare_parameter<double>("width", 0.10);
const double height = declare_parameter<double>("height", 0.04);
const double line_spacing =
  declare_parameter<double>("line_spacing", 0.01);
```

### Step 3.2 — Add selection and input validation

Replace the existing `PoseSequence waypoints;` and `if/else` selection block, leaving the existing empty-path check and publication code below it:

```cpp
PoseSequence waypoints;

if (path_type == "linear") {
  waypoints = generateLinearPath(start, goal, step_size);
} else if (path_type == "arc") {
  waypoints = generateArcPath(
    start, radius, start_angle, end_angle, step_size);
} else if (path_type == "raster") {
  if (!std::isfinite(width) || width <= 0.0 ||
      !std::isfinite(height) || height < 0.0 ||
      !std::isfinite(line_spacing) || line_spacing <= 0.0 ||
      !std::isfinite(step_size) || step_size <= 0.0) {
    throw std::runtime_error("Invalid raster dimensions or spacing");
  }
  waypoints = generateRasterPath(
    start, width, height, line_spacing, step_size);
} else {
  throw std::runtime_error("Invalid path_type parameter: " + path_type);
}
```

`<cmath>` and `<stdexcept>` are already included. The raster declaration and `src/generators/raster_path.cpp` are already present in the header and CMake source list. **No new raster `.cpp` or CMake source entry is required.**

### Step 3.3 — Build and run the node

Use the sourced workspace environment from the [terminal guide](FR3_EXPERIMENT_TERMINAL_GUIDE.md). From its root:

```bash
colcon build --packages-select panda_reference_trajectories --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=10
```

Stop the previous generator before starting its replacement. Stop any active tracker before changing a reference. Run:

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args \
  -p frame_id:=fr3_link0 \
  -p path_topic:=/fr3_reference/cartesian_path \
  -p path_type:=raster \
  -p start_x:=0.207 -p start_y:=0.150 -p start_z:=0.200 \
  -p orientation_x:=1.0 -p orientation_y:=0.0 \
  -p orientation_z:=0.0 -p orientation_w:=0.0 \
  -p width:=0.10 -p height:=0.04 \
  -p line_spacing:=0.01 -p step_size:=0.005 \
  -p use_sim_time:=true
```

These coordinates are an example for planning validation; their reachability depends on the local model, tool and scene. A smaller initial test can use `width:=0.04`, `height:=0.02`, `line_spacing:=0.01`.

The node constructs its path once in the constructor. Restart it to apply geometry changes; there is currently no parameter-change callback that regenerates the path.

## 4. New function example: add a sine path

Use this example when the desired generator does not already exist. It advances along X, oscillates along Y, and holds Z and orientation fixed:

$$
x(u)=x_0+Lu,\qquad
y(u)=y_0+A\sin\left(\frac{2\pi L u}{\lambda}\right),\qquad
z(u)=z_0,\qquad 0\le u\le1.
$$

| Parameter | Meaning | Example |
| --- | --- | --- |
| `sine_length` ($L$) | X travel | `0.10` m |
| `sine_amplitude` ($A$) | Y displacement above / below the centerline | `0.01` m |
| `sine_wavelength` ($\lambda$) | X travel per full oscillation | `0.05` m |
| `step_size` ($h$) | Upper bound on distance between output poses | `0.005` m |

The example covers two periods, so the endpoint is `(x0 + 0.10, y0, z0)`. Arbitrary lengths need not end at `y0`.

### Step 4.1 — Add the declaration

Inside `namespace panda_reference_trajectories` in `path_generator.hpp`, before the namespace closes, add:

```cpp
PoseSequence generateSinePath(
  const Pose & start,
  double length,
  double amplitude,
  double wavelength,
  double step_size);
```

### Step 4.2 — Create `src/generators/sine_path.cpp`

```cpp
#include "panda_reference_trajectories/generators/path_generator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace panda_reference_trajectories
{

PoseSequence generateSinePath(
  const Pose & start,
  double length,
  double amplitude,
  double wavelength,
  double step_size)
{
  if (!std::isfinite(length) || length <= 0.0 ||
      !std::isfinite(amplitude) ||
      !std::isfinite(wavelength) || wavelength <= 0.0 ||
      !std::isfinite(step_size) || step_size <= 0.0) {
    throw std::invalid_argument("Invalid sine path parameters");
  }

  constexpr double pi = 3.14159265358979323846;
  const double slope_bound =
    2.0 * pi * std::abs(amplitude) / wavelength;
  const double arc_length_bound =
    length * std::hypot(1.0, slope_bound);

  // Bound pose spacing and retain at least 20 samples per period.
  const double required = std::ceil(std::max({
    1.0, arc_length_bound / step_size, 20.0 * length / wavelength}));
  if (!std::isfinite(required) || required > 200000.0) {
    throw std::invalid_argument("Sine path requests too many samples");
  }
  const auto segments = static_cast<std::size_t>(required);
  PoseSequence waypoints;
  waypoints.reserve(segments + 1);

  for (std::size_t i = 0; i <= segments; ++i) {
    const double u = static_cast<double>(i) / segments;
    Pose pose = start;  // Preserve Z and the node's normalized quaternion.
    pose.position.x += length * u;
    pose.position.y += amplitude * std::sin(
      2.0 * pi * length * u / wavelength);
    waypoints.push_back(pose);
  }
  return waypoints;
}

}  // namespace panda_reference_trajectories
```

Why use a length bound? Along this curve,

$$
\left\|\frac{d\mathbf p}{dx}\right\|
\le\sqrt{1+\left(\frac{2\pi A}{\lambda}\right)^2},
\qquad
N\ge\left\lceil\frac{L}{h}
\sqrt{1+\left(\frac{2\pi A}{\lambda}\right)^2}\right\rceil.
$$

This bounds each segment's arc length, and therefore its chord, by `step_size`. Equal X increments still produce unequal arc lengths. The extra 20 samples per period reduce coarse sampling of small oscillations; they do not certify contour accuracy or constant speed.

### Step 4.3 — Connect node parameters and dispatch

Add these declarations alongside the raster parameters:

```cpp
const double sine_length =
  declare_parameter<double>("sine_length", 0.10);
const double sine_amplitude =
  declare_parameter<double>("sine_amplitude", 0.01);
const double sine_wavelength =
  declare_parameter<double>("sine_wavelength", 0.05);
```

Insert this branch immediately before the final invalid-type `else` in Section 3.2:

```cpp
} else if (path_type == "sine") {
  waypoints = generateSinePath(
    start, sine_length, sine_amplitude, sine_wavelength, step_size);
```

The surrounding final `} else { ... }` remains in place. Keep the existing quaternion normalization and empty-path check.

### Step 4.4 — Register the source in CMake

Add the new source inside the existing `add_executable(reference_generator ...)` list, alongside the other generators:

```cmake
  src/generators/sine_path.cpp
```

Rebuild and source as in Section 3.3. The sine function uses the existing message dependencies and C++17; it does not require Eigen or a new package dependency.

## 5. Add one launch interface for all experiments

The current `src/panda_reference_trajectories/launch/reference_experiment.launch.py` already declares linear, arc and raster arguments. After Sections 3 and 4, extend it with sine arguments and typed `use_sim_time`; the complete proposed version is:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "path_type": "linear",
        "frame_id": "fr3_link0",
        "path_topic": "/fr3_reference/cartesian_path",
        "start_x": "0.207", "start_y": "0.150", "start_z": "0.200",
        "goal_x": "0.207", "goal_y": "0.200", "goal_z": "0.200",
        "orientation_x": "1.0", "orientation_y": "0.0",
        "orientation_z": "0.0", "orientation_w": "0.0",
        "step_size": "0.005",
        "radius": "0.05", "start_angle": "0.0",
        "end_angle": "1.5707963267948966",
        "width": "0.10", "height": "0.04", "line_spacing": "0.01",
        "sine_length": "0.10", "sine_amplitude": "0.01",
        "sine_wavelength": "0.05",
        "use_sim_time": "true",
    }
    string_names = {"path_type", "frame_id", "path_topic"}
    parameters = {}
    for name in defaults:
        kind = str if name in string_names else float
        if name == "use_sim_time":
            kind = bool
        parameters[name] = ParameterValue(
            LaunchConfiguration(name), value_type=kind)

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value)
          for name, value in defaults.items()],
        Node(
            package="panda_reference_trajectories",
            executable="reference_generator",
            name="reference_generator",
            output="screen",
            parameters=[parameters],
        ),
    ])
```

In `CMakeLists.txt`, before `ament_package()`, install the launch directory:

```cmake
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
```

Add the runtime dependencies to `package.xml` before `<export>` if absent:

```xml
<exec_depend>launch</exec_depend>
<exec_depend>launch_ros</exec_depend>
```

Build, source, and check that the installed launch file is visible:

```bash
colcon build --packages-select panda_reference_trajectories --symlink-install
source install/setup.bash
ros2 launch panda_reference_trajectories reference_experiment.launch.py --show-args
```

Run **one** generator command at a time:

```bash
# Linear: start and goal determine the endpoints.
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=linear

# Arc: start_x/y/z define the CENTER, not the first waypoint.
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=arc radius:=0.05 \
  start_angle:=0.0 end_angle:=1.5707963267948966

# Circle: reuse arc with a full angular range.
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=arc radius:=0.03 \
  start_angle:=0.0 end_angle:=6.283185307179586

# Raster: requires Section 3.
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=raster width:=0.10 height:=0.04 line_spacing:=0.01

# Sine: requires Section 4, including the new CMake source entry.
ros2 launch panda_reference_trajectories reference_experiment.launch.py \
  path_type:=sine sine_length:=0.10 \
  sine_amplitude:=0.01 sine_wavelength:=0.05
```

For the arc defaults, the center is `(0.207, 0.150, 0.200)`, the first pose is `(0.257, 0.150, 0.200)`, and the last pose is `(0.207, 0.200, 0.200)` m. `goal_x/y/z` are ignored by arc, raster and sine. A full circle includes the closing endpoint; it is still a finite traversal, not a command for continuous motion.

This launch file starts only the reference generator. Use the existing terminal guide to start Gazebo, MoveIt and the tracker separately.

## 6. Check geometry, then preview and evaluate

![Geometric sampling, desired timing and sharp-corner behavior](../figures/reference_extension_sampling.svg)

*Figure 4. Analytic examples. A: sampled poses define geometry. B: 10 mm/s would require 0.5 s per 5 mm interval on a straight pass; the current generator does not assign this timing. C: a sharp corner requires slowing / stopping or a designed blend to avoid an instantaneous velocity-direction change.*

### Step 6.1 — Inspect the published reference

In another sourced terminal on the same ROS domain:

```bash
ros2 topic info /fr3_reference/cartesian_path -v
ros2 topic echo /fr3_reference/cartesian_path --once \
  --qos-durability transient_local --qos-reliability reliable
ros2 param get /reference_generator path_type
```

Expect one reference publisher. In RViz set **Fixed Frame** to `fr3_link0`, add a **Path** display, and select `/fr3_reference/cartesian_path`; use Reliable / Transient Local QoS where available. A Path line verifies the position contour. Inspect message quaternions and the planned robot tool pose separately to check orientation.

| Check | Expected result |
| --- | --- |
| Frame | Path header and each stamped pose use `fr3_link0` |
| Raster geometry | Five passes at fixed Z for the illustrated dimensions |
| Sine geometry | Two oscillations, length 100 mm, amplitude ±10 mm |
| Orientation | Finite unit quaternion; fixed for raster and this sine example |
| Sampling | No gap larger than the intended step; no duplicated segment joins |
| Invalid input | Reject zero / negative spacing, invalid dimensions, or unknown type |

Check edge cases in the generator before integrating a larger shape: raster with `height=0` should return one pass; sine with `amplitude=0` should be straight; sine's last X should equal `start_x + sine_length`. Test invalid input with only the generator running, then restore valid parameters and restart it.

### Step 6.2 — Preview with the existing tracker

With Gazebo and MoveIt running as described in the terminal guide:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=baseline \
  repeat_count:=1 execute:=false
```

Require full Cartesian completion and inspect the approach, tool attitude, joint continuity, joint limits and collision clearance. Keep the existing validation checks enabled. The reviewed `config/profiles/fr3_gazebo.yaml` sets `keep_current_orientation: false`, so the tracker uses the supplied quaternion. If a local profile sets it to true, the tracker replaces incoming orientations with the current TCP orientation. Check this setting before comparing orientation experiments.

For Gazebo execution, follow the opt-in steps in the [terminal guide](FR3_EXPERIMENT_TERMINAL_GUIDE.md) after preview succeeds. Measure TCP tracking error, orientation error, joint velocity peaks, minimum singular value, clearance and traversal time. The tracker's cost CSV contains planned trajectory scores; it does not measure continuous execution performance. Application weights currently select scoring presets rather than an integrated path optimizer.

### Step 6.3 — Keep sampling and speed separate

`step_size` is a spatial sampling setting. The generator republishes its complete `Path` about once per second, and assigns the same publication timestamp to every pose. Neither publication frequency nor these stamps define TCP traversal speed.

For a desired speed $v$, the geometric timing target is:

$$
\Delta t_i=\frac{\|\mathbf p_{i+1}-\mathbf p_i\|}{v}.
$$

For 40 equally spaced waypoints at 5 mm and 10 mm/s, there are **39 intervals**, giving **19.5 s** before acceleration ramps. Current MoveIt time parameterization respects joint motion limits but does not guarantee constant Cartesian processing speed. The sine sampling bound also does not provide equal arc-length spacing.

At sharp raster corners, a nonzero constant speed would change velocity direction discontinuously. Define working-pass speed separately from connectors, or design rounded transitions with an explicit contour tolerance. Retiming alone cannot turn a sharp reference corner into an exact smooth traversal at nonzero speed.

## 7. Extend another shape using the same pattern

| Extension | Geometry / interface work | Additional validation |
| --- | --- | --- |
| Existing spline | Supply a `PoseSequence` of control poses and call `generateSplinePath(control_points, samples_per_segment)` | Catmull–Rom can overshoot; parameter samples are not equal-distance samples. Existing spline code uses quaternion SLERP. |
| Existing approach + working path + retract | Call existing functions at the working endpoints; omit duplicated join poses | Existing approach/retract offset along reference-frame Z, not tool-local Z. Validate the full composed contour. |
| Helix | Add radius, pitch and turns; vary X/Y angle and Z | 3D reachability and chosen tool orientation throughout |
| Rounded raster | Design tangent line/arc joins and expose a turn radius | Boundary coverage, deviation from the requested contour and speed through joins |
| Surface-normal orientation | Build each pose attitude from the surface normal plus a chosen roll / tangent rule | Continuous normalized quaternions, tracker orientation settings and scoring support |

For every new function: add the declaration, implement geometry, register its `.cpp`, declare node parameters, add its selection branch, expose launch arguments, rebuild, inspect the reference, and preview. A spline through raster corners is not automatically a valid rounded raster; inspect its overshoot and clearance.

**Validation of this documentation update:** figures are computed geometric illustrations. The sine snippet was compiled and checked in isolation with a minimal pose-message stand-in; the launch example was checked for Python syntax. ROS 2 Jazzy, MoveIt and Gazebo were unavailable in the editing environment, so package compilation, launch execution, reachability and measured robot performance remain local checks. Regenerate the four figures with [generate_extension_figures.py](../figures/generate_extension_figures.py) using NumPy and Matplotlib.
