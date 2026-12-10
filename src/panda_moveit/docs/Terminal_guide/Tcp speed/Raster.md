# Raster — TOTG and TCP speed

Use the same T4 settings as [LIne.md](LIne.md), with the raster reference selected in T3. Prepare each terminal with the [common ROS environment](Reference_commands.md#1-prepare-terminal-3). Gazebo and MoveIt must already be running.

**Local implementation:** these commands use your installed TCP timing extension. The current [GitHub launch file](../../../launch/reference_tracking.launch.py) does not forward `timing_mode`, `target_tcp_speed_mm_s` or `speed_report`. The `tcp_speed` run also needs curved-path timing support; see the [experiment guide](README.md).

## 1. T3 — Generate the raster reference

The example has five 100 mm rows along alternating +X/-X, spaced 5 mm apart, with a fixed tool orientation. One traversal covers the whole raster, including its row connectors.

**Raster prerequisite:** the current GitHub generator dispatches only `linear` and `arc`. Use your locally enabled raster node, or follow [Enable raster if missing](../Reference_trajectory.md#31-enable-raster-if-missing) before running this command. The raster function uses straight connectors with sharp corners.

Stop the previous T3 generator, then run this command and leave it running for both timing methods. Keep exactly one publisher on `/fr3_reference/cartesian_path`.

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

## 2. T4 — TOTG

Use one T4 execution at a time. For an A/B comparison, start each method from the same Home configuration and keep the T3 reference unchanged. Use the [T5 and T6 workflow](README.md) for Return Home and measured recording.

Prepare the output directory in T4:

```bash
mkdir -p "$HOME/panda_franka_robot/recording"
cd "$HOME/panda_franka_robot/recording"
```

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  repeat_count:=2 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_raster_069.csv"
```

## 3. T4 — TCP speed

Return to the same Home configuration before this run. To preview either method first, change `execute:=true` to `execute:=false` and use a separate preview CSV filename. Execute only a successfully validated timing result.

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  repeat_count:=2 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/tcp_speed_planned_raster_069.csv"
```

- `repeat_count:=2` means one forward traversal and one reverse traversal of the whole path, with a 0.5-second pause between them.
- 10 mm/s is the TCP timing target. TOTG does not guarantee constant TCP speed; acceleration and path corners can require slowing.
- Each traversal writes a separate planned CSV, for example `baseline_planned_raster_069_cycle_001.csv` and `baseline_planned_raster_069_cycle_002.csv`. TCP speed outputs use the `tcp_speed_planned_raster` prefix.
- Choose an unused trial suffix instead of `069` for a new run. Planned CSVs contain planned costs; use T6 feedback recordings to evaluate measured speed.
