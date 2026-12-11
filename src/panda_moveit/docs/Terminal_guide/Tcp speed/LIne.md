# Line — TOTG and TCP speed

Run one T4 command at a time while the same linear reference is publishing in T3. See [Reference commands](Reference_commands.md) for the generator and [Experiment guide](README.md) for environment setup, Return Home and measured recording.

## Shared settings

| Setting | Value |
| --- | --- |
| Robot profile | `fr3_gazebo` |
| Application | `surfacing` |
| TCP speed target | 10 mm/s |
| Repetition | 2 passes: forward, then backward |
| Pause between passes | 0.5 seconds |
| Execution | `execute:=true` |

## 1. TOTG

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  repeat_count:=2 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_069.csv"
```

## 2. TCP speed

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  repeat_count:=2 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/tcp_speed_planned_069.csv"
```

## Output files

| Timing method | Planned CSV base name |
| --- | --- |
| TOTG | `baseline_planned_069.csv` |
| TCP speed | `tcp_speed_planned_069.csv` |

Files are saved in T4's current directory (`$PWD`). Repeated execution adds `_cycle_001` and `_cycle_002` before `.csv`. Choose an unused trial suffix for a new run.

The 10 mm/s value is the TCP timing target; TOTG does not guarantee constant TCP speed. These commands use the [local timing extension](README.md#local-implementation-required).

**Other paths:** [Arc](Arc.md) · [Raster](Raster.md)
