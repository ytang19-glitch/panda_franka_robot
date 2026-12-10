```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=totg target_tcp_speed_mm_s:=10.0 \
  repeat_count:=2 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/baseline_planned_069.csv"


ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  timing_mode:=tcp_speed target_tcp_speed_mm_s:=10.0 \
  repeat_count:=2 repeat_mode:=ping_pong \
  pause_between_cycles:=0.5 \
  speed_report:=true execute:=true \
  cost_csv_path:="$PWD/tcp_speed_planned_069.csv"
```
