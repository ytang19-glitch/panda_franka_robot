# Cost function: Surfacing versus baseline

```bash
Configuration:
```bash
reference_tracker:
  ros__parameters:
    application_name: surfacing

    joint_cost_weight: 5.0
    singularity_cost_weight: 10.0
    collision_cost_weight: 10.0
    smoothness_cost_weight: 3.0
    joint_limit_cost_weight: 5.0
    orientation_cost_weight: 10.0
    wrist_cost_weight: 0.0
    
    singularity_margin_mode: true
    # J5 restriction intentionally disabled for Panda/FR3.
    # Experimental straight-line timing V1; CLI can override these values.
    target_tcp_speed_mm_s: 10.0
    process_start_fraction: 0.1
    process_end_fraction: 0.9
    tcp_speed_cost_weight: 1.0
    tcp_acceleration_cost_weight: 0.01
    tcp_minimum_joint_margin_rad: 0.01
```
```

Initial reference trajectory:

```bash
ros2 run panda_reference_trajectories reference_generator --ros-args   -p frame_id:=fr3_link0   -p path_topic:=/fr3_reference/cartesian_path   -p path_type:=raster   -p orientation_x:=1.0   -p orientation_y:=0.0   -p orientation_z:=0.0   -p orientation_w:=0.0   -p start_x:=0.307   -p start_y:=0.025   -p start_z:=0.487   -p width:=0.100   -p height:=0.020   -p line_spacing:=0.005   -p step_size:=0.005
```




## Evaluation matrics:

### Tcp speed:

Baseline:

<img width="1440" height="720" alt="tcp_speed" src="https://github.com/user-attachments/assets/36a585db-8b56-459e-a695-ea5b6cbd69d1" />


Surfacing:

<img width="1440" height="720" alt="tcp_speed" src="https://github.com/user-attachments/assets/11efa5f1-ac70-42a1-80ac-302d2d8be036" />


### Orientation:

Baseline:

<img width="1440" height="720" alt="orientation_error" src="https://github.com/user-attachments/assets/4f6556b7-5bee-40b7-900d-c7d7ff658223" />

Surfacing:

<img width="1440" height="720" alt="orientation_error" src="https://github.com/user-attachments/assets/9efe3de5-6cf9-410d-aebc-860ed1f90984" />


### Condition Number:

Baseline:

<img width="1440" height="720" alt="condition_number" src="https://github.com/user-attachments/assets/f3ae4f69-dc68-462e-8eee-796d28d0b823" />

Surfacing:
<img width="1440" height="720" alt="condition_number" src="https://github.com/user-attachments/assets/dad84da8-4b45-4029-9c79-611425508e72" />



### joint margin:

Baseline:





surfacing:

<img width="1440" height="720" alt="joint_margin" src="https://github.com/user-attachments/assets/de70c6a5-29a1-4a47-b336-8f76842e826c" />










