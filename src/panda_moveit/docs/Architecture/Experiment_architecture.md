# FR3 Experimental Architecture

The experimental pipeline separates reference generation, reference tracking, motion planning, trajectory execution and simulation. This modular structure supports systematic testing of TCP pose tracking, IK configuration selection and motion optimization.

![FR3 experimental architecture and diagnostic pipeline](figures/fr3_experiment_architecture.svg)

*Figure 1. Forward command pipeline and diagnostic checkpoints for FR3 simulation.*

## Module responsibilities

| Module | Responsibility | Diagnostic checkpoint |
| --- | --- | --- |
| Reference Generator | Generate Cartesian reference poses | Position, quaternion and reference frame |
| Reference Tracker | Receive references and request approach/path planning | TCP link, transformed pose and approach target |
| MoveIt / IK Solver | Compute feasible joint configurations and trajectories | IK continuity, joint limits, singularity and posture |
| Trajectory Execution | Send planned joint trajectories to the controller | Planned versus measured joint positions |
| Gazebo FR3 | Simulate robot motion and provide state feedback | Actual TCP pose and arm configuration |

The figure shows the forward command path; joint-state feedback from simulation also supports planning and monitoring.

## TCP troubleshooting

Compare the requested and actual TCP poses using the same reference frame, TCP link and corresponding time.

```bash
ros2 topic echo /fr3_reference/cartesian_path --once
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
ros2 control list_controllers
ros2 action list
```

- If the requested pose is wrong, inspect reference generation and transformations.
- If the TCP pose matches but the arm configuration is undesirable, inspect IK solution selection and continuity.
- If planned forward kinematics match the target but measured motion does not, inspect execution and controller tracking.

An awkward arm posture alone does not establish a singularity or collision. Use joint limits, collision checks and Jacobian-based metrics to evaluate the configuration.

## Experimental scope

This architecture provides a baseline for weighted IK, posture-aware optimization, singularity avoidance and repeated reference tracking. The diagram is conceptual; it does not establish that every optimization method is active at runtime.
