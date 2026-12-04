# FR3: Gazebo Clock and Home Timeout

**Symptom:** ROS cannot discover `/clock`; `return_home` reports `No fresh stable joint feedback`.

## 1. Why it happens

![Gazebo clock selection and ROS bridging](figures/clock_debugging.svg)

*Figure 1. Top: clock topic selection. Bottom: one-way bridging of a world clock into ROS.*

If Gazebo detects **another Gazebo Transport publisher on `/clock` at startup**, this world publishes only `/world/<world_name>/clock`. Other simulations or bidirectional bridges can affect this check.

Bridge the Gazebo clock into ROS `/clock`. Return Home uses simulation time; a missing clock or stale feedback can cause its preflight check to time out. **The cause and recovery for this incident remain unverified.**

## 2. Check

Use a diagnostic terminal with the [shared environment](../README.md#0-environment--workspace-b). Keep T1 running and Gazebo ▶ playing. Gazebo, the bridge and the diagnostic terminal must use the same `GZ_PARTITION`.

```bash
export ROS_DOMAIN_ID=10
gz topic -l | rg '(^/clock$|^/world/.*/clock$)'
ros2 topic info /clock --verbose
```

The following example uses world `empty`; first confirm it matches the actual topic:

```bash
gz topic -e -t /world/empty/clock
```

Check that **`sim` time advances**, then press Ctrl+C.

| Observation | Action |
| --- | --- |
| Gazebo time does not advance | Check for a paused or stalled simulation |
| World clock advances; ROS clock is missing | Check the bridge source, ROS domain and discovery settings |
| ROS time advances; joint timestamps remain frozen | Check the joint-state publisher and controllers |

Two identical timestamps do not prove the simulation is paused. A discovered topic does not prove time is advancing.

## 3. Fix: select one clock source

Replace the old clock bridge and choose one option below. Stop a manually started bridge with Ctrl+C in its terminal; replace a T1-managed bridge in its launch configuration.

**A — Gazebo's global `/clock` carries valid data:**

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

**B — The world clock `/world/empty/clock` is verified to work:**

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/world/empty/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  --ros-args -r /world/empty/clock:=/clock
```

`[` means **Gazebo → ROS**; `-r` renames the ROS output to `/clock`. Keep the quotes and use one ROS simulation-clock source.

## 4. Verify Home

Keep the bridge running. In another terminal, run each check separately and press Ctrl+C after observing several updates:

```bash
ros2 topic echo /clock rosgraph_msgs/msg/Clock --field clock
```

```bash
ros2 topic echo /joint_states sensor_msgs/msg/JointState --field header.stamp
```

Both timestamps should advance and remain close. Confirm the previous motion has finished, then run the planning preview:

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

Expect `HOME PLAN READY` or `HOME ALREADY REACHED`. Preview does not execute Home. If validation still fails, check the [feedback conditions](../../../src/execution/return_home.cpp): fresh, stationary, time-consistent samples must arrive within 8 s.

References: [Gazebo bridge](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md) · [Clock selection source (gz-sim8)](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/SimulationRunner.cc#L847) · [ROS time](https://design.ros2.org/articles/clock_and_time.html) · [Gazebo partitions](https://gazebosim.org/api/transport/13/envvars.html).
