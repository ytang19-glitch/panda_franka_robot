# Trajectory Time Parameterization — TOTG vs. Constant TCP Speed

## 1. Objective

Compare the original MoveIt2 time-optimal trajectory generation (TOTG) with TCP speed-based retiming for robotic surfacing. The goal is to maintain a stable tool-center-point (TCP) linear speed during material deposition while respecting robot motion constraints.

| Parameter | Experiment A | Experiment B |
|---|---|---|
| Algorithm | Original TOTG | TCP speed-based retiming |
| timing_mode | totg | tcp_speed |
| application | surfacing | surfacing |
| Target TCP speed | 10 mm/s (evaluation reference) | 10 mm/s (retiming target) |
| Path | 100 mm linear | Same |
| Initial configuration | Home | Home |
| Experiment ID | 09 | 10 |

Keep the Cartesian path, IK configuration, controller, scaling factors and simulation conditions identical wherever applicable. Use distinct experiment IDs to avoid overwriting data.

## 2. System architecture

~~~mermaid
flowchart TD
    A[Cartesian reference path] --> B[Inverse kinematics]
    B --> C[Joint-space waypoints]
    C --> D[Experiment A: TOTG]
    C --> E[Experiment B: TCP speed retiming]
    D --> F[Timed joint trajectory]
    E --> F
    F --> G[Validation and trajectory controller]
    G --> H[Measured TCP speed and joint states]
    H --> I[Experimental evaluation]
~~~

A geometric path specifies **where** the robot moves; time parameterization specifies **when** it reaches each waypoint.

## 3. Method A — Time-Optimal Trajectory Generation (TOTG)

### Mathematical formulation

Given a joint-space path parameterized by progress $s \in [0,1]$:

$$
\mathbf q=\mathbf q(s)
$$

The idealized time-optimal objective is:

$$
\min T=\int_0^1 \frac{1}{\dot s}\,ds
$$

Using the chain rule:

$$
\dot{\mathbf q}=\mathbf q'(s)\dot s
$$

$$
\ddot{\mathbf q}=\mathbf q''(s)\dot s^2+\mathbf q'(s)\ddot s
$$

Subject to joint velocity and acceleration limits:

$$
|\dot q_i|\leq \dot q_{i,\max},\qquad
|\ddot q_i|\leq \ddot q_{i,\max}
$$

TOTG prioritizes fast feasible execution under these limits. It does not explicitly enforce a constant Cartesian process speed. MoveIt's path fitting may also change the geometric path within its configured tolerance.

### Corresponding C++ implementation (verified on GitHub)

Source: [time_parameterization.cpp](../../src/trajectory/time_parameterization.cpp)

~~~cpp
void timeParameterize(
    robot_trajectory::RobotTrajectory& t,
    double v, double a)
{
    if (!(v > 0 && v <= 1 && a > 0 && a <= 1))
        throw std::invalid_argument("Invalid scaling");

    trajectory_processing::
        TimeOptimalTrajectoryGeneration timing(0.001);

    if (!timing.computeTimeStamps(t, v, a))
        throw std::runtime_error("Retiming failed");
}
~~~

| Code | Meaning |
|---|---|
| t | Robot trajectory |
| v | Joint velocity scaling factor |
| a | Joint acceleration scaling factor |
| 0.001 | Path fitting tolerance, not the control period |
| computeTimeStamps() | Computes timed trajectory, velocities and accelerations |

TCP linear speed is determined by the translational Jacobian:

$$
v_{\mathrm{TCP}}=\|J_v(\mathbf q)\dot{\mathbf q}\|_2
$$

Therefore, satisfying joint limits does not guarantee a constant TCP speed.

## 4. Method B — Constant TCP Speed Retiming

### Mathematical formulation

Calculate TCP positions from forward kinematics:

$$
\mathbf p_k=FK_p(\mathbf q_k)
$$

Calculate the Cartesian chord length between successive waypoints:

$$
\Delta s_k=\|\mathbf p_k-\mathbf p_{k-1}\|_2
$$

Allocate segment duration using the target speed:

$$
\boxed{\Delta t_k=\frac{\Delta s_k}{v_{\mathrm{ref}}}}
$$

Accumulate timestamps:

$$
t_k=t_{k-1}+\Delta t_k
$$

Approximate the mean joint velocity over each segment:

$$
\dot{\mathbf q}_{k-1/2}\approx
\frac{\mathbf q_k-\mathbf q_{k-1}}{\Delta t_k}
$$

### Numerical example

Assuming 5 mm waypoint spacing:

| Quantity | Value |
|---|---:|
| Path length | 100 mm |
| Reference speed | 10 mm/s |
| Waypoint spacing | 5 mm |
| Waypoints (including endpoints) | 21 |
| Segment duration | 0.5 s |
| Ideal constant-speed duration | 10 s |

~~~text
P0 ---- P1 ---- P2 ---- P3 ---- ... ---- P20
0 mm    5 mm   10 mm   15 mm            100 mm
0 s     0.5 s  1.0 s   1.5 s            10 s
~~~

The 10 s duration excludes additional time required for acceleration and deceleration if the robot starts and ends at rest.

### Corresponding C++ reference implementation

> **Implementation status:** The TOTG implementation was verified in the remote main branch. The complete tcp_speed implementation was not verified there. The following is illustrative C++ for the distance-based timing step, not a confirmed excerpt from the local implementation or a complete executable retimer.

~~~cpp
const double target_tcp_speed = 0.010; // m/s

for (std::size_t k = 1;
     k < trajectory.getWayPointCount(); ++k)
{
    const auto& previous = trajectory.getWayPoint(k - 1);
    const auto& current  = trajectory.getWayPoint(k);

    const Eigen::Vector3d p_prev =
        previous.getGlobalLinkTransform(tcp_link).translation();

    const Eigen::Vector3d p_curr =
        current.getGlobalLinkTransform(tcp_link).translation();

    const double ds = (p_curr - p_prev).norm();

    if (ds <= 1e-9)
        throw std::runtime_error("Zero TCP displacement requires special handling");

    const double dt = ds / target_tcp_speed;
    trajectory.setWayPointDurationFromPrevious(k, dt);
}
~~~

| Code | Mathematical operation |
|---|---|
| getGlobalLinkTransform() | Forward kinematics |
| (p_curr - p_prev).norm() | Cartesian segment distance |
| ds / target_tcp_speed | Segment duration |
| setWayPointDurationFromPrevious() | Update segment timing |

**Important:** Updating durations alone is insufficient for safe execution. Recompute consistent waypoint velocities and accelerations, handle orientation-only motion and repeated positions, ensure positive durations, enforce joint velocity/acceleration limits, and validate collision clearance and Cartesian accuracy after interpolation. The chord-based method only guarantees nominal average segment speed, not instantaneous TCP speed.

## 5. Expected velocity profiles

~~~text
TCP speed
  ^
  |       /\___/\___/\          A: TOTG (illustrative)
  |      /           \
  |10 --/-----------------\---  B: target working speed
  |    /                   \
  |___/_____________________\_> time
     ramp    working     ramp
~~~

This figure illustrates the hypothesis only. Actual profiles must be obtained from Experiments 09 and 10. TOTG is not necessarily faster than the target at every point.

## 6. Future method — Cost-function-based trajectory optimization

Distance-based retiming is not equivalent to numerical cost-function optimization. A future Experiment C can optimize the segment durations explicitly.

### TCP speed tracking cost

For working samples in set $\mathcal W$:

$$
C_v=\frac{1}{|\mathcal W|}
\sum_{k\in\mathcal W}
\left(\frac{\|J_v(q_k)\dot q_k\|_2-v_{\mathrm{ref}}}
{v_{\mathrm{ref}}}\right)^2
$$

### Speed smoothness cost

For adjacent working samples:

$$
C_s=\frac{1}{|\mathcal W|-1}
\sum_{k,k+1\in\mathcal W}
\left(\frac{v_{k+1}-v_k}{v_{\mathrm{ref}}}\right)^2
$$

For nonuniform sampling, a time-normalized speed derivative can be used instead.

### Joint acceleration cost

$$
C_a=\frac{1}{N}\sum_{k=1}^N\|\ddot{\mathbf q}_k\|_2^2
$$

### Combined objective

$$
\boxed{
\min_{\Delta t_1,\ldots,\Delta t_{N-1}}
w_v C_v+w_s C_s+w_a C_a
}
$$

Subject to positive segment durations, joint velocity and acceleration limits, and appropriate boundary velocities. Apply speed tracking during the working region and use smooth acceleration/deceleration outside it. Normalize cost terms or choose dimensionally appropriate weights.

## 7. Experimental evaluation

Use measured TCP velocity rather than only planned waypoint timing. Evaluate both methods over the same predefined spatial working region.

$$
\mathrm{RMSE}_v=\sqrt{\frac{1}{M}\sum_{k=1}^M(v_k-v_{\mathrm{ref}})^2}
$$

$$
\sigma_v=\sqrt{\frac{1}{M}\sum_{k=1}^M(v_k-\bar v)^2}
$$

| Metric | Experiment 09 | Experiment 10 |
|---|---|---|
| Mean working TCP speed (mm/s) | TBD | TBD |
| TCP speed RMSE (mm/s) | TBD | TBD |
| TCP speed standard deviation (mm/s) | TBD | TBD |
| Maximum absolute speed error (mm/s) | TBD | TBD |
| Process duration (s) | TBD | TBD |
| Maximum joint velocity / acceleration | TBD | TBD |
| Cartesian tracking error | TBD | TBD |
| Minimum singularity / collision margin | TBD | TBD |

Use uniform time sampling or time-weighted metrics for nonuniform timestamps. Repeat experiments under identical conditions and report variability. No measured results are assumed in this document.

## 8. Locate and verify the local implementation

~~~bash
cd ~/panda_franka_robot

grep -RInE \
'timing_mode|target_tcp_speed|setWayPointDurationFromPrevious|computeTimeStamps' \
src/panda_moveit/src \
src/panda_moveit/include \
src/panda_moveit/launch

git status --short
git diff -- src/panda_moveit
~~~

Confirm that both timing modes exist in the local source and launch configuration, rebuild the package if needed, and verify from logs that the intended mode is selected before executing either experiment.

## 9. Summary

| Stage | Method | Main objective |
|---|---|---|
| A — 09 | TOTG | Minimize feasible motion time |
| B — 10 | TCP speed-based retiming | Allocate time according to Cartesian distance and target speed |
| C — Future | Constrained cost-function optimization | Balance speed tracking, smoothness and robot constraints |

The first comparison isolates the effect of timing strategy. The future optimization stage investigates whether explicit optimization improves the process further.

### Source files

- [Time parameterization](../../src/trajectory/time_parameterization.cpp)
- [Reference tracker](../../src/reference_tracker.cpp)
- [Reference tracking launch](../../launch/reference_tracking.launch.py)
