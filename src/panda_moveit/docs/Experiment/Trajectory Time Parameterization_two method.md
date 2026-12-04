# Trajectory Time Parameterization: TOTG vs. TCP Speed Retiming

**FR3 · ROS 2 Jazzy · MoveIt 2 · Gazebo · Robotic Surfacing**

> **Research question:** Can Cartesian speed-based retiming improve the stability of TCP motion during surfacing compared with standard time-optimal joint-space retiming?

## 1. Experimental design

| Parameter | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| Experiment ID | 09 | 10 |
| Timing mode | totg | tcp_speed |
| Objective | Minimum feasible motion time | Prescribed TCP process speed |
| Target TCP speed | 10 mm/s (evaluation only) | 10 mm/s (timing target) |
| Application | surfacing | surfacing |
| Cartesian path | 100 mm straight line | Same |
| Reference spacing | 5 mm | Same |
| Initial configuration | Home | Same |
| Reference orientation | Fixed | Same |

Keep the reference path, initial joint state, IK inputs, controller, scaling factors, collision scene and simulation conditions identical. Where possible, reuse the same pre-retiming joint path and check the final Cartesian geometry because TOTG can refit the path. Use unused experiment IDs if 09 or 10 already exist.

![Trajectory timing architecture](tcp_timing_method_architecture.svg)

*Figure 1. Common geometric input, two timing objectives and shared execution validation.*

## 2. Mathematical foundation

A geometric path defines **where** the robot moves. Time parameterization defines **when** it reaches each position.

Let $s\in[0,1]$ denote dimensionless path progress, $u=\dot s\geq0$ its rate, and $\alpha=\ddot s$ its acceleration. The joint-space path and its derivatives are

$$
\begin{aligned}
\mathbf q(t)&=\mathbf q(s(t)),\\
\dot{\mathbf q}&=\mathbf q'(s)u,\\
\ddot{\mathbf q}&=\mathbf q''(s)u^2+\mathbf q'(s)\alpha.
\end{aligned}
$$

The TCP position and translational speed follow from forward kinematics and the translational Jacobian:

$$
\mathbf p(s)=FK_p(\mathbf q(s)),\qquad
v_{\mathrm{TCP}}=\|J_v(\mathbf q)\dot{\mathbf q}\|_2.
$$

Define the Cartesian distance per unit of normalized progress and the TCP arc length:

$$
g(s)=\|J_v(\mathbf q(s))\mathbf q'(s)\|_2,\qquad
\ell(s)=\int_0^s g(\xi)\,d\xi.
$$

For forward motion,

$$
\boxed{v_{\mathrm{TCP}}=g(s)u(s)=\dot\ell.}
$$

| Symbol | Physical meaning | Unit |
| --- | --- | --- |
| $s$ | Normalized path progress | Dimensionless |
| $u,\alpha$ | Path progress rate and acceleration | 1/s, 1/s² |
| $\mathbf q$ | Joint configuration | rad |
| $\mathbf p$ | TCP position | m |
| $J_v$ | Translational Jacobian at the selected TCP | m/rad |
| $g(s)$ | Cartesian distance per unit progress | m |
| $\ell$ | Cartesian arc length | m |
| $v_{\mathrm{ref}}$ | Target process speed | m/s |

The two methods differ in how they choose $u(s)$, not in the definition of TCP speed.

## 3. Method A — Time-Optimal Trajectory Generation (TOTG)

### Objective and constraints

Find a fast feasible progress profile under scaled joint velocity and acceleration limits. The idealized path-timing problem is

$$
\boxed{\min_{u,\alpha} T=\int_0^1\frac{ds}{u(s)}}
$$

subject to

$$
\begin{aligned}
|q_i'(s)u|&\leq \dot q_{i,\max},\\
-\ddot q_{i,\max}&\leq q_i''(s)u^2+q_i'(s)\alpha\leq\ddot q_{i,\max},\\
u(0)&=u(1)=0.
\end{aligned}
$$

The velocity-only bound on progress is

$$
u(s)\leq u_{\max}(s)=
\min_{i:q_i'(s)\neq0}\frac{\dot q_{i,\max}}{|q_i'(s)|}.
$$

Acceleration constraints may further restrict the feasible speed. An equivalent phase-plane formulation uses $x=u^2$:

$$
\frac{dx}{ds}=2\alpha,\qquad
T=\int_0^1\frac{ds}{\sqrt{x(s)}}.
$$

The time integral is improper at rest endpoints. These equations describe the time-optimal path-timing problem; they are not a claim that MoveIt uses this exact numerical discretization.

### Resulting TCP speed

$$
\boxed{v_{\mathrm{TCP,A}}(s)=g(s)u_{\mathrm{TOTG}}(s)}
$$

Both factors may vary along the path. **TOTG does not explicitly target 10 mm/s**, and it is not necessarily faster than that reference at every point.

### C++ implementation

Verified repository source: [time_parameterization.cpp](../../src/trajectory/time_parameterization.cpp).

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
| --- | --- |
| t | Robot trajectory |
| v, a | Joint velocity and acceleration scaling factors |
| 0.001 | TOTG path-fitting tolerance, not the control period |
| computeTimeStamps() | Generate timestamps and joint derivatives |

MoveIt may refit/resample the geometric path within its configured tolerance; validate path accuracy after retiming.

## 4. Method B — Constant TCP Speed Retiming

### Continuous formulation

The desired process speed is

$$
v_{\mathrm{ref}}=10\ \mathrm{mm/s}=0.010\ \mathrm{m/s}.
$$

Instead of maximizing feasible path progress, prescribe the Cartesian arc-length rate:

$$
\boxed{\dot\ell=v_{\mathrm{ref}}}
\qquad\Longrightarrow\qquad
u_{\mathrm{ref}}(s)=\frac{v_{\mathrm{ref}}}{g(s)},\quad g(s)>0.
$$

For a fixed differentiable path and a constant reference speed, the required joint derivatives are

$$
\begin{aligned}
\dot{\mathbf q}&=\mathbf q'(s)\frac{v_{\mathrm{ref}}}{g(s)},\\
\ddot{\mathbf q}&=\mathbf q''(s)\frac{v_{\mathrm{ref}}^2}{g(s)^2}
-\mathbf q'(s)\frac{v_{\mathrm{ref}}^2g'(s)}{g(s)^3}.
\end{aligned}
$$

Even constant TCP speed can require varying joint velocities and accelerations. The desired speed is feasible only when the path and motion limits permit it.

### Discrete implementation

For segment $k$ from waypoint $k-1$ to $k$, use forward kinematics to obtain $\mathbf p_k=FK_p(\mathbf q_k)$. Then

$$
\Delta\ell_k=\int_{s_{k-1}}^{s_k}g(s)\,ds
\approx\|\mathbf p_k-\mathbf p_{k-1}\|_2.
$$

Allocate the segment duration and cumulative timestamp:

$$
\boxed{\Delta t_k=\frac{\Delta\ell_k}{v_{\mathrm{ref}}}},
\qquad
t_k=t_{k-1}+\Delta t_k.
$$

The corresponding mean joint velocity is

$$
\bar{\dot{\mathbf q}}_k=
\frac{\mathbf q_k-\mathbf q_{k-1}}{\Delta t_k}.
$$

The chord-length approximation is exact for a straight Cartesian segment, but the actual joint-interpolated motion need not follow the chord exactly.

### Numerical example

![Nominal Cartesian waypoint timing](tcp_retiming_waypoints.svg)

*Figure 2. Nominal timestamps for the first five 5 mm segments, without start/stop ramps.*

| Quantity | Value |
| --- | ---: |
| Path length | 100 mm |
| Waypoint spacing | 5 mm |
| Waypoints including endpoints | 21 |
| Segments | 20 |
| Nominal segment duration | 0.5 s |
| Ideal steady-speed duration | 10 s |

$$
\Delta t_k=\frac{5\ \mathrm{mm}}{10\ \mathrm{mm/s}}=0.5\ \mathrm{s},
\qquad
T_{\mathrm{steady}}=\frac{100\ \mathrm{mm}}{10\ \mathrm{mm/s}}=10\ \mathrm{s}.
$$

For comparison, a hypothetical TOTG duration of 0.25 s over the same 5 mm chord gives a nominal 20 mm/s. This is an example, not a measured result. If the motion starts and ends at rest within the 100 mm line, finite acceleration ramps generally increase its duration relative to the ideal constant-speed case.

### C++ reference implementation

> [!NOTE]
> The full local tcp_speed implementation has not been verified against the remote repository. The following illustrates the distance-based timing step only.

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

This updates durations, not a complete executable trajectory. Handle zero-displacement/rotation-only segments separately, recompute consistent derivatives, and check sampled joint dynamics, collision clearance, path and orientation accuracy. Equal segment-average speeds do not guarantee constant instantaneous speed.

## 5. Expected speed profiles and method comparison

![Expected TCP speed profiles](tcp_speed_profiles.svg)

*Figure 3. Schematic speed profiles; not measured data or a prediction of exact execution times.*

| Property | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| Governing condition | Minimize total time | Match process speed in working region |
| Cartesian speed | Emerges from timing and kinematics | Explicit target |
| Joint limits | Part of timing problem | Must be enforced and validated |
| Start/stop | Rest-to-rest timing | Feasible ramps required |
| Primary evaluation | Duration and feasibility | Speed RMSE and variation |

For raster surfacing, apply the target to each predefined deposition pass. At transitions, use feasible smooth speed ramps or rounded geometry; a sharp corner cannot be traversed at nonzero speed with bounded acceleration. Keep the deposition-region definition identical in all experiments.

## 6. Future Method C — Constrained cost-function optimization

Direct distance-based retiming is not the same as explicitly minimizing a numerical objective. A future experiment can optimize segment durations and consistent joint derivatives using the following costs.

For uniformly time-sampled working indices $\mathcal W$ and consecutive pairs $\mathcal E$ within the same working pass, with nonempty sets:

$$
C_v=\frac{1}{|\mathcal W|}\sum_{k\in\mathcal W}
\left(\frac{\|J_v(\mathbf q_k)\dot{\mathbf q}_k\|_2-v_{\mathrm{ref}}}
{v_{\mathrm{ref}}}\right)^2
$$

$$
C_s=\frac{1}{|\mathcal E|}\sum_{(k,k+1)\in\mathcal E}
\left(\frac{v_{k+1}-v_k}{v_{\mathrm{ref}}}\right)^2
$$

$$
C_a=\frac{1}{N}\sum_{k=1}^{N}
\|D_a^{-1}\ddot{\mathbf q}_k\|_2^2
$$

Here $D_a$ is a diagonal matrix of positive joint-acceleration normalization scales and $N$ is the number of trajectory samples used for the acceleration penalty. For irregular sampling use time weighting and a time-normalized speed derivative.

$$
\boxed{\min_{\Delta t,\ \mathrm{consistent\ derivatives}}
w_vC_v+w_sC_s+w_aC_a}
$$

| Cost | Purpose |
| --- | --- |
| $C_v$ | Track 10 mm/s |
| $C_s$ | Reduce working speed fluctuations |
| $C_a$ | Regularize joint acceleration |

Enforce positive durations, feasible boundary velocities, joint position/velocity/acceleration limits, path and orientation tolerances, collision and singularity margins. For a strict process-speed requirement, add a hard speed tolerance and reject infeasible trajectories rather than just increasing a cost weight.

If the geometric path must also change, incorporate orientation and other geometric costs into IK/path optimization. Timing alone cannot fix an incorrect waypoint pose. See [Constant and Smooth TCP Motion](../TCP_CONSTANT_SPEED_AND_SMOOTHNESS.md) for raster transitions and orientation costs.

## 7. Gazebo evaluation and experimental record

Follow the [FR3 Experiment Terminal Guide](../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md) for the six-terminal workflow. Disconnect physical FR3 and its bridge, use one motion owner, select unused CSV paths, return to the same initial state, and preview and validate before execution. A fallback to TOTG is not a successful Method B run.

Use planned and measured TCP speed separately, with the same predefined spatial working region and uniform time sampling (or time weighting for irregular timestamps).

$$
\mathrm{RMSE}_v=\sqrt{\frac{1}{M}\sum_{k=1}^M(v_k-v_{\mathrm{ref}})^2},
\qquad
\sigma_v=\sqrt{\frac{1}{M}\sum_{k=1}^M(v_k-\bar v)^2}.
$$

| Metric | A — 09 | B — 10 |
| --- | --- | --- |
| Mean working speed (mm/s) | TBD | TBD |
| Working speed RMSE (mm/s) | TBD | TBD |
| Working speed standard deviation (mm/s) | TBD | TBD |
| Maximum absolute speed error (mm/s) | TBD | TBD |
| Time within 9.5–10.5 mm/s (%) | TBD | TBD |
| Maximum orientation error (deg) | TBD | TBD |
| Process duration (s) | TBD | TBD |
| Peak joint velocity / acceleration | TBD | TBD |
| Cartesian tracking error | TBD | TBD |
| Minimum singularity / collision margin | TBD | TBD |

The ±0.5 mm/s band is a proposed experimental tolerance, not an approved industrial specification. Report failures and repeat trials. No measured results have been inserted.

### Local implementation check

~~~bash
cd ~/panda_franka_robot
ros2 launch panda_moveit reference_tracking.launch.py --show-args

grep -RInE \
'timing_mode|target_tcp_speed|setWayPointDurationFromPrevious|computeTimeStamps' \
src/panda_moveit/src src/panda_moveit/include src/panda_moveit/launch

git status --short
git diff -- src/panda_moveit
~~~

Verify the local code and installed arguments, rebuild if source changed, and confirm the selected timing method from the logs. If no candidate passes, identify the failed joint/sample/constraint before retesting.

## 8. Summary

**A:** minimize feasible motion time. **B:** prescribe Cartesian process speed. **C:** explicitly optimize speed tracking and smoothness under constraints.

The comparison tests whether changing trajectory timing improves measured process performance, not merely whether the waypoint timestamps imply 10 mm/s.

**Source files:** [TOTG](../../src/trajectory/time_parameterization.cpp) · [Reference tracker](../../src/reference_tracker.cpp) · [Tracking launch](../../launch/reference_tracking.launch.py).
