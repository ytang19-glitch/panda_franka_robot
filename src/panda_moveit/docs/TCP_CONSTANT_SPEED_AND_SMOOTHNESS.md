# Constant and Smooth TCP Motion for Robotic Surfacing

**FR3 · MoveIt 2 · ROS 2 Jazzy · Raster Surfacing**

## 1. Process objective

Maintain a prescribed TCP linear speed and tool orientation while following the workpiece, without violating joint, collision or singularity constraints. For the initial Gazebo study, use a target speed of 10 mm/s and a fixed tool orientation on a flat surface. A constant **speed** means constant velocity magnitude; the velocity vector changes direction between raster passes.

~~~text
                 Raster path (top view)

  Start ─────────────────────► A
                               │ transition
  B ◄──────────────────────────┘
  │ transition
  └──────────────────────────► C
                               │ transition
  End ◄────────────────────────┘
~~~

| Phase | Speed reference | Orientation |
| --- | --- | --- |
| Approach / lead-in | Smooth acceleration to process speed | Align to process orientation |
| Working pass | 10 mm/s | Fixed reference |
| Row transition | Feasible smooth speed profile | Fixed for the flat-surface example |
| Lead-out / retract | Smooth deceleration or transition | As required |

~~~text
 TCP speed (mm/s)
 10 |    /──────────\     /──────────\     /──────────\
    |   /            \___/            \___/            \
  0 |__/
    +----------------------------------------------------> time
          Working 1         Working 2         Working 3
                       Turn              Turn
~~~

Conceptual figure, not measured data. Define the working region before optimization and evaluation. Reserve lead-in/out space or use feasible smooth blends; do not silently exclude slow samples inside a required deposition region. If deposition must continue through turns, design the turn geometry and speed jointly and validate the process there too.

## 2. Why time parameterization is the key

A Cartesian path specifies **where** the tool moves; a time-parameterized trajectory specifies **when** it reaches each position and how it moves between them. The same geometric path can be traversed at different speeds.

For a differentiable Cartesian path parametrized by arc length $s$,

$$
\mathbf p(t)=\mathbf p(s(t)),\qquad
\dot{\mathbf p}(t)=\frac{d\mathbf p}{ds}\dot s(t).
$$

Since $\|d\mathbf p/ds\|=1$,

$$
\boxed{v_{\mathrm{TCP}}=\|\dot{\mathbf p}\|=\dot s}
\qquad (\dot s\geq0).
$$

Therefore, on a working pass, selecting $\dot s=v_{\mathrm{ref}}$ gives the desired continuous Cartesian speed on the ideal geometric path. For a sampled path, initialize segment durations using the Cartesian arc-length increment (approximated by the chord length for sufficiently dense waypoints):

$$
\Delta s_k \approx \|\mathbf p_{k+1}-\mathbf p_k\|,
\qquad
\boxed{\Delta t_k=\frac{\Delta s_k}{v_{\mathrm{ref}}}},
\qquad
t_k=\sum_{i=0}^{k-1}\Delta t_i.
$$

For 5 mm waypoint spacing and a target of 10 mm/s (0.01 m/s):

$$
\Delta t_k=\frac{5}{10}=0.5\ \mathrm{s}.
$$

~~~text
         5 mm       5 mm       5 mm       5 mm
 P0 ────────── P1 ───────── P2 ───────── P3 ───────── P4
 0.0 s         0.5 s        1.0 s        1.5 s        2.0 s
~~~

| Waypoint | Path distance (mm) | time_from_start (s) |
| --- | ---: | ---: |
| P0 | 0 | 0.0 |
| P1 | 5 | 0.5 |
| P2 | 10 | 1.0 |
| P3 | 15 | 1.5 |
| P4 | 20 | 2.0 |

A 100 mm working pass takes 10 s at steady speed, excluding ramps outside that pass. If the same 5 mm interval is assigned 0.25 s, its chord-average speed is 20 mm/s; assigning 1 s gives 5 mm/s.

### Why timestamps alone are insufficient

The controller interpolates joint positions and, depending on its configuration and supplied derivatives, joint velocities and accelerations. Forward kinematics is nonlinear. Consequently, equal Cartesian chord lengths and equal timestamps do not guarantee constant instantaneous TCP speed, fixed orientation between waypoints or feasible dynamics. Recompute consistent joint derivatives when retiming, use the controller's actual interpolation model, and sample the resulting trajectory before execution.

For a differentiable joint-space path $\mathbf q(s)$:

$$
\dot{\mathbf q}=\mathbf q'(s)\dot s,\qquad
\ddot{\mathbf q}=\mathbf q''(s)\dot s^2+\mathbf q'(s)\ddot s.
$$

These equations explain why a constant Cartesian speed can still cause changing joint velocities and accelerations. Near singularities, joint limits may prevent the desired process speed.

| Method | Main objective | TCP speed |
| --- | --- | --- |
| TOTG (Time-Optimal Trajectory Generation) | Efficient feasible timing under joint velocity/acceleration limits | Not prescribed by a TCP speed target |
| TCP-speed retiming | Track process speed while respecting constraints | Approximately constant in working regions when feasible |

## 3. Cost functions

### 3.1 TCP speed tracking

The translational Jacobian at the actual process TCP gives

$$
\mathbf v_{\mathrm{TCP},k}=J_v(\mathbf q_k)\dot{\mathbf q}_k,\qquad
v_k=\|\mathbf v_{\mathrm{TCP},k}\|_2.
$$

For a uniform time-sampled working region $\mathcal W$, let $N=|\mathcal W|>0$:

$$
\boxed{C_v=\frac{1}{N}\sum_{k\in\mathcal W}
\left(\frac{v_k-v_{\mathrm{ref}}}{v_{\mathrm{ref}}}\right)^2}.
$$

| Symbol | Meaning |
| --- | --- |
| $\mathbf q_k,\dot{\mathbf q}_k$ | Joint positions and velocities |
| $J_v$ | Translational Jacobian at the process TCP |
| $v_k$ | Predicted or measured TCP speed |
| $v_{\mathrm{ref}}$ | Positive target speed |
| $\mathcal W$ | Predetermined working samples |

| TCP speed (mm/s) | Single-sample normalized cost |
| ---: | ---: |
| 0 | 1.00 |
| 5 | 0.25 |
| 8 | 0.04 |
| 9 | 0.01 |
| **10** | **0.00** |
| 11 | 0.01 |
| 12 | 0.04 |
| 15 | 0.25 |
| 20 | 1.00 |

Use time-weighted averages for irregular sampling. A speed magnitude alone cannot detect motion in the wrong direction: validate path tracking and positive progress along the reference tangent.

### 3.2 TCP speed smoothness

Let $\mathcal E$ contain consecutive time-sample pairs within the same working pass, and $M=|\mathcal E|>0$:

$$
\boxed{C_s=\frac{1}{M}\sum_{(k,k+1)\in\mathcal E}
\left(\frac{v_{k+1}-v_k}{v_{\mathrm{ref}}}\right)^2}.
$$

For irregular time intervals, use a time-weighted tangential acceleration cost, normalized by an appropriate acceleration scale:

$$
a_{t,k}=\frac{v_{k+1}-v_k}{t_{k+1}-t_k}.
$$

| Sample time (s) | Fluctuating speed (mm/s) | Constant speed (mm/s) |
| ---: | ---: | ---: |
| 1 | 5 | 10 |
| 2 | 15 | 10 |
| 3 | 7 | 10 |
| 4 | 13 | 10 |
| 5 | 10 | 10 |

Both examples have mean speed 10 mm/s, but the fluctuating sequence has $C_v=0.136$ and nonzero smoothness cost, whereas the constant sequence has zero speed costs. These are illustrative values, not experiment results.

Penalize the full acceleration or jerk separately if vector-motion smoothness is required; smooth scalar speed does not by itself guarantee smooth directional changes.

### 3.3 Orientation and angular velocity

For fixed-orientation flat surfacing, all reference orientations are identical. With unit quaternions in the same reference frame:

$$
e_{R,k}=2\arccos\left(\operatorname{clamp}(|Q_{\mathrm{ref}}^TQ_k|,0,1)\right),
\qquad C_R=\frac{1}{N}\sum_{k\in\mathcal W}e_{R,k}^2.
$$

The existing [orientation_cost.cpp](../src/cost_functions/orientation_cost.cpp) computes the quaternion angular distance and squared error. In addition,

$$
\boldsymbol\omega_k=J_\omega(\mathbf q_k)\dot{\mathbf q}_k,\qquad
C_\omega=\frac{1}{N}\sum_{k\in\mathcal W}\|\boldsymbol\omega_k\|^2.
$$

Normalize angular errors and angular velocities by chosen scales before combining them with dimensionless costs. For curved workpieces, use a spatially varying process orientation and its desired angular velocity instead of penalizing all rotation.

**Important:** the tracker currently defaults to keeping the initial orientation, which can override the supplied reference. Explicitly select the intended behavior and verify the actual tool frame; the FR3 hand TCP is not automatically the calibrated welding torch tip.

## 4. Smooth raster transitions

For an arc-length-parametrized path with unit tangent $\mathbf T$ and curvature $\kappa$, the TCP acceleration is

$$
\ddot{\mathbf p}=\ddot s\,\mathbf T+\dot s^2\kappa\,\mathbf n.
$$

Even when $\ddot s=0$, a turn requires normal acceleration $a_n=v^2\kappa$. For a circular blend of radius $r$,

$$
a_n=\frac{v^2}{r},\qquad v\leq\sqrt{a_{n,\max}r}.
$$

A sharp corner has no continuous tangent; exact nonzero-speed traversal is incompatible with bounded acceleration. Use either a smooth blend that respects path tolerance and clearance, or stop/decelerate at the corner with a feasible ramp. Prefer continuous acceleration and bounded jerk when required. A circular blend may still need curvature smoothing at its boundaries.

## 5. Constrained optimization and execution

For a first implementation, keep the collision-checked joint path fixed and optimize segment durations and consistent derivatives. If the target is infeasible for that path, improve the IK or replan rather than weakening constraints.

$$
\min_{\Delta t,\ \text{consistent derivatives}}
w_v C_v+w_s C_s+w_\omega\bar C_\omega+w_a C_a
$$

Here $C_a$ is an optional normalized acceleration/jerk regularizer and $\bar C_\omega$ is normalized. If joint configurations are also decision variables, include geometric costs (orientation, joint continuity, singularity and clearance) in the objective. A fixed-path timing optimizer cannot correct incorrect waypoint orientations or positions.

| Cost | Purpose |
| --- | --- |
| TCP speed tracking | Match process speed |
| Speed smoothness | Reduce speed variation |
| Orientation | Maintain tool alignment |
| Angular velocity | Reduce unwanted tool rotation |
| Singularity / joint continuity | Avoid poor configurations and discontinuities |
| Collision / joint-limit margin | Favor safe geometric paths |

Subject to hard validation constraints:

$$
\begin{aligned}
&\Delta t_k>0,\quad q_{\min}\leq q_k\leq q_{\max},\\
&|\dot q_i|\leq\dot q_{i,\max},\quad |\ddot q_i|\leq\ddot q_{i,\max},\\
&d_{\mathrm{clearance}}\geq d_{\mathrm{safe}},\quad
\sigma_{\min}(J)\geq\sigma_{\mathrm{safe}},\\
&\|p-p_{\mathrm{ref}}\|\leq\epsilon_p,\quad
e_R\leq\epsilon_R,\\
&|v_{\mathrm{TCP}}-v_{\mathrm{ref}}|\leq\epsilon_v
\quad\text{in the required working region}.
\end{aligned}
$$

Apply appropriate scaled joint limits and a consistently defined singularity metric. Proposed Gazebo targets: $\epsilon_v=0.5$ mm/s and $\epsilon_R=1^\circ$; these are not calibrated industrial requirements. Validate interpolated samples, not just waypoints; sampling is not a continuous-time safety proof. Reject infeasible trajectories. If measured speed is outside tolerance despite a valid plan, diagnose controller tracking and feedback before considering closed-loop Cartesian speed correction.

~~~mermaid
flowchart TD
    A[Raster waypoints and process phases] --> B[Cartesian IK and geometric constraints]
    B --> C[Initialize durations from TCP distance / target speed]
    C --> D[Constrained TCP timing optimization]
    D --> E{Sampled trajectory validation}
    E -->|Fail| F[Diagnose IK or timing limits]
    F --> B
    E -->|Pass| G[Gazebo trajectory execution]
    G --> H[Measured TCP speed and orientation]
    H --> I[Compare planned and measured metrics]
~~~

## 6. Repository files and why they matter

| File / module | Role and required action | Status |
| --- | --- | --- |
| [reference_generator_node.cpp](../../panda_reference_trajectories/src/reference_generator_node.cpp) | Generate fixed-orientation Cartesian waypoints; extend local raster generator to identify work/transition segments | Existing generator on main; raster support needs verification |
| [reference_tracker.cpp](../src/reference_tracker.cpp) | Connect path generation, IK, timing, validation and execution; use selected optimized trajectory | Existing on main; speed integration must be verified locally |
| [time_parameterization.cpp](../src/trajectory/time_parameterization.cpp) | Existing TOTG baseline; keep for fair comparison | Existing on main |
| constant_tcp_speed.cpp | Initialize durations, optimize timing, regenerate derivatives, report candidate feasibility | Local V1 reported in terminal guide; not verified on main |
| [cost_functions.hpp](../include/panda_moveit/cost_functions.hpp) | Declare reusable cost interfaces | Existing; extend if needed |
| tcp_speed_cost.cpp / tcp_speed_smoothness.cpp | Suggested reusable speed objectives; reuse existing local functions rather than duplicate them | Proposed |
| [orientation_cost.cpp](../src/cost_functions/orientation_cost.cpp) | Compute orientation error | Existing |
| [weighted_ik.cpp](../src/optimization/weighted_ik.cpp) / [trajectory_optimizer.cpp](../src/optimization/trajectory_optimizer.cpp) | Select feasible joint configurations with geometric costs; existing optimizer operates on a finite candidate graph | Existing; integration into planning must be verified |
| [trajectory_validator.cpp](../src/trajectory/trajectory_validator.cpp) | Validate motion, path and constraints; add process-region checks if missing | Existing |
| [surfacing.yaml](../config/applications/surfacing.yaml) | Store application weights and proposed process targets/tolerances | Existing; new parameters require implementation |
| [reference_tracking.launch.py](../launch/reference_tracking.launch.py) | Select timing mode and forward ROS parameters | Existing; verify local speed arguments |
| experiment_logger / plot_experiment.py | Record and compare measured speed, orientation and working phases | Local evaluation tools reported; verify availability and fields |
| CMakeLists.txt / unit tests | Register new C++ sources and verify speed cost, duplicate points, timing, corner behavior and infeasibility | Update only when implementing new code |

**Cost evaluation is not optimization.** The checked main tracker calculates application costs as diagnostics after planning. Increasing a scoring weight alone does not change the selected trajectory. The timing optimizer must use the cost to select a feasible timing candidate, and the tracker must execute that candidate.

## 7. Experimental validation (Gazebo only)

Follow the [FR3 Experiment Terminal Guide](Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md). Keep the real robot disconnected, use a single motion-command owner and never bypass validation.

1. Debug the fixed-orientation 100 mm line first. Confirm local timing arguments with:

   ~~~bash
   ros2 launch panda_moveit reference_tracking.launch.py --show-args
   ~~~

2. Compare TOTG and TCP-speed timing on the same reference, initial configuration, scaling limits, controller and surfacing preset.
3. After linear timing passes, repeat the comparison on a raster with predefined working passes and transition geometry. Start with three 100 mm working passes, 20 mm row spacing and 5 mm waypoint spacing if feasible; confirm local generator support.
4. Start the logger before execution, use unused numbered CSV paths, preview first, then execute only after all checks pass. Verify the selected timing mode is TCP SPEED, not a TOTG fallback.
5. Evaluate planned and measured speed separately using simulation timestamps, the same working-region definition and the actual process TCP. Log pass/phase, speed, orientation error, angular velocity, path error and joint constraints when available. Inspect each pass as well as aggregate statistics.

| Metric (working region) | Proposed initial criterion |
| --- | --- |
| Mean TCP speed | 10 mm/s nominal |
| Speed RMSE | ≤ 0.5 mm/s |
| Speed standard deviation | ≤ 0.5 mm/s |
| Time in 9.5–10.5 mm/s band | ≥ 95% for exploratory comparison |
| Maximum orientation error | ≤ 1° |
| Collision / joint-limit violations | 0 |

For a hard process-speed requirement, validate the entire required region against its tolerance; the exploratory 95% metric alone is not a pass for that hard constraint. Also record per-pass duration, peak error and endpoint results. Repeat trials and retain failures.

### Known blocker

The terminal guide reports a local linear-path test with 100% Cartesian completion but no validated TCP timing candidate (sampled joint bounds/scaled dynamics/margin). Add per-joint and per-sample failure diagnostics in the local timing module. If the waypoint position or joint margin fails, replan geometry or improve IK; if velocity or acceleration fails, improve timing and derivative consistency. Raster testing and optimized execution remain unverified.

**Summary:** Geometry defines where the TCP moves; time parameterization defines how fast it moves; cost functions guide optimization; hard constraints and validation reject infeasible motion; controller feedback establishes actual process performance.
