# FR3 Trajectory Optimization Experiments

**Robotic surfacing · Motion planning · Trajectory time parameterization · ROS 2 Jazzy / MoveIt 2 / Gazebo**

This directory documents experiments on process-constrained robotic motion. The primary research question is whether TCP speed-based retiming can deliver more consistent tool motion than conventional time-optimal trajectory generation (TOTG), while preserving path accuracy, tool orientation and robot motion constraints.

## 1. Why constant TCP speed is needed

Industrial surface processing is different from ordinary point-to-point motion: the tool performs work continuously along a path. A robot that reaches every waypoint accurately can still produce an inconsistent surface if its travel speed varies.

In welding or material deposition, assuming a constant material feed rate and deposition efficiency,

$$
\boxed{m_\ell=\frac{\eta_m\dot m}{v_{\mathrm{TCP}}}}
$$

where $m_\ell$ is deposited mass per unit path length, $\dot m$ is material feed rate, $\eta_m$ is deposition efficiency and $v_{\mathrm{TCP}}$ is the tool's translational speed relative to the workpiece.

For an arc-based process, a simplified heat-input-per-length model is

$$
H_\ell=\frac{\eta_h VI}{v_{\mathrm{TCP}}},
$$

where $V$ is arc voltage, $I$ is current and $\eta_h$ is thermal efficiency. With speed in mm/s and power in watts, the heat input is in J/mm.

| TCP speed | Relative material / heat input per length* | Potential process consequence |
| ---: | ---: | --- |
| 5 mm/s | 2.00× | Excessive local deposition or heat input |
| 8 mm/s | 1.25× | Higher input than nominal |
| **10 mm/s** | **1.00×** | Reference condition |
| 12 mm/s | 0.83× | Lower input than nominal |
| 20 mm/s | 0.50× | Insufficient deposition or heat input |

*Illustrative inverse-speed relationship, holding feed, power and efficiencies fixed. Actual bead geometry, dilution and thermal behavior also depend on process parameters and material properties. These are not measured manufacturing results.*

![Effect of TCP speed on process input](tcp_speed_process_quality.svg)

*Figure 1. Why travel-speed variation matters in a simplified constant-feed and constant-power process.*

The same principle motivates controlled travel speed in robotic spraying, additive manufacturing, grinding and polishing, although those applications have additional process-specific variables such as contact force, standoff distance and tool speed.

### Process requirements

| Requirement | Purpose |
| --- | --- |
| Constant TCP linear speed | Consistent process input per unit length |
| Smooth acceleration and deceleration | Avoid abrupt changes in motion and process input |
| Controlled tool orientation | Maintain the intended process angle |
| Accurate Cartesian path | Process the correct region of the workpiece |
| Collision and singularity avoidance | Maintain feasible, safe motion |

Constant speed refers to the **magnitude** of the translational velocity, not a fixed velocity vector. Direction changes along curved and raster paths. For flat surfacing the orientation may be fixed; curved surfaces generally require a varying orientation reference.

## 2. How the robot achieves constant TCP speed

![Comparison of trajectory timing architectures](tcp_timing_method_architecture.svg)

*Figure 2. Common geometric path, two timing strategies and shared validation.*

A path defines where the robot moves; time parameterization defines how fast it moves. From the translational Jacobian,

$$
v_{\mathrm{TCP}}=\|J_v(\mathbf q)\dot{\mathbf q}\|_2.
$$

If $\ell$ is Cartesian arc length and the motion progresses forward along the path, $v_{\mathrm{TCP}}=\dot\ell$. Constant process speed therefore requires $\dot\ell=v_{\mathrm{ref}}$ during the working region.

For discrete waypoints, initialize each segment duration by

$$
\boxed{\Delta t_k=\frac{\Delta\ell_k}{v_{\mathrm{ref}}}
\approx\frac{\|\mathbf p_k-\mathbf p_{k-1}\|_2}{v_{\mathrm{ref}}}}.
$$

At 5 mm spacing and 10 mm/s target speed, the nominal segment duration is 0.5 s. A 100 mm working pass takes 10 s at steady speed, excluding separate acceleration/deceleration ramps.

![Distance-based waypoint timing](tcp_retiming_waypoints.svg)

*Figure 3. Nominal timestamps; not a guarantee of instantaneous speed.*

Joint interpolation, nonlinear forward kinematics and dynamic limits can cause deviations between waypoints. Recompute consistent joint derivatives, validate the interpolated trajectory and measure the actual TCP motion. At sharp raster corners, use bounded-acceleration ramps or rounded transitions; do not demand nonzero speed through an instantaneous direction change.

## 3. Experimental methods

| Method | Objective | Status |
| --- | --- | --- |
| A — TOTG | Minimize feasible travel time under joint motion limits | Baseline implementation available |
| B — TCP speed retiming | Track prescribed Cartesian process speed | Local timing implementation; reported successful planning preview |
| C — Constrained cost optimization | Explicitly balance speed error, smoothness and constraints | Future systematic study |

For Method A, with normalized path progress $s$,

$$
\min T=\int_0^1\frac{ds}{\dot s}.
$$

Method B explicitly targets the desired arc-length rate rather than minimum time. A future Method C can minimize normalized speed error and speed fluctuations within each working pass:

$$
C_v=\frac{1}{N}\sum_{k\in\mathcal W}
\left(\frac{v_k-v_{\mathrm{ref}}}{v_{\mathrm{ref}}}\right)^2,
\qquad
C_s=\frac{1}{M}\sum_{(k,k+1)\in\mathcal E}
\left(\frac{v_{k+1}-v_k}{v_{\mathrm{ref}}}\right)^2.
$$

Here $\mathcal W$ is a nonempty set of uniformly time-sampled working points, $N=|\mathcal W|$, and $\mathcal E$ contains adjacent samples within the same working pass, $M=|\mathcal E|>0$. A cost function encourages the objective but does not guarantee a hard speed tolerance. Validate all constraints; reject infeasible trajectories.

![Expected velocity profiles](tcp_speed_profiles.svg)

*Figure 4. Illustrative comparison only; the curves are not measured data.*

## 4. Experiment plan and evaluation

Start with a controlled A/B comparison on a fixed-orientation 100 mm straight reference at 10 mm/s. Keep the reference, initial joint configuration, controller, scene, scaling and application preset identical. Change only the timing method, and verify comparable joint paths and Cartesian geometry. Use unused numbered CSV files.

| Stage | Reference | Purpose |
| --- | --- | --- |
| 1 | Linear | Isolate timing effects |
| 2 | Arc | Validate curved-path speed and orientation |
| 3 | Raster | Validate each working pass and transition |
| 4 | Raster + geometric constraints | Evaluate combined process and robot feasibility |

Use the current [six-terminal experiment guide](../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md) for exact commands, filenames and the latest reference coordinates. Historical example IDs in individual experiment notes are not mandatory.

| Evaluation metric | Proposed initial target |
| --- | --- |
| Mean working TCP speed | 10 mm/s nominal |
| Speed RMSE | ≤ 0.5 mm/s |
| Speed standard deviation | ≤ 0.5 mm/s |
| Time within 9.5–10.5 mm/s | ≥ 95% (exploratory benchmark) |
| Maximum orientation error | ≤ 1° for fixed-orientation test |
| Collision / joint-limit violations | 0 |

Evaluate planned and measured values separately using the same predefined working region. Use time weighting for irregular timestamps. Record acceleration, path error, joint margins and singularity metrics as well. The numerical targets are proposed simulation benchmarks, not approved manufacturing specifications.

### Current documented evidence

The terminal guide reports a successful **planning-only** preview on the higher-Z linear reference:

| Planned metric | Reported result |
| --- | ---: |
| Original / selected speed cost | 64.55969331 / 0.00701453 |
| Mean TCP speed | 10.08817 mm/s |
| Speed RMSE | 0.83753 mm/s |
| Time within target band | 41.2% |
| Invalid samples | 0 |

The reported improvement in planned speed cost does not establish that all process targets are met: RMSE and in-band coverage remain outside the proposed benchmarks. Measured execution improvement and raster performance are not established by this preview. See the terminal guide for candidate details and troubleshooting.

> [!IMPORTANT]
> Simulation only: disconnect the physical FR3 and its bridge, use one motion-command owner and preview before execution. A TOTG fallback is not a successful TCP-speed trial. Do not bypass failed trajectory checks.

## 5. Documentation index

| Document | Purpose |
| --- | --- |
| [Trajectory Time Parameterization — Two Methods](Trajectory%20Time%20Parameterization_two%20method.md) | Detailed TOTG and TCP-speed mathematical derivations, C++ examples and A/B evaluation |
| [Constant TCP Speed and Smoothness](../TCP_CONSTANT_SPEED_AND_SMOOTHNESS.md) | Speed/orientation costs, raster transition design and file responsibilities |
| [FR3 Experiment Terminal Guide](../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md) | Current ROS launch commands, data recording, plotting and troubleshooting |

~~~text
Experiment/
├── README.md
├── Trajectory Time Parameterization_two method.md
├── tcp_speed_process_quality.svg
├── tcp_timing_method_architecture.svg
├── tcp_retiming_waypoints.svg
└── tcp_speed_profiles.svg
~~~

## 6. Research scope

This work belongs to **process-constrained motion planning and trajectory optimization** for robotic manipulation. The goal is not simply to make the robot move faster, but to make its motion suitable for the manufacturing process while respecting the robot's kinematic, dynamic and safety constraints.
