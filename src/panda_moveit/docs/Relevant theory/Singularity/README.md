# Singularity Metrics for FR3 Cartesian Motion

A **kinematic singularity** is a configuration where the task Jacobian loses rank relative to its maximum attainable rank. The robot then loses an instantaneous motion direction. For the FR3 seven-joint arm performing a full six-dimensional TCP task, the usual nonsingular rank is six [1].

**Recommended evaluation:** use minimum singular value as the primary quantity for weakest-direction capability, condition number as a companion measure of directional imbalance, and manipulability as a secondary volume measure. Joint speed is an auxiliary execution diagnostic. Compare all Jacobian metrics with identical conventions and scaling.

[Back to surfacing costs and evaluation](../README.md) · [Multi-IK and joint-margin theory](../multi_ik_joint_margin/README.md)

## 1. What rank loss means physically

![Bent and extended planar two-link arms with computed TCP velocity ellipses showing a motion direction disappearing at full extension](figures/01_rank_loss_geometry.svg)

*Figure 1. Exact planar two-revolute-joint example with unit-length links and a position-only task. At full extension, joint rotation creates vertical TCP velocity but no first-order horizontal velocity. Ellipses are computed from the corresponding Jacobians. AI-authored, reproducible illustration; this is not FR3 geometry or experimental evidence.*

For link lengths $l_1,l_2$ and joint angles $q_1,q_2$:

$$
J_{xy}=
\begin{bmatrix}
-l_1\sin q_1-l_2\sin(q_1+q_2) & -l_2\sin(q_1+q_2)\\
l_1\cos q_1+l_2\cos(q_1+q_2) & l_2\cos(q_1+q_2)
\end{bmatrix},
\qquad \det J_{xy}=l_1l_2\sin q_2.
$$

At $q_1=q_2=0$, rank drops from two to one. This explains rank loss; it does **not** supply a single-joint singularity rule for FR3. Evaluate FR3's full task Jacobian rather than transferring a generic industrial-arm rule such as “J5 near zero.”

## 2. Define the Jacobian before comparing numbers

For joint angles $q\in\mathbb R^7$ and joint rates $\dot q\in\mathbb R^7$, MoveIt's geometric Jacobian at the selected TCP point is:

$$
\begin{bmatrix}v_{\mathrm{TCP}}\\\omega_{\mathrm{TCP}}\end{bmatrix}
=J(q)\dot q,
\qquad J=\begin{bmatrix}J_v\\J_\omega\end{bmatrix}\in\mathbb R^{6\times7}.
$$

$v_{\mathrm{TCP}}\in\mathbb R^3$ is linear velocity in m/s, $\omega_{\mathrm{TCP}}\in\mathbb R^3$ is angular velocity in rad/s, and joint rates are in rad/s. This **linear-then-angular** row order is MoveIt's convention; other libraries may reverse it. `getJacobian()` expresses these velocities in the joint group's reference frame [4].

The [Reference Tracker](../../../src/reference_tracker.cpp) evaluates:

$$
\bar J(q)=\begin{bmatrix}J_v(q)\\LJ_\omega(q)\end{bmatrix},
\qquad
\bar\xi=\begin{bmatrix}v_{\mathrm{TCP}}\\L\omega_{\mathrm{TCP}}\end{bmatrix}
=\bar J\dot q,
\qquad L=0.30\ \mathrm m.
$$

`characteristic_length` sets $L$, a chosen translation/rotation weighting rather than an intrinsic robot constant. With radians treated as dimensionless, the scaled singular values have length units and six-dimensional manipulability has units of length to the sixth power. They are **not dimensionless**.

An alternative convention is $\hat J=[J_v/L;J_\omega]=\bar J/L$. It preserves condition number but divides singular values by $L$ and manipulability by $L^6$. Changing only the angular-row weighting generally changes all three metrics. Do not transfer numerical thresholds between conventions without conversion.

Keep the robot model, joint order, TCP link and point, task rows, SI units, and $L$ consistent. Rotating the coordinate axes at the same TCP preserves these singular values; moving the TCP point or changing the task can change them. The tracker uses `getJacobian(..., tcp_link, Eigen::Vector3d::Zero(), jac)`, meaning the selected link's origin. Model a physical tool offset with the corresponding TCP link or point offset.

### Six singular values, despite seven joints

The compact singular value decomposition is:

$$
\bar J=U\operatorname{diag}(\sigma_1,\ldots,\sigma_6)V_6^T,
\qquad \sigma_1\ge\cdots\ge\sigma_6\ge0,
$$

where $U\in\mathbb R^{6\times6}$, $V_6\in\mathbb R^{7\times6}$, $\sigma_{\max}=\sigma_1$, and $\sigma_{\min}=\sigma_6$. SVD returns six singular values for a $6\times7$ matrix [5].

At full row rank the arm already has a one-dimensional joint null space. Therefore $\bar J^T\bar J\in\mathbb R^{7\times7}$ always has a zero eigenvalue: that structural zero expresses redundancy, **not task singularity**. Task singularity occurs when $\sigma_6=0$, equivalently $\operatorname{rank}(\bar J)<6$.

## 3. Which metrics should be used?

All Jacobian entries below use **the same $\bar J$**. Recommendations describe their role in this project rather than universal rankings.

| Evaluation metric | Mathematical expression | Preferred direction | Recommended role | Main limitation |
| --- | --- | --- | --- | --- |
| Minimum singular value | $\sigma_{\min}(\bar J)$ | Larger | **Primary optimization/evaluation quantity** | Scale dependent; local kinematic measure |
| Condition number | $\kappa_2(\bar J)=\sigma_{\max}/\sigma_{\min}$ | Smaller, toward 1 | **Primary companion diagnostic** | A ratio can hide uniformly weak capability |
| Manipulability | $\mu=\sqrt{\det(\bar J\bar J^T)}=\prod_{i=1}^6\sigma_i$ | Larger | Secondary diagnostic | A product can hide one weak direction |
| Reciprocal singularity penalty | $c_{\mathrm{rec}}=1/(\sigma_{\min}^2+\epsilon)$ | Smaller | Possible soft objective | Derived from $\sigma_{\min}$; finite at zero; $\epsilon>0$ |
| Joint-speed norm | $\lVert\dot q\rVert_2$ | Avoid unexplained growth for the same task rate | Auxiliary execution diagnostic | Depends on direction, timing, null-space motion and controller |

### Minimum singular value: weakest-direction capability

For a **full-row-rank** $\bar J$, the minimum-norm joint rate for a requested scaled TCP velocity is:

$$
\dot q_{\min}=\bar J^\dagger\bar\xi
=\sum_{i=1}^{6}\frac{u_i^T\bar\xi}{\sigma_i}v_i,
\qquad
\lVert\bar J^\dagger\rVert_2=\frac{1}{\sigma_{\min}},
$$

$$
\lVert\dot q_{\min}\rVert_2
\le\frac{\lVert\bar\xi\rVert_2}{\sigma_{\min}}.
$$

$\dagger$ denotes the Moore–Penrose pseudoinverse; $u_i,v_i$ are corresponding singular vectors. Equality occurs for a command along the weakest left-singular direction $u_6$. Small $\sigma_{\min}$ signals large **worst-direction** amplification, not necessarily large joint rates for every command. At exact rank loss, some requested task directions have no solution; this full-row-rank inverse bound no longer applies.

For constant-orientation surfacing at 10 mm/s:

$$
\bar\xi=\begin{bmatrix}0.010\,t\\0_{3\times1}\end{bmatrix},
\qquad t\in\mathbb R^3,\quad\lVert t\rVert_2=1.
$$

Here $t$ is the path tangent in the Jacobian frame; the projections $u_i^T\bar\xi$ determine which weak directions the motion excites.

### Condition number: directional imbalance

![Three two-dimensional velocity ellipses at the same scale comparing absolute capability and condition number](figures/02_metric_comparison.svg)

*Figure 2. Synthetic two-dimensional maps at a common scale. A and C share condition number 5, but C has ten times the worst-direction inverse amplification. B retains A's largest singular value while weakening its smallest. These matrices are illustrative, not reachable FR3 configurations. AI-authored vector figure.*

| Illustrative spectrum endpoints | $\sigma_{\max}$ | $\sigma_{\min}$ | $\kappa_2$ | $1/\sigma_{\min}$ |
| --- | ---: | ---: | ---: | ---: |
| A | 1.0 | 0.20 | 5 | 5 |
| B | 1.0 | 0.02 | 50 | 50 |
| C | 0.10 | 0.02 | 5 | 50 |

$\kappa_2=1$ means isotropy in the chosen metric; it does not certify adequate absolute capability. At rank loss use $\kappa_2=\infty$. Also distinguish:

$$
\kappa_2(\bar J\bar J^T)=\kappa_2(\bar J)^2
$$

for full row rank. The Gram matrix's condition number is the **square** of the Jacobian's. Ellipsoid geometry and these scalar measures are established in [2].

### Manipulability: volume rather than the weakest axis

The image of the unit joint-rate ball $\{\dot q:\lVert\dot q\rVert_2\le1\}$ is a task-velocity ellipsoid with principal semiaxes $\sigma_i$. Its volume is proportional to $\mu$ [2,3]. A larger product does not force its smallest factor to increase. Compute the product of SVD singular values rather than a determinant near singularity, where roundoff can corrupt the determinant.

### Joint velocity: check the commanded motion's consequence

Log individual joint rates and limit utilization as well as the norm:

$$
\rho_{\dot q}=\max_{i=1,\ldots,7}
\frac{|\dot q_i|}{\dot q_{i,\max}}.
$$

$\dot q_{i,\max}>0$ is the selected joint's speed limit; $\rho_{\dot q}>1$ indicates an exceedance. Small rates at rest do not rule out singularity. High rates can result from high requested speed, branch changes or null-space motion. Damping can suppress rates while introducing tracking error; it does not change the configuration's Jacobian rank.

## 4. What the current repository implements

![Source-specific pipeline from planned process states through Jacobian scaling and SVD to score and CSV, with separately marked proposed optimization feedback](figures/03_metric_pipeline.svg)

*Figure 3. Verified data path in `reference_tracker.cpp` and metric helpers. Solid arrows show existing evaluation; dashed candidate-selection feedback is a proposed extension. The current CSV evaluates the planned process trajectory, including when scored after execution. AI-authored vector schematic.*

Implementation inspected at [commit c7dca7f](https://github.com/ytang19-glitch/panda_franka_robot/commit/c7dca7f902be6b6276c7b1766788660fd63bcc92). Relative source links follow the repository's current version.

| Source / setting | Verified behavior |
| --- | --- |
| [Reference Tracker](../../../src/reference_tracker.cpp), `scoreProcess()` | Scores retimed process waypoints using a planning-scene snapshot; excludes the approach |
| `jac.bottomRows(3) *= length` | Applies $L=0.30$ m by default before all reported SVD metrics |
| [Metric helper](../../../src/cost_functions/manipulability_cost.cpp), `jacobianMetrics()` | Uses Eigen SVD; returns minimum/maximum singular value, their product and ratio |
| [Singularity penalties](../../../src/cost_functions/singularity_cost.cpp) | Implements reciprocal and threshold penalties |
| [Default scales](../../../config/cost_weights.yaml) | Sets `characteristic_length: 0.30`, `desired_sigma: 0.10` and `singularity_scale: 0.10` |
| [Surfacing preset](../../../config/applications/surfacing.yaml) | Sets `singularity_cost_weight: 10.0` and `singularity_margin_mode: true` |

### Surfacing uses a threshold penalty

For $N$ scored waypoints, define $\sigma_k=\sigma_{\min}(\bar J(q_k))$. The tracker uses:

$$
C_\sigma=\frac{1}{N}\sum_{k=0}^{N-1}c(\sigma_k),
\qquad
c(\sigma)=
\begin{cases}
\left[\max\left(0,1-\sigma/\sigma_{\mathrm{des}}\right)\right]^2,
&\texttt{singularity\_margin\_mode=true},\\
\displaystyle\frac{\sigma_0^2}{\sigma^2+10^{-6}},
&\texttt{singularity\_margin\_mode=false}.
\end{cases}
$$

`desired_sigma` sets $\sigma_{\mathrm{des}}=0.10$ by default; `singularity_scale` sets $\sigma_0=0.10$. Both share the scaled singular values' units; $10^{-6}$ has the corresponding squared units. The standalone helper `singularityCost(J, epsilon)` returns $1/(\sigma_{\min}^2+\epsilon)$ without the tracker's $\sigma_0^2$ normalization. The total score multiplies $C_\sigma$ by `singularity_cost_weight`.

The threshold penalty is zero above $\sigma_{\mathrm{des}}$ and provides no further improvement incentive there. The regularized reciprocal penalty is finite at zero. Neither is a hard constraint. These defaults are experimental settings, not validated process acceptance limits.

**The inspected `scoreProcess()` is explicitly `SCORING ONLY`.** It does not feed results back to IK, candidate selection or trajectory optimization. Changing only its weight for an identical joint path changes the weighted score, not the geometric metrics. Independently rerunning IK can produce different paths: reuse saved joint waypoints for a weight-only diagnostic comparison.

| Existing CSV column | Exact sampled-path meaning | Preferred direction |
| --- | --- | --- |
| `min_sigma` | $\min_k\sigma_{\min}(\bar J(q_k))$ | Larger |
| `max_condition` | $\max_k\kappa_2(\bar J(q_k))$ | Smaller |
| `min_manipulability` | $\min_k\prod_i\sigma_i(\bar J(q_k))$ | Larger; inspect `min_sigma` too |
| `singularity` | Unweighted mean $C_\sigma$ in the selected penalty mode | Smaller with mode/scales fixed |

The cost CSV contains a **path-summary row**, not a per-waypoint trace. It does not export $J$, all singular values, percentiles, joint-speed norm or measured speed error. The helper returns infinity only when its computed minimum singular value is exactly zero; floating-point rank loss may appear as a huge finite ratio. A separately declared numerical-rank tolerance is an arithmetic policy, not a process threshold.

## 5. Evaluate and improve an entire trajectory

![Synthetic path profiles with lower average singularity penalty but unchanged worst singular value and worst condition number](figures/04_path_bottleneck.svg)

*Figure 4. Constructed six-dimensional spectra with fixed endpoint bottlenecks, $\sigma_{\max}=1$ and $\sigma_{\mathrm{des}}=0.10$. Path B reduces mean threshold penalty, while both paths retain minimum singular value 0.05 and maximum condition number 20. Curves are synthetic, not Gazebo measurements. AI-authored, reproducible plot.*

For a fair A/B experiment, retain the same TCP reference, orientation requirement, tool, scene, evaluation region, Jacobian scaling and process-speed target. Match spatial sampling or resample onto common path progress. Switching from `baseline` to `surfacing` changes multiple weights and the singularity penalty mode; it does not isolate a single weight's effect. Report:

- **Worst case:** existing `min_sigma` and `max_condition`, plus each bottleneck's location if a per-waypoint trace is added.
- **Distribution:** proposed 5th-percentile $\sigma_{\min}$ and 95th-percentile condition number, stating sampling and weighting.
- **Process performance:** measured TCP path/orientation errors, actual 10 mm/s speed error, individual joint-rate utilization, joint-limit margin and clearance.

Geometry metrics depend on $q$, not timestamps alone. Slowing down can reduce joint rates without improving these metrics at the same configurations. Pure retiming that preserves all $q_k$ preserves them; retiming that resamples or changes the path can change reported extrema. Label planned and measured evaluations separately.

An optional below-target spatial fraction is:

$$
f_{\mathrm{low}}=\frac{\sum_k\Delta s_k\,\mathbf1(\sigma_k<\sigma_{\mathrm{crit}})}
{\sum_k\Delta s_k},
$$

where $\Delta s_k$ is the path-length weight of the represented interval and $\sigma_{\mathrm{crit}}$ is a declared threshold with the same scaling. Use $\Delta t_k$ instead for **time** exposure. A waypoint count is not a time fraction under irregular sampling. This statistic needs an additional trace; it is not in the current summary CSV.

### Proposed improvement: rank feasible paths by their weakest point

For multiple continuous IK paths, a direct candidate-selection objective is:

$$
c^*=\underset{c\in\mathcal F}{\operatorname{arg\,max}}\;
\min_k\sigma_{\min}\bigl(\bar J(q_k^{(c)})\bigr).
$$

$c$ labels a candidate; $\mathcal F$ contains candidates satisfying the same TCP position/orientation tolerances, joint bounds and margins, collision clearance, continuity and validated timing requirements, including the 10 mm/s working passes. This is a **proposed singularity-based ranking**, not the inspected tracker's behavior. A selector maximizing joint-limit margin does not automatically maximize singularity margin.

Evaluate each full connected path rather than choosing waypoints independently. Recheck retimed/resampled paths. A fixed starting configuration bounds the best process minimum by its own $\sigma_{\min}$; another first-pose IK solution requires a feasible approach. Finite candidate search provides no global optimum guarantee.

### Preview the existing metrics

With Gazebo, MoveIt and the Cartesian reference publisher already running in the same ROS domain:

```bash
source /opt/ros/jazzy/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10  # Match the running simulation terminals.
cd ~/panda_franka_robot

ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo \
  application:=surfacing \
  execute:=false \
  cost_csv_path:="$PWD/singularity_preview.csv"
```

Use a fresh filename because the scorer opens its CSV for replacement. This preview collects existing metrics; it does not establish 10 mm/s tracking. At the inspected snapshot, [this launch](../../../launch/reference_tracking.launch.py) does not declare or forward `timing_mode`. Check the timing workflow in the version actually running before making speed claims.

## 6. Reproduce the metrics and illustrations

The standalone [NumPy example](examples/jacobian_metrics.py) computes the scaled metrics, both penalties and a separately labeled numerical-rank estimate. It does not connect to ROS or command a robot.

```bash
cd 'src/panda_moveit/docs/Relevant theory/Singularity'
python3 examples/jacobian_metrics.py
python3 examples/generate_figures.py

# Optional: provide an UNSCALED, headerless 6-by-7 MoveIt TCP Jacobian.
# The tracker does not currently export this file.
python3 examples/jacobian_metrics.py --csv raw_tcp_jacobian.csv --length 0.30
```

The default example uses explicitly synthetic spectra, including rank loss. Requirements: NumPy; Matplotlib is additionally needed for figures. The [figure source](examples/generate_figures.py) writes the SVGs beside this README; add `--preview-dir /tmp/singularity-previews` for local PNG previews.

## 7. Applications and limits

Use these metrics for redundant-arm IK selection, surfacing path placement, inspection-pose comparison and identifying difficult motion directions. They describe local velocity kinematics, not torque feasibility, stiffness, controller stability, contact quality or global reachability. Joint-limit margin and singularity margin are separate properties. A translational-only $3\times7$ Jacobian can be full rank while the full-pose task is poorly conditioned; fixed orientation still imposes rotational constraints.

No universal condition-number cutoff applies across scales, tools and tasks. Establish limits using required motion, individual joint bounds, tracking tolerances and measured outcomes. A sampled minimum does not certify behavior between samples; inspect dense samples and transitions during validation.

## References

1. Lynch, K. M. and Park, F. C., *Modern Robotics*, [Chapter 5.3: Singularities](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-3-singularities/). Rank loss, rectangular Jacobians and redundancy.
2. Lynch and Park, [Chapter 5.4: Manipulability](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-4-manipulability/). Velocity ellipsoids and scalar measures; distinguish condition numbers of $J$ and $JJ^T$.
3. Yoshikawa, T. (1985), [Manipulability of Robotic Mechanisms](https://doi.org/10.1177/027836498500400201), *The International Journal of Robotics Research*, 4(2), 3–9. Original kinematic manipulability measure.
4. MoveIt 2, [RobotState API](https://moveit.picknik.ai/main/api/html/classmoveit_1_1core_1_1RobotState.html) and [Jacobian implementation](https://moveit.picknik.ai/main/api/html/moveit__core_2robot__state_2src_2robot__state_8cpp_source.html). Reference point, group frame and row convention.
5. NumPy, [`numpy.linalg.svd`](https://numpy.org/doc/stable/reference/generated/numpy.linalg.svd.html). Rectangular SVD dimensions and descending singular-value order.
6. GitHub, [Writing mathematical expressions](https://docs.github.com/en/get-started/writing-on-github/working-with-advanced-formatting/writing-mathematical-expressions). Editable mathematics in Markdown.

