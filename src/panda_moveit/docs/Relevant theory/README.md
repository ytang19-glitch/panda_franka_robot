# Cost Functions for Robotic Surfacing

This guide explains the cost formulas used to score the planned Panda/FR3 process trajectory. It connects each formula to the C++ implementation and the surfacing configuration.

**Current behavior:** the tracker generates and times a trajectory, then evaluates it in `scoreProcess()`. Changing scoring weights changes the reported score; this function does not search for a better trajectory or modify MoveIt's planning objective. The cost CSV contains planned trajectory scores, including when it is written after simulated execution.

## 1. Three parts of the experiment

| Part | Purpose | Main expression |
| --- | --- | --- |
| Time parameterization | Assign arrival times along a path | Nominal distance-based rule: $\Delta t_k \approx \|\mathbf p_{k+1}-\mathbf p_k\|/v_{\mathrm{ref}}$ |
| Cost evaluation | Score the planned path's motion, orientation, singularity margin and clearance | $C_{\mathrm{total}}=\sum_i w_i C_i$ |
| Execution evaluation | Measure whether the executed TCP motion satisfies the process target | $\mathrm{RMSE}_v=\sqrt{\frac{1}{M}\sum_{k\in\mathcal W}(v_k^{\mathrm{meas}}-v_{\mathrm{ref}})^2}$ |

The distance rule sets segment-average speed. A complete retimer must also handle derivatives, motion limits and start/stop ramps. See [TOTG and TCP speed retiming](../Experiment/Trajectory%20Time%20Parameterization_two%20method.md).

The current seven-term score does not contain a TCP speed-tracking term. Its geometric smoothness term also does not measure TCP speed fluctuations.

## 2. Notation and normalization

Use $N\geq2$ planned joint waypoints, indexed $k=0,\ldots,N-1$.

| Symbol | Meaning | Unit or convention |
| --- | --- | --- |
| $\mathbf q_k$ | Planned joint configuration | rad for Panda/FR3 |
| $\mathbf p_k$ | Planned TCP position from forward kinematics | m |
| $r_k,\ r_{\mathrm{ref}}$ | Normalized TCP and reference orientation quaternions | Same coordinate frame |
| $J_v,\ J_\omega$ | Translational and angular rows of the TCP Jacobian | Consistent robot/frame convention |
| $L$ | Characteristic length for Jacobian scaling | m |
| $\sigma_k$ | Smallest singular value of the scaled Jacobian | Same units/convention as its configured scale |
| $d_k$ | Clearance returned by the planning scene | m |
| $[x]_+$ | Positive part: $\max(0,x)$ | Same as $x$ |

Most low-level functions return an unnormalized penalty. The tracker adds normalization and averaging before combining the terms. The formulas below describe that **normalized tracker score** unless marked as a raw helper formula.

All scalar weights must be finite and nonnegative. With consistent units, the normalized terms are dimensionless. A normalization scale sets the size of a deviation considered significant; it is not automatically an acceptance tolerance.

## 3. Combined score and actual weights

The four-term overview is:

$$
C_{\mathrm{four}}
=w_o C_o+w_s C_s+w_\sigma C_\sigma+w_c C_c.
$$

Here $C_o,C_s,C_\sigma,C_c$ mean orientation, geometric smoothness, singularity and clearance costs, respectively.

The implemented score has **seven terms**:

$$
\boxed{
C_{\mathrm{total}}
=w_q C_q+w_\sigma C_\sigma+w_c C_c+w_s C_s
+w_\ell C_\ell+w_o C_o+w_w C_w
}
$$

This order matches `CostTerms` and `combinedCost()`.

| Term | Parameter | Surfacing weight | Cost CSV column |
| --- | --- | ---: | --- |
| Joint movement $C_q$ | `joint_cost_weight` | 5.0 | `joint` |
| Singularity $C_\sigma$ | `singularity_cost_weight` | 10.0 | `singularity` |
| Clearance $C_c$ | `collision_cost_weight` | 10.0 | `clearance` |
| Geometric smoothness $C_s$ | `smoothness_cost_weight` | 3.0 | `smoothness` |
| Joint-limit margin $C_\ell$ | `joint_limit_cost_weight` | 5.0 | `joint_margin` |
| Orientation $C_o$ | `orientation_cost_weight` | 10.0 | `orientation` |
| Optional wrist policy $C_w$ | `wrist_cost_weight` | 0.0 | `wrist` |

These are experimental scoring weights. The launch file loads [cost_weights.yaml](../../config/cost_weights.yaml), then [applications/surfacing.yaml](../../config/applications/surfacing.yaml), which overrides the scalar weights and selects singularity-margin mode.

Source: [application_cost.hpp](../../include/panda_moveit/application_cost.hpp) and [application_cost.cpp](../../src/cost_functions/application_cost.cpp).

## 4. The four main cost formulas

### 4.1 Orientation cost: preserve the tool's required orientation

The shortest angular distance between two normalized quaternions is:

$$
\theta_k
=2\arccos\!\left(
\operatorname{clip}\left(|r_k^\mathsf T r_{\mathrm{ref}}|,0,1\right)
\right).
$$

The absolute value makes the error identical for $r$ and $-r$, which represent the same orientation. The error satisfies $0\leq\theta_k\leq\pi$ and is measured in radians.

The raw helper returns $\theta_k^2$. The tracker divides by the squared orientation scale and averages:

$$
\boxed{
C_o=\frac{1}{N}\sum_{k=0}^{N-1}
\left(\frac{\theta_k}{\theta_0}\right)^2
}
$$

- $\theta_0$ is `orientation_scale`, approximately $5^\circ=0.0872664626$ rad by default.
- A constant $2.5^\circ$ error gives $C_o\approx0.25$; a constant $5^\circ$ error gives $C_o\approx1$.
- With $w_o=10$, those errors contribute approximately 2.5 and 10 to the total score.

The tracker obtains each planned orientation from forward kinematics. It uses the first prepared waypoint's orientation as the reference and transforms that reference into the model frame. When `keep_current_orientation` is enabled, waypoint preparation uses the captured current TCP orientation.

Scoring currently requires a constant nominal orientation across the reference waypoints. It evaluates full orientation error, rather than only the tool-axis tilt. Varying-orientation paths need explicit correspondence between each trajectory sample and its intended orientation. When the orientation weight is zero, this implementation skips orientation evaluation.

Source: [orientation_cost.cpp](../../src/cost_functions/orientation_cost.cpp) and [reference_tracker.cpp](../../src/reference_tracker.cpp).

### 4.2 Smoothness cost: reduce abrupt changes between joint waypoints

Define the second joint difference:

$$
\Delta^2\mathbf q_k
=\mathbf q_{k+1}-2\mathbf q_k+\mathbf q_{k-1}.
$$

The raw helper sums its squared norm. The normalized tracker score is:

$$
\boxed{
C_s=
\frac{
\displaystyle\sum_{k=1}^{N-2}
\|\Delta^2\mathbf q_k\|_2^2
}{
\max(1,N-2)\,\delta_q^2
}
}
$$

Here $\delta_q$ is `joint_step_scale`, default $0.10$ rad. For fewer than three waypoints, the numerator is zero.

For one moving joint, with all other joints fixed:

| Joint path (rad) | Second differences (rad) | Raw cost | Normalized cost at $\delta_q=0.10$ rad |
| --- | --- | ---: | ---: |
| $[0,\ 0.1,\ 0.5,\ 0.6]$ | $[0.3,\ -0.3]$ | 0.18 | 9 |
| $[0,\ 0.2,\ 0.4,\ 0.6]$ | $[0,\ 0]$ | 0 | 0 |

This is **geometric joint-path smoothness**: the formula contains no timestamps. Under uniform time spacing $h$, $\Delta^2\mathbf q_k/h^2$ approximates joint acceleration, but the implemented score does not perform that division. It does not enforce acceleration, jerk or constant TCP speed.

Two trajectories with identical joint waypoints and different timestamps have the same value of this score.

Source: [smoothness_cost.cpp](../../src/cost_functions/smoothness_cost.cpp).

### 4.3 Singularity cost: penalize insufficient kinematic margin

The tracker scales the angular Jacobian rows using the characteristic length:

$$
\bar J(\mathbf q_k)=
\begin{bmatrix}
J_v(\mathbf q_k)\\
LJ_\omega(\mathbf q_k)
\end{bmatrix},
\qquad
\sigma_k=\sigma_{\min}\!\left(\bar J(\mathbf q_k)\right).
$$

The default `characteristic_length` is $L=0.30$ m. This scaling makes the translational and angular contributions numerically comparable. Keep the TCP, Jacobian convention, units and $L$ fixed when comparing scores.

**Surfacing mode:** `singularity_margin_mode: true` uses a normalized squared shortfall:

$$
\boxed{
C_\sigma=
\frac{1}{N}\sum_{k=0}^{N-1}
\left[1-\frac{\sigma_k}{\sigma_{\mathrm{des}}}\right]_+^2
}
$$

Here $\sigma_{\mathrm{des}}$ is `desired_sigma`, default 0.10 in the scaled Jacobian's convention.

| $\sigma_k$ | Per-waypoint penalty | Meaning |
| ---: | ---: | --- |
| 0.15 | 0 | Above the desired margin |
| 0.10 | 0 | At the desired margin |
| 0.05 | 0.25 | Half the desired margin |
| 0 | 1 | Rank-deficient task Jacobian |

A zero penalty means the chosen threshold is satisfied at that waypoint; it does not mean all robot constraints are satisfied.

**Alternative mode:** when `singularity_margin_mode: false`, the tracker uses:

$$
C_\sigma^{\mathrm{inverse}}
=\frac{1}{N}\sum_{k=0}^{N-1}
\frac{\sigma_0^2}{\sigma_k^2+\epsilon},
\qquad
\sigma_0=\text{singularity_scale},\quad \epsilon=10^{-6}.
$$

The raw `singularityCost()` helper returns $1/(\sigma_{\min}^2+\epsilon)$; the tracker implements the scaled expression above directly. The stabilizer must be interpreted in the same squared units as $\sigma_k$. These two modes are different scoring definitions and should not be mixed in a comparison.

The code also reports manipulability $\prod_j\sigma_j$ and condition number $\sigma_{\max}/\sigma_{\min}$ as diagnostics. They are not additional terms in the weighted total. These metrics use the scaled Jacobian, so its manipulability is $\sqrt{\det(\bar J\bar J^\mathsf T)}$ for the full six-dimensional task, rather than the determinant itself.

Source: [singularity_cost.cpp](../../src/cost_functions/singularity_cost.cpp) and [manipulability_cost.cpp](../../src/cost_functions/manipulability_cost.cpp).

### 4.4 Clearance cost: penalize insufficient obstacle separation

The raw helper returns $[d_{\mathrm{safe}}-d_k]_+^2$. The tracker normalizes and averages it:

$$
\boxed{
C_c=\frac{1}{N}\sum_{k=0}^{N-1}
\left(
\frac{[d_{\mathrm{safe}}-d_k]_+}{d_{\mathrm{safe}}}
\right)^2
}
$$

Here $d_{\mathrm{safe}}$ is `desired_clearance`, default $0.10$ m.

| Clearance $d_k$ | Per-waypoint penalty at $d_{\mathrm{safe}}=0.10$ m |
| ---: | ---: |
| 0.15 m | 0 |
| 0.10 m | 0 |
| 0.05 m | 0.25 |
| 0 m | 1 |

The score becomes positive before contact when clearance falls below the desired margin.

The tracker obtains planning-scene clearance through `measureClearance()`, which calls `distanceToCollision()`; the CSV labels this world clearance. The scalar penalty does not itself calculate geometry or classify collisions. The code separately calls `isStateColliding()` and checks joint bounds, counts invalid samples and rejects trajectories with invalid scored samples. Do not interpret a zero soft penalty as continuous collision validation or assume the distance backend supplies signed penetration depth.

Source: [collision_cost.cpp](../../src/cost_functions/collision_cost.cpp) and [collision_distance.cpp](../../src/planning_scene/collision_distance.cpp).

## 5. The three additional implemented terms

### 5.1 Joint movement

In this tracker, the reference for each joint-cost call is the **previous waypoint**, rather than a fixed home configuration:

$$
\boxed{
C_q=
\frac{1}{(N-1)\delta_q^2}
\sum_{k=1}^{N-1}
\sum_{i=1}^{n_q}
a_i(q_{k,i}-q_{k-1,i})^2
}
$$

The inner weights $a_i$ are `joint_weights`, default $[1,1,10,10,1,1,1]$. They weight individual joints. The outer weight $w_q$ weights this whole term in the total score. These are two different levels of weighting.

Source: [joint_cost.cpp](../../src/cost_functions/joint_cost.cpp).

### 5.2 Joint-limit margin

For each position-bounded joint, define the distance to its nearer limit:

$$
m_{k,i}=\min(q_{k,i}-q_{i,\min},\ q_{i,\max}-q_{k,i}).
$$

With $B$ bounded joints and desired margin $m_0$:

$$
\boxed{
C_\ell=
\frac{1}{NB}
\sum_{k=0}^{N-1}\sum_{i\in\mathcal B}
\left[1-\frac{m_{k,i}}{m_0}\right]_+^2
}
$$

Here $m_0$ is `desired_joint_margin`, default $0.20$ rad. The tracker uses zero for this term if there are no bounded joints. A margin at or above $m_0$ contributes zero; a joint exactly at its limit contributes one before joint/sample averaging. Bounds validity is checked separately.

Source: [joint_limit_cost.cpp](../../src/cost_functions/joint_limit_cost.cpp).

### 5.3 Optional wrist-angle policy

For a verified robot-specific wrist joint:

$$
b_k=
\begin{cases}
q_{\mathrm{wrist},k}, & \text{positive-branch policy},\\
|q_{\mathrm{wrist},k}|, & \text{absolute-angle policy},
\end{cases}
\qquad
C_w=\frac{1}{N}\sum_{k=0}^{N-1}
\left[1-\frac{b_k}{b_0}\right]_+^2.
$$

The parameter $b_0$ is `wrist_desired_angle`, default approximately $20^\circ$. This is a local near-zero angle policy for a verified spherical-wrist robot; it does not detect all wrist singularities.

**Panda/FR3 surfacing disables this term:** `wrist_cost_weight: 0.0`. The tracker rejects enabling this policy for models identified as Panda/FR3. Use the full Jacobian metric for their singularity evaluation. With zero wrist weight, the implementation skips this evaluation and reports zero.

Source: [wrist_singularity_cost.cpp](../../src/cost_functions/wrist_singularity_cost.cpp).

## 6. Worked example for the four-term overview

Assume every scored waypoint has a $2.5^\circ$ orientation error, $\sigma_k=0.05$, and clearance $d_k=0.05$ m. Assume zero second joint differences. Use the default scales and surfacing weights.

| Term | Normalized value | Outer weight | Weighted contribution |
| --- | ---: | ---: | ---: |
| Orientation $C_o$ | approximately 0.25 | 10 | approximately 2.5 |
| Smoothness $C_s$ | 0 | 3 | 0 |
| Singularity margin $C_\sigma$ | 0.25 | 10 | 2.5 |
| Clearance $C_c$ | 0.25 | 10 | 2.5 |

$$
C_{\mathrm{four}}\approx7.5.
$$

This is arithmetic with hypothetical inputs, not a verified robot trajectory or an experimental result. The full implemented score also includes joint movement and joint-limit margin; the wrist term is disabled for FR3.

## 7. Read the experiment results correctly

The cost CSV stores normalized terms before their outer weights, plus `total` after weighting. It also stores:

| Diagnostic | CSV column |
| --- | --- |
| Minimum reported world clearance | `min_world_clearance_m` |
| Count of invalid scored samples | `invalid_samples` |
| Minimum scaled Jacobian singular value | `min_sigma` |
| Minimum scaled manipulability | `min_manipulability` |
| Maximum scaled condition number | `max_condition` |
| Minimum joint-limit margin | `min_joint_margin_rad` |
| Maximum nominal orientation error, when evaluated | `max_orientation_error_rad` |

The current scorer evaluates the **retimed process segment**, excluding the approach. It averages all its waypoint samples, including any raster transitions in that segment. It does not apply a working-pass-only mask or time weighting.

For a fair TOTG-versus-TCP-retiming comparison, use the same reference path, scene, orientation reference, scales, weights, singularity mode and evaluation region. Match the scoring sample convention: waypoint-based averages and second differences can change when a retimer resamples the path. Record any path changes and evaluate physical tracking metrics on a shared sampling basis.

Do not compare the total scores of `baseline` and `surfacing` as if they used the same objective when their weights or singularity modes differ. Re-score both trajectories with one fixed evaluation configuration.

For a fixed sequence of joint waypoints, changing only timestamps leaves these seven scores unchanged. Consequently, a lower geometric cost does not establish better TCP speed tracking.

## 8. TCP speed cost: a possible extension

A direct speed-tracking cost would use the physical translational Jacobian at the configured TCP:

$$
v_k=\|J_v(\mathbf q_k)\dot{\mathbf q}_k\|_2,
\qquad
\boxed{
C_v=\frac{1}{M}\sum_{k\in\mathcal W}
\left(\frac{v_k-v_{\mathrm{ref}}}{v_{\mathrm{ref}}}\right)^2
}
$$

Here $\mathcal W$ contains $M>0$ samples from predefined working passes, $v_{\mathrm{ref}}>0$, and $v_{\mathrm{ref}}=0.010$ m/s for the 10 mm/s experiment. Use the unscaled translational rows $J_v$, not the six-row scaled Jacobian used for singularity scoring.

For planned evaluation, use planned joint positions and velocities. For measured evaluation, use measured joint states. Uniform time sampling gives the expression above; irregular timestamps require appropriate time weighting. Evaluate entry/exit ramps and raster transitions separately from steady processing when that matches the process specification.

This speed term is **not currently part of `CostTerms` or the tracker score**. Adding it to documentation or YAML does not implement it.

To make a cost actively improve motion, an optimizer must change decision variables, for example:

$$
(Q^*,\Delta t^*)=
\arg\min_{Q,\Delta t}
\left(C_{\mathrm{total}}(Q)+w_v C_v(Q,\Delta t)\right),
$$

subject to required TCP geometry, joint and motion limits, collision constraints and feasible boundary conditions. With fixed $Q$, changing durations can affect speed and dynamics; changing geometric orientation, clearance or singularity margin requires changing the joint path as well.

## 9. Implementation map

| Responsibility | File |
| --- | --- |
| Averaging, normalization, reference frames and CSV output | [reference_tracker.cpp](../../src/reference_tracker.cpp) |
| Cost declarations | [cost_functions.hpp](../../include/panda_moveit/cost_functions.hpp) |
| Seven-term order | [application_cost.hpp](../../include/panda_moveit/application_cost.hpp) |
| Weighted sum and input validation | [application_cost.cpp](../../src/cost_functions/application_cost.cpp) |
| Default scales and joint weights | [cost_weights.yaml](../../config/cost_weights.yaml) |
| Surfacing scalar weights and singularity mode | [surfacing.yaml](../../config/applications/surfacing.yaml) |
| Configuration loading order | [reference_tracking.launch.py](../../launch/reference_tracking.launch.py) |
| Other cost-function examples | [Cost-function module guide](../../src/cost_functions/README.md) |
