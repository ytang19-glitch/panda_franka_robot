# Surfacing Costs and Evaluation Metrics

Use this guide to answer two questions: **How is a trajectory scored? What do the reported numbers tell us about reliable TCP motion?**

The current [tracker](../../src/reference_tracker.cpp) evaluates the **planned process trajectory after timing**. Its cost CSV contains planned scores and diagnostics, even when saved after Gazebo execution. Weights change the score; an optimizer would have to use these costs to improve the trajectory.

## 1. Implemented cost functions

For $N\geq2$ joint waypoints, use $k=0,\ldots,N-1$, $[x]_+=\max(0,x)$ and $\langle f_k\rangle=\frac{1}{N}\sum_k f_k$.

$$
\boxed{
C_{\mathrm{total}}
=w_qC_q+w_\sigma C_\sigma+w_cC_c+w_sC_s
+w_\ell C_\ell+w_oC_o+w_wC_w
}
$$

The following are the normalized formulas used by the **surfacing preset**:

| Cost | Formula | What a smaller value means | Weight |
| --- | --- | --- | ---: |
| Orientation $C_o$ | $\left\langle(\theta_k/\theta_0)^2\right\rangle$ | Less departure from the required tool orientation | 10 |
| Singularity $C_\sigma$ | $\left\langle[1-\sigma_k/\sigma_{\mathrm{des}}]_+^2\right\rangle$ | Less shortfall below the desired singular-value margin | 10 |
| Clearance $C_c$ | $\left\langle[1-d_k/d_{\mathrm{safe}}]_+^2\right\rangle$ | Less shortfall below the desired obstacle clearance | 10 |
| Smoothness $C_s$ | $\frac{\sum_{k=1}^{N-2}\lVert\mathbf q_{k+1}-2\mathbf q_k+\mathbf q_{k-1}\rVert_2^2}{\max(1,N-2)\delta_q^2}$ | More uniform changes between joint waypoints | 3 |
| Joint movement $C_q$ | $\frac{\sum_{k=1}^{N-1}\sum_i a_i(q_{k,i}-q_{k-1,i})^2}{(N-1)\delta_q^2}$ | Smaller weighted joint increments | 5 |
| Joint-limit margin $C_\ell$ | $\left\langle\frac{1}{B}\sum_{i\in\mathcal B}[1-m_{k,i}/m_0]_+^2\right\rangle$ | Less approach to joint limits | 5 |

**Definitions and current scales:**

- $\theta_k=2\arccos(\operatorname{clip}(\lvert r_k^\mathsf T r_{\mathrm{ref}}\rvert,0,1))$: angular error between normalized TCP/reference quaternions in the same frame. $\theta_0\approx5^\circ$.
- $\sigma_k=\sigma_{\min}(\bar J(\mathbf q_k))$: defined below; $\sigma_{\mathrm{des}}=0.10$.
- $d_k$: planning-scene clearance in metres; $d_{\mathrm{safe}}=0.10$ m.
- $\delta_q=0.10$ rad; per-joint weights $a_i=[1,1,10,10,1,1,1]$.
- $m_{k,i}=\min(q_{k,i}-q_{i,\min},q_{i,\max}-q_{k,i})$: distance to the nearer joint limit. $m_0=0.20$ rad; $\mathcal B$ contains $B$ bounded joints. The tracker uses zero for this cost if $B=0$.
- The optional robot-specific wrist policy $C_w$ has weight **0 for Panda/FR3**; it is skipped. A generic J5-near-zero rule is not used for their singularity evaluation.

For example, a constant orientation error of $2.5^\circ$ gives $C_o\approx0.25$ and a weighted contribution $10C_o\approx2.5$. The $5^\circ$ scale is a normalization setting, not an approved process tolerance.

**Implementation limits:** orientation scoring currently requires constant nominal orientation; it is skipped when its weight is zero. Smoothness is geometric: it contains no timestamps and does not measure acceleration, jerk or TCP speed variation. These seven scores stay unchanged if only timestamps change and the joint waypoints remain identical.

Configuration: [default scales](../../config/cost_weights.yaml) and [surfacing weights](../../config/applications/surfacing.yaml). Surfacing uses `singularity_margin_mode: true`; the alternative mode uses $\left\langle\sigma_0^2/(\sigma_k^2+10^{-6})\right\rangle$ with `singularity_scale` $\sigma_0=0.10$.

## 2. Why use condition number, minimum singular value and manipulability?

The Jacobian relates joint rates to TCP motion. The tracker scales angular motion with $L=0.30$ m:

$$
\bar J=
\begin{bmatrix}J_v\\LJ_\omega\end{bmatrix},
\qquad
\begin{bmatrix}\mathbf v_{\mathrm{TCP}}\\L\boldsymbol\omega_{\mathrm{TCP}}\end{bmatrix}
=\bar J\dot{\mathbf q}.
$$

Its singular values describe motion capability along different task-space directions.

### Condition number: directional imbalance

$$
\boxed{\kappa(\bar J)=\frac{\sigma_{\max}}{\sigma_{\min}}}
$$

- $\kappa=1$: equal motion capability across task directions in the chosen scaling.
- Larger $\kappa$: more uneven capability; some TCP directions are much harder to produce than others.
- At rank loss, $\sigma_{\min}=0$ and the code reports $\kappa=\infty$.

The CSV's **`max_condition`** records the worst value along the sampled process path. This helps identify configurations where a change in commanded motion direction could require substantially different joint rates.

### Minimum singular value: weakest-direction capability

For a full-row-rank Jacobian:

$$
\boxed{\lVert\bar J^\dagger\rVert_2=\frac{1}{\sigma_{\min}}}
$$

Here $\bar J^\dagger$ is the pseudoinverse. A smaller $\sigma_{\min}$ means larger worst-direction joint-speed amplification for a given scaled TCP motion. This can make a prescribed process speed difficult to maintain within joint limits.

The CSV's **`min_sigma`** records the smallest value along the path. Use it together with condition number: condition number is a ratio and alone does not reveal the absolute amplification.

**Illustrative values for one waypoint, using the same Jacobian scaling:**

| Case | $\sigma_{\max}$ | $\sigma_{\min}$ | Condition number $\kappa$ | Worst-direction amplification $1/\sigma_{\min}$ |
| --- | ---: | ---: | ---: | ---: |
| A | 1.0 | 0.20 | 5 | 5 |
| B | 1.0 | 0.02 | 50 | 50 |
| C | 0.10 | 0.02 | 5 | 50 |

B has ten times A's worst-direction amplification. A and C have the same condition number but different absolute amplification. These are hypothetical singular values, not measured FR3 results.

### Manipulability: overall motion capability

$$
\boxed{\mu(\bar J)=\prod_{j=1}^{6}\sigma_j
=\sqrt{\det(\bar J\bar J^\mathsf T)}}
$$

Manipulability measures the volume scale of the local task-velocity ellipsoid for a unit Euclidean joint-rate ball. It becomes zero at task rank loss. The CSV's **`min_manipulability`** records the smallest value along the path.

A larger product can coexist with one weak direction, so interpret it alongside $\sigma_{\min}$ and $\kappa$.

**Keep the same robot, TCP, units and characteristic length when comparing these metrics. There is no universal acceptable condition-number cutoff.** The preset's $\sigma_{\mathrm{des}}=0.10$ is an experimental scoring setting. Only the singularity penalty enters the total score; condition number and manipulability are additional diagnostics.

## 3. What each existing diagnostic contributes

All entries below are calculated from sampled **planned** states.

| CSV metric | Why it matters for surfacing | How to interpret it |
| --- | --- | --- |
| `max_condition` | Reveals the worst directional imbalance | Lower toward 1 indicates more uniform capability; inspect alongside `min_sigma` |
| `min_sigma` | Reveals the weakest motion capability encountered | Higher means less worst-direction amplification, with fixed scaling |
| `min_manipulability` | Summarizes overall kinematic capability | Near zero indicates loss of task capability; inspect the weakest direction too |
| `max_orientation_error_rad` | Checks whether the tool maintains its required full orientation | Lower is better; multiply by $180/\pi$ for degrees. Available when orientation scoring is enabled |
| `min_joint_margin_rad` | Shows proximity to a joint-position limit | Zero means at a limit; negative means outside it; a positive margin leaves room to move |
| `min_world_clearance_m` | Shows closest reported separation from world geometry, such as clamps | Compare with the required clearance in metres |
| `invalid_samples` | Counts scored states with collision or joint-bound violations | Must be zero for the current sampled validity check to pass |

The tracker rejects a trajectory with invalid scored samples. Zero invalid samples does not establish continuous collision clearance between samples.

## 4. How to verify the 10 mm/s process target

The cost CSV above does not report measured speed accuracy. Evaluate feedback separately over the same predefined working passes. For $M$ uniformly time-sampled measurements:

$$
v_k^{\mathrm{meas}}
=\lVert J_v(\mathbf q_k^{\mathrm{meas}})
\dot{\mathbf q}_k^{\mathrm{meas}}\rVert_2,
\qquad v_{\mathrm{ref}}=0.010\ \mathrm{m/s}.
$$

| Measured metric | Formula | Practical value |
| --- | --- | --- |
| Speed RMSE | $\sqrt{\frac{1}{M}\sum_k(v_k^{\mathrm{meas}}-v_{\mathrm{ref}})^2}$ | Overall deviation from the target; lower is better |
| Speed standard deviation | $\sqrt{\frac{1}{M}\sum_k(v_k^{\mathrm{meas}}-\bar v)^2}$ | Fluctuation around the mean; check RMSE too, since a stable speed can still be wrong |
| Time within tolerance | $\frac{100}{M}\sum_k\mathbf1(\lvert v_k^{\mathrm{meas}}-v_{\mathrm{ref}}\rvert\leq\delta_v)$ | Percentage of working time meeting a selected speed band; higher is better |

Use the unscaled translational Jacobian $J_v$ for speed. Choose $\delta_v$ from the process requirement; a trial band such as $\pm0.5$ mm/s is not an industrial specification. Irregular sampling requires time weighting. Report entry/exit ramps and raster transitions separately from steady processing where appropriate.

A speed cost $C_v=\frac{1}{M}\sum_k((v_k-v_{\mathrm{ref}})/v_{\mathrm{ref}})^2$ could support future optimization, but it is **not currently implemented in the seven-term score**.

For a fair TOTG-versus-TCP-retiming comparison, use the same reference, scene, scoring weights/scales and evaluation region. The current cost scorer averages all process waypoints, including transitions, and excludes the approach; it has no working-pass mask. Match sampling when comparing geometric costs, especially if retiming resamples the path. Compare planned metrics and measured metrics separately.

Implementation: [tracker and CSV output](../../src/reference_tracker.cpp) · [Jacobian metrics](../../src/cost_functions/manipulability_cost.cpp) · [cost-function examples](../../src/cost_functions/README.md) · [timing experiment](../Experiment/Trajectory%20Time%20Parameterization_two%20method.md).
