# Comparison 3 · Multi-start IK with singularity-aware selection

[Record index](../README.md) · [Joint-margin comparison](../Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/README.md)

**Singularity-aware trajectory selection** ranks feasible joint paths using Jacobian quality as well as joint-limit margin. The question is whether adding singularity cost changes conditioning while preserving the TCP path, orientation and nominal **10 mm/s** working speed.

| Experiment | IK search | Recorded selection label | Comparison role |
| --- | --- | --- | --- |
| **A** | Single-start | Baseline | Context |
| **B** | Multi-start | Maximum joint margin | Reference for E |
| **E** | Multi-start | Joint margin + singularity cost | Added singularity objective |

**Primary comparison: B vs. E.** Use the same saved candidate paths, scene, timing checks and joint-margin requirements to isolate ranking. A vs. B changes both the search and selection strategy. These are comparison requirements; the archived plots do not establish that all controls were matched.

## Principle and metrics

Use the [candidate-generation and validation workflow](../Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/README.md#whole-path-objective-and-selection) before ranking paths. Joint-limit margin and singularity conditioning describe different properties; improving one can incidentally change the other.

![Synthetic two-dimensional velocity ellipses compare weakest-direction capability and condition number at a common scale](figures/jacobian_conditioning.svg)

*Figure 1. AI-authored illustration using normalized diagonal maps. The smaller semiaxis represents the weakest direction. These are analytic examples, not FR3 configurations or experiment results.*

For joint state $q_k\in\mathbb R^7$, use the same scaled full-pose TCP Jacobian for every run:

$$
\bar J(q_k)=\begin{bmatrix}J_v(q_k)\\LJ_\omega(q_k)\end{bmatrix}\in\mathbb R^{6\times7},
\qquad \kappa_k=\frac{\sigma_{\max}(\bar J(q_k))}{\sigma_{\min}(\bar J(q_k))}.
$$

$$
\sigma_{\mathrm{path}}=\min_k\sigma_{\min}(\bar J(q_k)),\qquad
\kappa_{\mathrm{path}}=\max_k\kappa_k.
$$

$J_v$ and $J_\omega$ map joint rates to linear and angular TCP velocity in a common frame. $L$ is `characteristic_length` (default **0.30 m**); it scales angular rows. $\sigma_{\min},\sigma_{\max}$ are the smallest and largest of the six singular values. With radians treated as dimensionless, scaled singular values have length units; $\kappa$ is dimensionless. Use $\kappa=\infty$ at exact rank loss.

Prefer larger $\sigma_{\mathrm{path}}$ and smaller $\kappa_{\mathrm{path}}$, while retaining the joint-margin and task constraints. A smaller condition-number ratio alone does not guarantee stronger weakest-direction capability; always report both metrics.

## Cost and implementation provenance

The checked-in [surfacing preset](../../../config/applications/surfacing.yaml) enables the following threshold score:

$$
C_\sigma(Q)=\frac1N\sum_{k=0}^{N-1}
\left[\max\left(0,1-\frac{\sigma_{\min}(\bar J(q_k))}{\sigma_{\mathrm{des}}}\right)\right]^2.
$$

$Q$ is the sampled process joint path, $N$ its sample count, and `desired_sigma` sets $\sigma_{\mathrm{des}}$ (default 0.10 in the scaled units). The score is zero above the threshold; lowering its average does not guarantee a better worst waypoint. The [singularity source](../../../src/cost_functions/singularity_cost.cpp) also provides a reciprocal penalty.

At the [inspected snapshot](https://github.com/ytang19-glitch/panda_franka_robot/commit/b75b385b029e28523f177500227b7ff98543f872), the [tracker](../../../src/reference_tracker.cpp) reports these metrics after planning and logs `SCORING ONLY`. Its cost weight does not select a different path. **E's active local ranking formula is not recorded:** save its exact objective, normalization, weights, constraints and code revision before attributing a change to singularity-aware selection. Verify whether it uses the threshold mode above or another objective.

## Archived condition-number profiles

### A · Single-start baseline

![Experiment A: condition-number profile for the single-start IK baseline](https://github.com/user-attachments/assets/8a1ef781-02e7-4c2b-9735-cdecf60713f7)

*Figure 2. Original A attachment; run ID, source CSV and planned/measured provenance are pending.*



<img width="1440" height="720" alt="minimum_singular_value" src="https://github.com/user-attachments/assets/dcf8615e-7c3e-4757-ad02-fdcedfe7147e" />
<img width="1440" height="720" alt="joint_acceleration" src="https://github.com/user-attachments/assets/5ac63f9e-e3c6-4819-a55c-5b83a445c328" />


<img width="1034" height="497" alt="image" src="https://github.com/user-attachments/assets/c9a21764-0ec1-4996-bf8f-42e6062905ea" />




### B · Multi-start, maximum joint margin

<img width="1440" height="720" alt="minimum_singular_value" src="https://github.com/user-attachments/assets/b91c0921-14bd-4d55-8506-9d1b63e6c0d9" />
<img width="1440" height="720" alt="joint_acceleration" src="https://github.com/user-attachments/assets/de42fabe-99ea-4b2a-93fc-b4ca54fdab68" />


<img width="1023" height="491" alt="image" src="https://github.com/user-attachments/assets/af83a8e4-c3e3-4ac3-a03e-fee6a5320b40" />


![Experiment B: condition-number profile for multi-start IK with maximum joint margin](https://github.com/user-attachments/assets/a4e80a38-5edb-4e69-aa2d-77de11b457b3)




*Figure 3. Original B attachment. A conditioning change can arise from selecting a different posture even without a singularity objective.*

### E · Multi-start, joint margin + singularity cost

<img width="1440" height="720" alt="minimum_singular_value" src="https://github.com/user-attachments/assets/109f95be-76a0-4f5a-82ad-a77199df2048" />
<img width="1440" height="720" alt="joint_acceleration" src="https://github.com/user-attachments/assets/8f621781-3abd-4484-97d6-bc03049fcb66" />
<img width="1023" height="491" alt="image" src="https://github.com/user-attachments/assets/58bd70fb-28c2-4581-ab83-996d1792f1e7" />



![Experiment E: condition-number profile for multi-start IK with joint margin and singularity cost](https://github.com/user-attachments/assets/a6f547f3-afe7-4cff-8098-eb6044a12082)

*Figure 4. Original E attachment; verify its local active-ranking settings against B.*

## Validation and result record

| Quantity | A | B | E |
| --- | --- | --- | --- |
| Run ID / code revision / candidate set / effective objective | N/A | N/A | N/A |
| Planned trajectory / measured CSV / execution log | N/A | N/A | N/A |
| Maximum condition number / minimum singular value | N/A | N/A | N/A |
| Whole-path minimum joint margin (rad) / bottleneck sample | N/A | N/A | N/A |
| Working-pass speed RMSE (mm/s) / time in band (%) | N/A | N/A | N/A |
| Pose error (mm/deg), clearance (m), rate peaks (rad/s, rad/s²), planning time (s) | N/A | N/A | N/A |

Use identical TCP, joint order, frame, Jacobian scaling and process sampling. Check the entire process, including the first point, and validate the approach separately. Apply the [shared working-region rules](../README.md#controlled-comparisons), save RNG seeds and repeat searches. No numerical improvement or causal effect is asserted from these screenshots alone.

This comparison is relevant to surfacing and other fixed-pose process paths. Its metrics describe local velocity kinematics, not contact quality, torque feasibility or continuous-path guarantees. Finite candidate search and a soft threshold penalty can leave the bottleneck unchanged.

**References:** [Project singularity derivation and source mapping](../../Relevant%20theory/Singularity/README.md) · Lynch and Park, *Modern Robotics*: [Singularities](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-3-singularities/) and [Manipulability](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-4-manipulability/).
