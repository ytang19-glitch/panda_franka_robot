# FR3 — Workspace-Boundary Singularity

**Status:** Technical explanation and unverified incident hypothesis.

## 1. Physical explanation

![Workspace-boundary singularity and mathematical explanation](../figures/fr3_workspace_boundary_singularity.svg)

*Conceptual planar illustration; not a computed FR3 workspace. Near full extension, outward mobility may be lost. A joint-limited workspace boundary need not be a kinematic singularity.*

## 2. Mathematical explanation

### (1) Velocity mapping

$$
v=J(q)\dot q,\qquad J\in\mathbb R^{6\times7}
$$

Here \(v\) is the six-dimensional TCP twist and \(q\) contains seven joint angles.

### (2) Singularity condition

$$
\operatorname{rank}(J(q))<6
$$

A full-pose task loses at least one instantaneous motion direction.

### (3) Singular value decomposition

$$
J=U\Sigma V^T,\qquad \sigma_{\min}(J)\to0
$$

A small minimum singular value indicates poor conditioning. Use consistent translational/rotational scaling when comparing numerical thresholds.

### (4) Joint velocity amplification

$$
\dot q=J^\dagger v,\qquad \|J^\dagger\|_2=\frac{1}{\sigma_{\min}(J)}
$$

This is the minimum-norm solution for a feasible twist; the norm identity applies at full row rank. Near singularity, motion along the weakest left singular vector requires large joint velocities. At exact singularity the lost direction is unattainable, and the pseudoinverse does not invert zero singular values.

**Definition of variables**

| Symbol | Meaning | Physical interpretation |
|---|---|---|
| $q$ | Joint configuration | Seven FR3 joint angles |
| $\dot q$ | Joint velocity vector | Joint rotational speeds |
| $v$ | Cartesian twist | Desired TCP linear and angular velocity |
| $J(q)$ | Jacobian | Maps joint velocity to Cartesian twist |
| $J^\dagger(q)$ | Jacobian pseudoinverse | Maps a feasible twist to minimum-norm joint velocity |
| $\sigma_{\min}(J)$ | Minimum singular value | Mobility in the weakest Cartesian direction |
| $\|J^\dagger\|_2$ | Spectral norm | Worst-case joint velocity amplification |

**Numerical example (illustrative, using a consistently scaled Jacobian)**

| Minimum singular value | Worst-case amplification |
|---:|---:|
| 1.0 | 1 |
| 0.1 | 10 |
| 0.01 | 100 |
| 0.001 | 1,000 |

For a fixed scaling convention and full row rank:

$$
\sigma_{\min}(J)\rightarrow 0^+
\quad\Rightarrow\quad
\|J^\dagger\|_2\rightarrow\infty
$$

If the desired twist is aligned with the weakest left singular vector $u_{\min}$, then

$$
v=a u_{\min},\qquad \|\dot q\|_2=\frac{|a|}{\sigma_{\min}(J)}
$$

Thus, a tenfold decrease in the minimum singular value produces a tenfold increase in the minimum joint-speed norm required for the same twist magnitude along that direction. Not every motion direction experiences this amplification.

**Engineering significance for surfacing:** Even a small TCP velocity may require excessive joint velocities near singularity, potentially violating joint-speed limits, forcing TCP slowdown, or preventing trajectory completion. Monitoring the minimum singular value and predicted joint velocities during planning helps identify these configurations before execution. Configuration switching may also occur in numerical IK, but is not guaranteed by the amplification formula alone.

The numerical values above are examples, not experimentally validated FR3 thresholds. At exact singularity, lost motion directions cannot be achieved; the pseudoinverse does not produce infinite joint velocities.


## 3. Why extension matters: planar example

For a two-link position task with link lengths \(l_1,l_2\):

$$
x=l_1\cos q_1+l_2\cos(q_1+q_2),\qquad
y=l_1\sin q_1+l_2\sin(q_1+q_2)
$$

$$
\det J_{2R}=l_1l_2\sin q_2
$$

At full extension \(q_2=0\), the determinant vanishes. The two Jacobian columns become dependent and radial motion is lost to first order. This illustrates the mechanism, not the exact seven-axis FR3 singularity condition.

## 4. Relevance to the FR3 incident

See [original incident](FR3_UNEXPECTED_POSTURE_AFTER_REFERENCE_CHANGE_2026-11-28.md). The 550 mm linear reference produced an unusual posture, whereas a shorter arc with the same requested quaternion worked. This does not establish that the longer path reached maximum extension or that singularity caused the posture.

| Diagnostic | Interpretation |
|---|---|
| Minimum singular value | Kinematic conditioning |
| Joint-limit margin | Distance to configured joint bounds |
| Joint increments | IK configuration continuity |
| TCP orientation error | Pose tracking |
| Cartesian completion | Path feasibility |
| Joint velocity and TCP speed | Motion feasibility under speed limits |

## 5. Prevention and verification

- Preview progressively longer paths from the same home configuration with execution disabled.
- Record singular values, joint margins, joint increments and TCP speed along the path.
- Use orientation-dependent reachability checks, continuity-aware IK and active singularity avoidance.
- Reject or replan trajectories violating validated safety constraints; do not rely on cost scoring alone.

$$
C_{\mathrm{sing}}(q)=\frac{1}{\sigma_{\min}(J(q))^2+\epsilon},\quad \epsilon>0
$$

This penalty encourages better conditioning when actively included in optimization. No new ROS/Gazebo experiment or implementation change is claimed here.
