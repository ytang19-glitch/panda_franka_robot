# Comparison 1 · TOTG vs. TCP-speed retiming

[Record index](../README.md)

**Time parameterization** assigns timestamps and joint rates to a geometric path. This comparison asks whether timing for a **10 mm/s TCP process speed** improves working-pass speed relative to Time-Optimal Trajectory Generation (TOTG).

| Linear | Arc | Raster |
| --- | --- | --- |
| ![Straight working pass](figures/linear_trajectory.svg) | ![Curved working pass](figures/arc_trajectory.svg) | ![Working rows and connectors](figures/raster_trajectory.svg) |
| [Linear test](Linear_test.md) | [Arc test](Arc_test.md) | [Raster test](raster_test.md) |
| Endpoint ramps and straight-pass speed | Changing direction along a curve | Row speed and connector behavior |

*Illustrative geometry with arbitrary dimensions; these SVGs are not measured TCP paths.*

## Method and implementation

![The same geometric samples receive timing from a joint-limited objective or a TCP process-speed objective](figures/retiming_principle.svg)

*Figure 1. AI-authored timing schematic. Equal spacing in time applies only to equal-distance cruise segments; ramps and corners need separate treatment.*

| Setting | A · TOTG | B · TCP-speed retiming |
| --- | --- | --- |
| Timing objective | Time-optimal timing under configured joint velocity/acceleration limits | Requested TCP process speed with motion-limit checks |
| Recorded local mode | `timing_mode:=totg` | `timing_mode:=tcp_speed` |
| 10 mm/s reference | Evaluation target | Timing and evaluation target |
| Controlled inputs | Same path, initial state, tool, scene, controller and limits within each pair | Same |

For Cartesian arc length $s$ (m), joint path $q(s)$ (rad) and TCP positions $p_k$ (m):

$$
\dot q=\frac{dq}{ds}\dot s,\qquad
\Delta t_k^{\mathrm{nom}}=\frac{\lVert p_{k+1}-p_k\rVert_2}{v_{\mathrm{ref}}}.
$$

The second expression is a **nominal chord-based interval**, not a complete retimer. A 5 mm cruise segment at 10 mm/s suggests 0.5 s; interpolation, acceleration, curvature and joint limits can change feasible timing. Recheck final TCP geometry because TOTG may refit the path. An exact sharp corner requires zero speed with bounded acceleration; continuous turns require suitable geometry.

At the [inspected snapshot](https://github.com/ytang19-glitch/panda_franka_robot/commit/b75b385b029e28523f177500227b7ff98543f872), [time_parameterization.cpp](../../../src/trajectory/time_parameterization.cpp) contains TOTG and a TCP-speed helper, but the [tracker](../../../src/reference_tracker.cpp) calls the TOTG entry point and the [launch file](../../../launch/reference_tracking.launch.py) does not expose `timing_mode`. The recorded mode commands therefore require the matching local integration. Save its revision and verify the selected method in the log.

## Evidence and evaluation

| Case | Observation from archived plots | Evidence still needed |
| --- | --- | --- |
| [Linear](Linear_test.md) | Later visible peaks near 120 mm/s (A) and 11.7 mm/s (B); B has a broad rise and fall | Paired CSVs and verified process windows |
| [Arc](Arc_test.md) | B attachment contains a later interval near 10 mm/s | Confirm its run identity; the image is shared with the raster record |
| [Raster](raster_test.md) | A shows repeated later peaks near 77 mm/s | Identify or replace the shared B attachment with raster-specific evidence |

These are approximate visual readings, not calculated working-pass metrics. Use TCP position and execution logs to identify the process phases. Apply the [common evaluation rules](../README.md#common-speed-metrics) within each trajectory case: report speed statistics, time in band, duration, tracking errors and joint-limit feasibility. Record arc dimensions and raster rows/connectors explicitly.

<details>
<summary>Shared attachment provenance</summary>

The prior attachment check found identical downloaded bytes for the arc and raster retiming images despite different URLs. Both originals remain in their case pages. Recorded SHA-256: `668572cb7eb4296a54bcb54a6127fae213493a2746e8c274d4b54841b6602090`. Their trajectory identity remains unresolved until matched to a CSV or execution log.

</details>

**References:** [MoveIt 2 time parameterization](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html) · [Project comparison protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Terminal guide](../../Terminal_guide/Tcp%20speed/README.md).
