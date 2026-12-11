# Arc test · TOTG vs. TCP-speed retiming

[Overview](README.md) · [Linear](Linear_test.md) · [Raster](raster_test.md)

A curved Cartesian working pass tests TCP-speed tracking while the path direction changes continuously.

![Illustrative arc with changing tangent direction](figures/arc_trajectory.svg)

*Illustrative geometry with arbitrary radius and angle; record the actual arc definition and measured TCP path.*

## Setup

| Item | Recorded value |
| --- | --- |
| Environment / speed target | Simulation / 10 mm/s |
| A / B | TOTG / TCP-speed retiming; see [local mode requirements](README.md#method-and-implementation) |
| Missing geometry | Radius, angle, arc length and orientation policy |
| Missing provenance | Date, run IDs, code revision, CSVs and execution logs |



## Archived speed plots

### A · TOTG


https://github.com/user-attachments/assets/84c0b760-4821-4e1d-b2ee-05235b0c7476




file:///home/yujietang/Videos/Screencasts/arc.pic


![TOTG speed recording attached to the arc case](https://github.com/user-attachments/assets/b05c1660-a6d1-4e69-8811-59b5872167ef)

*Figure 1. Two motion events are visible: the earlier peak is near 92 mm/s; the later high-speed section is near 58–62 mm/s.*

### B · TCP-speed retiming — run identity unresolved


https://github.com/user-attachments/assets/2b617f74-8d9f-49ca-8c70-9ac6807acf06



![Existing TCP-retiming attachment, also used in the raster record](https://github.com/user-attachments/assets/051d0a46-66d7-455f-8b68-45356e16066e)

*Figure 2. An early spike precedes a later interval near 10 mm/s. The [shared-attachment check](README.md#evidence-and-evaluation) found the same image bytes in the raster record.*

## Observations and validation

| Visible feature | A attachment | B attachment |
| --- | --- | --- |
| Earlier event | About 11–13 s; peak near 92 mm/s | About 8–10 s; peak near 93 mm/s |
| Later event | About 14–16 s | About 11–20 s |
| Later shape | High-speed section around 58–62 mm/s | Near-10 mm/s plateau with short downward dips |
| Task-phase identification | Pending position data and logs | Pending position data, logs and run identification |

These are approximate readings of the attachments. The near-target interval in B cannot yet be attributed to a verified arc run. Identify the earlier spike separately; do not combine it with process statistics without phase evidence.

Match the arc definition, direction, orientation, start configuration and motion limits. Use the confirmed curved working region for [common speed metrics](../README.md#common-speed-metrics); also report arc-length tracking, TCP position error and orientation error. Endpoint ramps and arc-specific zooms remain separate. **All calculated A/B metrics are pending identified CSVs.**

The previous removal of linear-case zooms is preserved: no linear recording is used as an arc zoom.

[Comparison protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Terminal guide](../../Terminal_guide/Tcp%20speed/README.md)
