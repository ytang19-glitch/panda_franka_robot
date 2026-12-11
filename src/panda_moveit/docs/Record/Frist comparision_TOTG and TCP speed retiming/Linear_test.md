# Linear test · TOTG vs. TCP-speed retiming

[Overview](README.md) · [Arc](Arc_test.md) · [Raster](raster_test.md)

A straight Cartesian working pass tests speed variation along the line and near its endpoints.

![Illustrative straight path with start, working direction and end](figures/linear_trajectory.svg)

*Illustrative geometry with arbitrary dimensions; add the measured path and actual endpoints with the run data.*

## Setup

| Item | Recorded value |
| --- | --- |
| Original date / environment | 2026-12-03 / simulation |
| Reference / speed target | Linear / 10 mm/s |
| A / B | TOTG / TCP-speed retiming; see [local mode requirements](README.md#method-and-implementation) |
| Missing metadata | Path dimensions, run IDs, code revision, CSVs and execution logs |

## Archived speed plots

### A · TOTG


https://github.com/user-attachments/assets/fdfe021b-2e01-475c-a39c-c892ba5e1002



![Full TOTG speed recording for the linear case](../figures/first_comparison_totg_full.png)

*Figure 1. Full recording versus elapsed simulation time.*

![TOTG speed recording zoomed to 10–20 seconds](../figures/first_comparison_totg_zoom.png)

*Figure 2. The zoom resolves two motion events; the later one peaks near 120 mm/s.*

### B · TCP-speed retiming



https://github.com/user-attachments/assets/98ea7ece-9fac-46f3-ab1a-3ce3dc69bdd4



![Full TCP-retiming speed recording for the linear case](../figures/first_comparison_tcp_retiming_full.png)

*Figure 3. Full recording including earlier motion, a later interval and idle periods.*

![TCP-retiming speed recording zoomed to 30–50 seconds](../figures/first_comparison_tcp_retiming_zoom.png)

*Figure 4. The later interval shows a broad rise and fall with short downward dips.*

## Observations and validation

| Visible feature | A · TOTG | B · TCP-speed retiming |
| --- | --- | --- |
| Earlier event | About 13.4–14.3 s; peak near 60 mm/s | About 33–34 s; peak near 60 mm/s |
| Later event | About 14.8–16.5 s | About 35.6–46.8 s |
| Later peak | About 120 mm/s | About 11.7 mm/s |
| Later shape | Rapid rise and fall | Broad profile around the 10 mm/s reference |

The later B motion is closer to the speed target in these plots. This does not establish how much of the working pass meets the tolerance: the task phases and process interval are unverified, and the values above are visual estimates.

Match the path, initial configuration, controller and limits; identify the working segment using position data and logs. Then compute [speed RMSE, mean, standard deviation and time in band](../README.md#common-speed-metrics), working/total duration and TCP position error. Report endpoint ramps separately. These calculated results remain **pending the paired CSVs**.

[Comparison protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Terminal guide](../../Terminal_guide/Tcp%20speed/README.md)
