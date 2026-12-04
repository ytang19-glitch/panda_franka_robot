# Linear trajectory — TOTG and TCP speed retiming

[Overview](README.md) · [Arc test](Arc_test.md) · [Raster test](raster_test.md)

Evaluate TCP speed along a **straight Cartesian working pass**. This case isolates speed variation along the line and the behavior near its endpoints.

![Illustrative linear path with start, working direction and end](figures/linear_trajectory.svg)

*Illustrative geometry with arbitrary dimensions. Add the measured TCP path and run parameters alongside the speed recording.*

## Experiment setup

| Field | Value |
| --- | --- |
| Original record date | 2026-12-03 |
| Environment | Simulation |
| Reference shape | Linear |
| Method A | TOTG, `timing_mode:=totg` |
| Method B | TCP speed retiming, `timing_mode:=tcp_speed` |
| Process speed reference | 10 mm/s |
| Path dimensions, run IDs and code commit | To be recorded |
| CSV and execution-log links | To be added |

## A — TOTG

![TOTG full speed recording for the linear trajectory](../figures/first_comparison_totg_full.png)

*Figure 1. Full linear-case speed recording. The horizontal axis is elapsed simulation time.*

![TOTG linear-case speed recording between 10 and 20 seconds](../figures/first_comparison_totg_zoom.png)

*Figure 2. The zoom resolves two motion events. The later event reaches approximately 120 mm/s.*

## B — TCP speed retiming

![TCP retiming full speed recording for the linear trajectory](../figures/first_comparison_tcp_retiming_full.png)

*Figure 3. Full retiming recording with an early event, a later motion interval and idle periods.*

![TCP retiming linear-case speed recording between 30 and 50 seconds](../figures/first_comparison_tcp_retiming_zoom.png)

*Figure 4. The later motion has a broad rise and fall with short downward dips.*

## Observations from the figures

| Feature | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| Earlier motion event | About 13.4–14.3 s, peak near 60 mm/s | About 33–34 s, peak near 60 mm/s |
| Later visible motion | About 14.8–16.5 s | About 35.6–46.8 s |
| Later visible peak | Approximately 120 mm/s | Approximately 11.7 mm/s |
| Later speed shape | Rapid rise and fall | Broad rise and fall around the 10 mm/s reference |

These values are approximate visual readings. Identify the actual process interval from TCP position and execution logs before computing metrics. The early event's task phase remains unverified.

The later retimed motion reaches a speed closer to the 10 mm/s reference than the later TOTG motion in these plots. Its broad profile still warrants checking how much of the predefined working segment stays within the selected speed band.

## Linear-case evaluation

| Metric | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| Verified working region | Pending | Pending |
| Mean speed / RMSE / standard deviation, mm/s | Pending CSV | Pending CSV |
| Working time within 9.5–10.5 mm/s, % | Pending CSV | Pending CSV |
| Working and total process duration, s | Pending phase identification | Pending phase identification |
| TCP path error and endpoint behavior | Pending position data | Pending position data |

Match the straight path, initial configuration, controller and motion limits within the A/B pair. Evaluate the predefined working segment and report endpoint ramps separately.

[Comparison protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Terminal guide](../../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md)

