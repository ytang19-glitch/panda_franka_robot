# Raster trajectory — TOTG and TCP speed retiming

[Overview](README.md) · [Linear test](Linear_test.md) · [Arc test](Arc_test.md)

Evaluate **alternating straight working rows joined by short connectors**. Report speed within each working row and the behavior during row changes.

![Illustrative raster with alternating working directions and short row connectors](figures/raster_trajectory.svg)

*Illustrative geometry with arbitrary row count and spacing. Blue segments are working rows and orange segments are connectors.*

## Experiment setup

| Field | Value |
| --- | --- |
| Environment | Simulation |
| Reference shape | Raster |
| Method A | TOTG, `timing_mode:=totg` |
| Method B | TCP speed retiming, `timing_mode:=tcp_speed` |
| Working-row speed reference | 10 mm/s |
| Row length, row count, spacing and connector policy | To be recorded |
| Tool orientation, run IDs, record date and code commit | To be recorded for this case |
| CSV and execution-log links | To be added |

## A — TOTG

![TOTG speed recording attached to the raster experiment](https://github.com/user-attachments/assets/dae386d7-13d9-42c5-85f8-7871290cf7c3)

*Figure 1. The raster-case attachment shows an early event followed by repeated speed cycles over approximately 10–23 s.*

### Visible speed pattern

| Feature | Approximate visual observation |
| --- | --- |
| Earlier motion | A peak near 59 mm/s around 7 s |
| Later motion | About five major peaks near 77 mm/s |
| Between major peaks | Speed drops to roughly 8–12 mm/s, with additional short fluctuations |
| End of visible motion | Near-zero speed after about 23 s |
| Mapping to rows and connectors | Pending TCP position and execution logs |

The repeated peaks distinguish this recording from the single later motion interval in the linear and arc cases. Use position data to map each peak and trough to a working row or connector.

## B — TCP speed retiming

**The raster-specific retiming result needs the correct plot or matching CSV.** The current attachment has identical image bytes to the retiming image in the arc page.

![Existing retiming attachment in the raster page, shared with the arc page](https://github.com/user-attachments/assets/542457bb-7253-4a2c-8131-a56d9e38ad6c)

*Figure 2. Existing attachment retained for traceability. Identify its run before using it for raster speed statistics.*

| Evidence item | Status |
| --- | --- |
| Raster TOTG speed plot | Available above |
| Distinct raster retiming plot | Pending |
| Retimed row count and connector behavior | Pending matching position data |
| Quantitative A/B improvement | Pending identified raw recordings |

## Raster-case evaluation

| Region | Measurements to report |
| --- | --- |
| Each working row | Mean speed, RMSE, standard deviation and time within 9.5–10.5 mm/s |
| Row connectors and turns | Duration, minimum speed, stops and position/orientation error |
| Complete raster | Total duration, completed row count and aggregate working-row metrics |

Use identical raster geometry, initial configuration, orientation policy, controller and motion limits within the A/B pair. Label the rows and connectors before computing working-region metrics.

At a sharp corner, finite-acceleration motion requires a speed reduction to rest. Smooth connectors allow continuous turns when the motion limits permit them. Record which geometry and corner policy the experiment uses, then evaluate working rows and transitions accordingly.

Add a raster-specific zoom showing consecutive rows and a connector, with those phases labeled from the position data. The shared linear-case zooms have been removed from this page's raster comparison.

[Comparison protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Terminal guide](../../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md)

