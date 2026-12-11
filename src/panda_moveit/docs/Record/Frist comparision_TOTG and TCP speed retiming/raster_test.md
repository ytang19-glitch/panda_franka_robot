# Raster test · TOTG vs. TCP-speed retiming

[Overview](README.md) · [Linear](Linear_test.md) · [Arc](Arc_test.md)

A raster alternates straight working rows and short connectors. Evaluate working-row speed separately from row changes.

![Illustrative raster with alternating rows and short connectors](figures/raster_trajectory.svg)

*Illustrative geometry with arbitrary row count and spacing. Blue segments are working rows; orange segments are connectors.*

## Setup

| Item | Recorded value |
| --- | --- |
| Environment / working-row target | Simulation / 10 mm/s |
| A / B | TOTG / TCP-speed retiming; see [local mode requirements](README.md#method-and-implementation) |
| Missing geometry | Row length/count/spacing, connector policy and tool orientation |
| Missing provenance | Date, run IDs, code revision, CSVs and execution logs |

## Archived speed plots

### A · TOTG


https://github.com/user-attachments/assets/80ec0917-39ec-4cbe-a4ff-a1a1692048c1

![TOTG speed recording attached to the raster case](https://github.com/user-attachments/assets/dae386d7-13d9-42c5-85f8-7871290cf7c3)

*Figure 1. An earlier event is followed by repeated speed cycles over approximately 10–23 s.*

| Visible feature | Approximate reading |
| --- | --- |
| Earlier event | Peak near 59 mm/s around 7 s |
| Later events | About five major peaks near 77 mm/s |
| Between major peaks | Roughly 8–12 mm/s with additional short fluctuations |
| End of motion | Near-zero speed after about 23 s |

Use TCP position and logs to map these cycles to rows or connectors; the phase mapping is currently unverified.

### B · TCP-speed retiming — raster-specific evidence pending



[raster.webm](https://github.com/user-attachments/assets/32951ba1-33c7-43f9-a2e2-9c32f9a47e82)




![Existing raster retiming attachment, shared with the arc record](https://github.com/user-attachments/assets/542457bb-7253-4a2c-8131-a56d9e38ad6c)

*Figure 2. Original attachment retained for traceability. It has the same image bytes as the arc retiming attachment; identify the run before using it for raster statistics.*

## Evaluation and limitations

| Region | Measurements needed |
| --- | --- |
| Each working row | Mean speed, RMSE, standard deviation and time within 9.5–10.5 mm/s |
| Connectors and turns | Duration, minimum speed, stops and position/orientation error |
| Complete raster | Total duration, completed row count and aggregate working-row metrics |

Use identical geometry, initial configuration, orientation, controller and limits within the pair. Label each row and connector before applying the [common evaluation rules](../README.md#controlled-comparisons). The raster-specific B plot, its row/connector behavior and any calculated improvement remain **pending identified raw recordings**.

An exact sharp corner requires a stop with bounded acceleration; smooth connectors can permit continuous turns within motion limits. Save the corner policy and add a raster-specific zoom spanning consecutive rows and a connector. The previous removal of linear-case zooms is preserved.

[Comparison protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Terminal guide](../../Terminal_guide/Tcp%20speed/README.md)
