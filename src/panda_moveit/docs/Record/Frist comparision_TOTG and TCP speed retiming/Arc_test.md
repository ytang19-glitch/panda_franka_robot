# Arc trajectory — TOTG and TCP speed retiming

[Overview](README.md) · [Linear test](Linear_test.md) · [Raster test](raster_test.md)

Evaluate TCP speed along a **curved Cartesian working pass**, where the motion direction changes continuously along the reference.

![Illustrative arc path with changing direction](figures/arc_trajectory.svg)

*Illustrative geometry with arbitrary radius and angle. Record the actual arc definition and measured TCP path for this experiment.*

## Experiment setup

| Field | Value |
| --- | --- |
| Environment | Simulation |
| Reference shape | Arc |
| Method A | TOTG, `timing_mode:=totg` |
| Method B | TCP speed retiming, `timing_mode:=tcp_speed` |
| Process speed reference | 10 mm/s |
| Arc radius, angle, length and orientation policy | To be recorded |
| Record date, run IDs and code commit | To be recorded for this case |
| CSV and execution-log links | To be added |

## A — TOTG

![TOTG speed recording attached to the arc experiment](https://github.com/user-attachments/assets/b05c1660-a6d1-4e69-8811-59b5872167ef)

*Figure 1. The arc-case attachment shows two motion events. The first peaks near 92 mm/s and the later event has a high-speed section near 58–62 mm/s.*

## B — TCP speed retiming

**Attachment identity needs confirmation.** The following image is also attached to the raster page with a different URL. Add the matching CSV or execution log to identify the run.

![TCP retiming speed recording currently attached to the arc experiment](https://github.com/user-attachments/assets/051d0a46-66d7-455f-8b68-45356e16066e)

*Figure 2. The current attachment shows an early spike followed by a later interval near 10 mm/s. Its trajectory identity is pending verification.*

## Observations from the current attachments

| Feature | A — TOTG attachment | B — shared retiming attachment |
| --- | --- | --- |
| Earlier motion event | About 11–13 s, peak near 92 mm/s | About 8–10 s, peak near 93 mm/s |
| Later visible motion | About 14–16 s | About 11–20 s |
| Later speed shape | High-speed section around 58–62 mm/s | Plateau close to 10 mm/s with short downward dips |
| Task-phase identification | Pending TCP position and logs | Pending TCP position and logs |
| Run identity | Attached to the arc case | Same image bytes as the raster retiming attachment |

The later retiming trace contains a clearer near-target interval than the broad profile in the linear record. Treat that as a visual observation of this attachment until its run identity and working region are verified. The earlier spike requires separate phase identification.

## Arc-case evaluation

| Metric | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| Confirmed arc geometry and working interval | Pending | Pending |
| Mean speed / RMSE / standard deviation, mm/s | Pending CSV | Pending identified CSV |
| Working time within 9.5–10.5 mm/s, % | Pending CSV | Pending identified CSV |
| Arc-length tracking and TCP position error | Pending position data | Pending position data |
| Tool orientation error | Pending pose data | Pending pose data |

Use the same arc definition, direction, orientation policy, start configuration and motion limits for both methods. Evaluate speed along the curved working region and report endpoint ramps separately. Include the radius or path definition so any speed variation can be related to the geometry.

The linear-case zoom figures have been removed from this page's arc comparison. Add arc-specific zooms using the identified raw recording and verified process interval.

[Comparison protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Terminal guide](../../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md)

