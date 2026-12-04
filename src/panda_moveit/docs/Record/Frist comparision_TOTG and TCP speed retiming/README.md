# First comparison of TOTG and TCP speed retiming

Compare two timing methods across **three different Cartesian trajectories**. Each case has its own geometry, speed plots and observations.

| Linear | Arc | Raster |
| --- | --- | --- |
| ![Straight working pass](figures/linear_trajectory.svg) | ![Curved working pass](figures/arc_trajectory.svg) | ![Alternating working rows and connectors](figures/raster_trajectory.svg) |
| [Linear test](Linear_test.md) | [Arc test](Arc_test.md) | [Raster test](raster_test.md) |
| Speed variation along one straight pass | Speed tracking while the TCP direction changes | Speed tracking within rows and during row changes |

*The geometry figures are illustrative. Record the measured TCP path and actual dimensions with each run.*

## Comparison setup

| Item | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| ROS timing parameter | `timing_mode:=totg` | `timing_mode:=tcp_speed` |
| Timing objective | Fast feasible motion under joint limits | Prescribed TCP process speed |
| Speed reference | 10 mm/s for evaluation | 10 mm/s timing target |
| Geometry within each A/B pair | Same reference path | Same reference path |
| Starting configuration and setup | Match within the pair | Match within the pair |

Compare A and B **within the same trajectory case**. Path length, curvature and row changes affect motion time, so report those details when comparing different shapes.

## Evidence summary

| Case | TOTG plot | TCP-retiming plot | Current reading |
| --- | --- | --- | --- |
| [Linear](Linear_test.md) | Full and zoomed views | Full and zoomed views | Later visible peaks are approximately 120 and 11.7 mm/s. The retimed profile has a broad rise and fall. |
| [Arc](Arc_test.md) | Two distinct motion events | Later interval near 10 mm/s | The retiming attachment is also used in the raster page. Confirm its run identity with the CSV or log. |
| [Raster](raster_test.md) | Repeated later peaks near 77 mm/s | Shared attachment pending replacement or identification | The TOTG plot shows repeated speed cycles. A raster-specific retiming comparison is pending. |

Visual readings are approximate. Raw CSV files, verified process windows and execution-log links have yet to be added.

The arc and raster TCP-retiming attachments have identical downloaded image bytes, although their GitHub attachment URLs differ. Both links are retained in their case pages. The shared image has SHA-256 `668572cb7eb4296a54bcb54a6127fae213493a2746e8c274d4b54841b6602090`.

## Evaluate the three trajectories

| Trajectory | Working region | Additional quantities to record |
| --- | --- | --- |
| Linear | Predefined straight working segment | Path length, endpoint ramps and position error |
| Arc | Predefined curved working segment | Radius or geometry definition, arc length, orientation error and curvature-related speed variation |
| Raster | Each predefined working row | Row count, spacing, row-wise metrics, connector time and corner behavior |

Use TCP position and execution logs to identify the working regions. Report approach motion, endpoint ramps and raster connectors separately from working-region speed metrics. Include every sample in the selected region, with time weighting when sampling is irregular.

For each A/B pair, record mean speed, speed RMSE, standard deviation, maximum absolute speed error, time within 9.5–10.5 mm/s, process duration and TCP position/orientation error. The speed band is the comparison tolerance used for these records.

Keep the command, code commit, reference path, controller, scaling factors and simulation settings with the CSV and plots. Verify the selected timing mode in the run log.

## Related documentation

- [Experiment record index](../README.md)
- [TOTG and TCP speed timing protocol](../../Experiment/Trajectory%20Time%20Parameterization_two%20method.md)
- [FR3 experiment terminal guide](../../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md)

