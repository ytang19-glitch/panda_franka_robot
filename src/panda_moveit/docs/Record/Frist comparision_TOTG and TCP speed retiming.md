# First Comparison: TOTG and TCP Speed Retiming

Record the first TCP speed retiming figures for the TOTG-versus-retiming experiment.

**Current status:** both figures below were supplied as **Method B — TCP speed retiming**. They are full and zoomed views of that recording, not an A/B pair. The TOTG result is pending.

## 1. Experiment information

| Field | Value |
| --- | --- |
| Record date | 2026-12-03 |
| Environment | Simulation; horizontal axis is elapsed simulation time |
| Method shown | TCP speed retiming, as identified by the user |
| Intended process speed | 10 mm/s, from the [comparison protocol](../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) |
| Actual launch command, run ID and code commit | N/A — not supplied with these figures |
| Raw CSV, execution logs and planned-speed data | N/A — not supplied with these figures |
| Actual path, initial configuration and motion limits | N/A — verify from the run before comparing methods |

The intended target is documented separately; these PNGs do not contain a target-speed line or establish the selected timing method from execution logs.

## 2. Method B figures

### Full recording

![TCP speed retiming — full simulation recording](figures/first_comparison_tcp_retiming_full.png)

*Figure 1. Original uploaded figure `tcp_speed(7).png`. Approximately 0–60 s, including idle intervals, an early speed spike and a later motion interval.*

### Zoomed recording

![TCP speed retiming — zoom from 30 to 50 seconds](figures/first_comparison_tcp_retiming_zoom.png)

*Figure 2. Original uploaded figure `tcp_speed(8).png`. The 30–50 s view shows the early spike and the later speed profile more clearly.*

## 3. Observations

All values below are approximate visual readings, not CSV-derived statistics.

| Feature | Approximate observation | Interpretation |
| --- | --- | --- |
| Early event | 33–34 s; peak near 60 mm/s | Separate from the later motion. Its cause and task phase require execution logs and position data. |
| Pause | About 34–35.6 s; near zero speed | A visible stop separates the two events. |
| Later motion | About 35.6–46.8 s | Candidate processing interval; confirm against TCP position, reference geometry and execution logs. |
| Later peak | About 11.7 mm/s near 41 s | Above the intended 10 mm/s target. |
| Speed shape | Broad rise and fall, with short downward dips | The displayed motion does not show a sustained flat 10 mm/s plateau. |
| After motion | About 47 s onward; near zero speed | Stationary interval; exclude from process-speed statistics. |

**Finding:** the later motion reaches speeds near the intended target, but these plots do not demonstrate constant 10 mm/s throughout a verified working region. They also do not establish an improvement over TOTG.

Do not label the early spike as approach motion, a controller fault, inertia or a singularity from the speed plot alone. Once task phases are verified, report that event separately if it falls outside the processing region. Evaluate acceleration and deceleration separately from the predefined steady processing region.

## 4. A/B comparison status

| Item | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| Requested timing mode | `totg` | `tcp_speed` |
| Figures available in this record | Pending | Full and zoomed views above |
| Timing selection verified in logs | N/A | N/A |
| Verified working region | N/A | N/A |
| Mean working speed, RMSE and standard deviation (mm/s) | N/A | N/A |
| Time within 9.5–10.5 mm/s (%) | N/A | N/A |

The ±0.5 mm/s band is a proposed comparison tolerance. Compute metrics from the raw CSV over the same predefined spatial working region in both runs. Include all samples in that region; do not choose a time window only because its speed looks flat.

## 5. Next comparison

1. Attach the matching CSV and execution logs; record the command, run ID and code commit. For B, verify that TCP retiming was selected without a TOTG fallback.
2. Locate the processing region using TCP position and execution evidence. Keep idle periods and separately identified nonprocessing motions out of its speed metrics.
3. Add the TOTG figures and CSV using the same path, starting configuration, controller, scaling factors and simulation settings. Record any differences.
4. Plot both methods against 10 mm/s using time since entry into the same processing region, then fill in the metric table.

See the [terminal guide](../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md) for recording and plotting commands. Full-recording and simple zoom plots can omit `--target-mm-s`; target comparison requires a manually verified `--start` and `--end` window.
