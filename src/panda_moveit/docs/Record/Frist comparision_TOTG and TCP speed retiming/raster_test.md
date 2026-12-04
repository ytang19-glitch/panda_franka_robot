# First Comparison: TOTG and TCP Speed Retiming

Compare TCP speed for **linear Cartesian motion** using Time-Optimal Trajectory Generation (TOTG) and TCP speed retiming.

**Current status:** full and zoomed figures are available for **A — TOTG** and **B — TCP speed retiming**, as identified by the user.

## 1. Experiment information

| Field | Value |
| --- | --- |
| Record date | 2026-12-03 |
| Environment | Simulation; horizontal axis is elapsed simulation time |
| Methods shown | A — TOTG; B — TCP speed retiming, as identified by the user |
| Intended process speed | 10 mm/s, from the [comparison protocol](../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) |
| Movement | Linear Cartesian motion, as specified by the user |

The intended process target is documented separately. TOTG minimizes feasible trajectory duration under motion limits; it does not explicitly target 10 mm/s. These PNGs do not contain a target-speed line or establish the selected timing method from execution logs.

## 2. Method A — Time-Optimal Trajectory Generation (TOTG)



### Full recording

<img width="1440" height="720" alt="tcp_speed" src="https://github.com/user-attachments/assets/dae386d7-13d9-42c5-85f8-7871290cf7c3" />


*Figure 1. Original uploaded figure `tcp_speed(9).png`. Linear-motion TOTG run, including two early motion events and a long stationary interval.*

### Zoomed recording

![TOTG — linear-motion speed zoom from 10 to 20 seconds](figures/first_comparison_totg_zoom.png)

*Figure 2. Original uploaded figure `tcp_speed(10).png`. The 10–20 s view resolves a first peak near 60 mm/s and a later peak near 120 mm/s.*

## 3. Method B — TCP speed retiming

### Full recording

<img width="1440" height="720" alt="tcp_speed" src="https://github.com/user-attachments/assets/542457bb-7253-4a2c-8131-a56d9e38ad6c" />



*Figure 3. Original uploaded figure `tcp_speed(7).png`. Approximately 0–60 s, including idle intervals, an early speed spike and a later motion interval.*

### Zoomed recording

![TCP speed retiming — zoom from 30 to 50 seconds](figures/first_comparison_tcp_retiming_zoom.png)

*Figure 4. Original uploaded figure `tcp_speed(8).png`. The 30–50 s view shows the early spike and the later speed profile more clearly.*

## 4. Observations

All values below are approximate visual readings, not CSV-derived statistics. Task phases must be confirmed from position data and execution logs.

### A — TOTG, linear motion

| Feature | Approximate observation | Interpretation |
| --- | --- | --- |
| First motion | 13.4–14.3 s; peak near 60 mm/s | A distinct event before the later motion; task phase unverified. |
| Later motion | 14.8–16.5 s; peak near 120 mm/s at about 15.7 s | Rapid rise and fall, without a 10 mm/s plateau. |
| After motion | About 16.5 s onward; near zero speed | The long idle recording does not represent trajectory duration. |

### B — TCP speed retiming, linear motion

| Feature | Approximate observation | Interpretation |
| --- | --- | --- |
| Early event | 33–34 s; peak near 60 mm/s | Separate from the later motion. Its cause and task phase require execution logs and position data. |
| Pause | About 34–35.6 s; near zero speed | A visible stop separates the two events. |
| Later motion | About 35.6–46.8 s | Candidate processing interval; confirm against TCP position, reference geometry and execution logs. |
| Later peak | About 11.7 mm/s near 41 s | Above the intended 10 mm/s target. |
| Speed shape | Broad rise and fall, with short downward dips | The displayed motion does not show a sustained flat 10 mm/s plateau. |
| After motion | About 47 s onward; near zero speed | Stationary interval; exclude from process-speed statistics. |

**Finding:** the later visible motion peaks near 120 mm/s for TOTG and near 11.7 mm/s for TCP speed retiming. The retimed profile is closer to the intended 10 mm/s target in these figures, but still has a broad rise and fall. Quantitative speed-tracking improvement requires the same verified spatial working region and raw CSV data for both runs.

Do not label the early spike as approach motion, a controller fault, inertia or a singularity from the speed plot alone. Once task phases are verified, report that event separately if it falls outside the processing region. Evaluate acceleration and deceleration separately from the predefined steady processing region.

## 5. A/B comparison status

| Item | A — TOTG | B — TCP speed retiming |
| --- | --- | --- |
| Requested timing mode | `totg` | `tcp_speed` |
| Movement | Linear | Linear |
| Timing objective | Minimize feasible trajectory duration | Target process speed of 10 mm/s |
| Figures available in this record | Full and zoomed views above | Full and zoomed views above |
| Later visible motion interval (s; phase unverified) | About 14.8–16.5 | About 35.6–46.8 |
| Later visible peak speed (mm/s; approximate) | 120 | 11.7 |
| Timing selection verified in logs | N/A | N/A |
| Verified working region | N/A | N/A |
| Mean working speed, RMSE and standard deviation (mm/s) | N/A | N/A |
| Time within 9.5–10.5 mm/s (%) | N/A | N/A |

The ±0.5 mm/s band is a proposed comparison tolerance. Compute metrics from the raw CSV over the same predefined spatial working region in both runs. Include all samples in that region; do not choose a time window only because its speed looks flat.

## 6. Next comparison

1. Attach the matching CSV and execution logs; record the command, run ID and code commit. For B, verify that TCP retiming was selected without a TOTG fallback.
2. Locate the processing region using TCP position and execution evidence. Keep idle periods and separately identified nonprocessing motions out of its speed metrics.
3. Confirm both runs use the same linear path, starting configuration, controller, scaling factors and simulation settings. Record any differences.
4. Plot both methods against 10 mm/s using time since entry into the same processing region, then fill in the metric table.

See the [terminal guide](../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md) for recording and plotting commands. Full-recording and simple zoom plots can omit `--target-mm-s`; target comparison requires a manually verified `--start` and `--end` window.
