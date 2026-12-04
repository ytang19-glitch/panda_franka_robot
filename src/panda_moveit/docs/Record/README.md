# Experiment Records

Record Panda/FR3 experiment results to **compare performance, track parameter changes, and reproduce tests**.

```mermaid
flowchart TD
    A["Run experiment"] --> B["Planned CSV"]
    A --> C["Measured CSV"]
    B --> D["Compare and plot"]
    C --> D
    D --> E["Record findings"]
    E -->|Next test| A
```

## What to Save

Create one Markdown report per experiment using these fields:

| Field | Required information |
| --- | --- |
| Test | Date, run ID, objective, and Gazebo or real robot |
| Setup | Code commit, configuration, commands, path, target speed, and changed parameters |
| Evidence | Links to planned CSV, measured CSV, logs, and plots |
| Results | Relevant metrics with units, baseline comparison, and observed failures |
| Conclusion | What improved, remaining issues, and next action |

Start measurement recording **before execution**. Use the same run ID in related filenames, such as `baseline_02`. Label planned and measured results separately; mark missing data as `N/A`.

## Comparison Rules

- Keep the path, starting configuration, target speed, and environment consistent.
- Report TCP speed, tracking error, singularity, or clearance metrics relevant to the objective.
- For constant-speed surfacing, evaluate **working passes separately from approaches and turns**. State the target speed and acceptable tolerance.

## Experiment Index

Add each report below, including unsuccessful tests.

| Date | Report | Main change | Key finding |
| --- | --- | --- | --- |
| Series | [First comparison of TOTG and TCP speed retiming](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/README.md) | Separate linear, arc and raster records | Trajectory-specific figures and observations; arc/raster retiming image identity pending. |

