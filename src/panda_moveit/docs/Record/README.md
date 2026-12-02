# Experiment Records

## Purpose

This directory documents the results of Panda/FR3 motion-planning and reference-tracking experiments. Use it to record **what was tested, which settings were used, what happened, and what should change next**.

This README provides recording instructions and an index of experiment reports. Create a separate report for each experiment and link it in the index below. Update the reports manually after collecting and analyzing the data.

The records should help answer questions such as:

- Does the TCP maintain the requested speed during a working pass?
- Do cost functions improve singularity avoidance, joint motion, or collision clearance?
- How do planned trajectories compare with measured execution?
- Which parameter changes improve performance, and what tradeoffs do they introduce?

## What to Record

| Item | Information to save |
| --- | --- |
| Experiment identity | Date, experiment ID, objective, and simulation or real-robot environment |
| Reproducible setup | Repository commit, robot profile, application, controller, starting configuration, path geometry, TCP orientation, waypoint spacing, and target speed |
| Parameter changes | Cost-function weights, planner settings, and the exact change from the baseline |
| Execution commands | Commands and relevant configuration files needed to repeat the run |
| Evidence | Links to planned CSV data, measured CSV data, execution logs, plots, and configuration snapshots |
| Results | Measured values, observed behavior, failures, interpretation, and next action |

Keep planned results and measured results clearly labeled. A planned trajectory describes intended behavior; measured data provides evidence of what the robot executed. Mark unavailable metrics as `N/A` and explain why.

## Recording Workflow

1. **Before the run:** define the objective, assign a unique run ID, save the setup, and specify the evaluation criteria.
2. **During the run:** start measurement recording before trajectory execution and save the execution log.
3. **After the run:** generate plots, calculate relevant metrics, and link the supporting files in the report.
4. **Compare results:** use the same path, target speed, starting configuration, environment, and measurement method for baseline and modified runs. Document any differences and record every repeat.
5. **Write the conclusion:** explain whether the evidence supports the objective, describe limitations, and identify the next change to test.

### Example: Constant TCP Speed During Raster Surfacing

For a raster experiment with a target speed of **10 mm/s**, evaluate each working pass separately from approach, acceleration, deceleration, row turns, and retract motion.

Record the mean TCP speed, speed variation, and maximum absolute deviation from the target within the working portions. Define the working intervals and acceptable speed tolerance before comparing runs. Report transition behavior separately so whole-run averages do not hide speed fluctuations during surfacing.

Other useful metrics, when available, include TCP tracking error, minimum singular value, minimum collision clearance, peak joint velocity, planning time, and execution duration. Include units and state how each metric was calculated.

## Suggested Organization

Use a report name such as `2026-12-02_raster_tcp_speed.md`. Give every run a unique ID, such as `baseline_05`, and use that ID consistently in its CSV, log, and plot names.

Store supporting files beside the report or provide stable links to their location. Include the configuration and code revision used for the run so later changes do not make the result difficult to reproduce.

## Experiment Report Template

Copy the following template into a new Markdown report. Replace placeholders with actual observations; leave results pending until the run has been evaluated.

```markdown
# <Experiment Title>

## Objective
- Experiment ID / date:
- Question or hypothesis:
- Success criteria and units:

## Setup
- Environment: Gazebo / real robot
- Repository commit:
- Robot profile / application / controller:
- Starting joint configuration:
- Path geometry / TCP orientation / waypoint spacing:
- Target TCP speed:
- Baseline settings:
- Modified settings:
- Execution commands / configuration links:

## Run Evidence
| Run ID | Planned CSV | Measured CSV | Execution log | Plots |
| --- | --- | --- | --- | --- |
| <run_id> | <link or N/A> | <link or N/A> | <link> | <link> |

## Results
| Metric and unit | Evaluation interval / method | Baseline | Modified |
| --- | --- | --- | --- |
| <metric> | <definition> | <value> | <value> |

## Observations and Conclusion
- Observed behavior and failures:
- Interpretation of the comparison:
- Limitations or missing data:
- Next action:
```

## Experiment Index

Add one entry after creating an experiment report. Include unsuccessful experiments because they can explain failures and guide later changes.

| Date | Experiment / report link | Environment | Main comparison | Status / key finding |
| --- | --- | --- | --- | --- |
