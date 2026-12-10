# Experiment 3: Multi-start IK and Singularity-aware Trajectory Selection

Compare condition-number profiles across three methods:

| Experiment | IK method | Selection objective |
| --- | --- | --- |
| **A** | Single-start | Baseline |
| **B** | Multi-start | Maximum joint margin |
| **E** | Multi-start | Joint margin + singularity cost |

**A vs. B:** multi-start IK with joint-margin selection. **B vs. E:** the effect of adding singularity cost.

## Condition-number profiles

### A · Baseline

<img width="100%" alt="Experiment A: condition-number profile for the single-start IK baseline" src="https://github.com/user-attachments/assets/8a1ef781-02e7-4c2b-9735-cdecf60713f7" />

### B · Maximum joint margin

<img width="100%" alt="Experiment B: condition-number profile for multi-start IK with maximum joint margin" src="https://github.com/user-attachments/assets/a4e80a38-5edb-4e69-aa2d-77de11b457b3" />

### E · Joint margin + singularity cost

<img width="100%" alt="Experiment E: condition-number profile for multi-start IK with joint margin and singularity cost" src="https://github.com/user-attachments/assets/a6f547f3-afe7-4cff-8098-eb6044a12082" />
