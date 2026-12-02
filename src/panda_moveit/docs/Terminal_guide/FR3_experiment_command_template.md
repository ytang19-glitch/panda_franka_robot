# FR3 Gazebo experiment command template

Choose an unused trial number. Set `TRIAL=05` to the same value in Terminal 6 and Terminal 4. For the next recording, change both to `TRIAL=06`. Python source code does not need to change.

Assumes Gazebo, MoveIt and the reference generator are running, the logger and plotting tools are installed locally, and the path has passed preview. These commands are for the existing Gazebo simulation workflow.

## Environment — run once in each new terminal

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
```

## 1. Terminal 6 — start recording first

```bash
TRIAL=05
EVAL_DIR="$HOME/fr3_experiments/evaluation"
mkdir -p "$EVAL_DIR"

ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$EVAL_DIR/baseline_measured_${TRIAL}.csv" \
  2>&1 | tee "$EVAL_DIR/baseline_logger_${TRIAL}.log"
```

Keep the logger running. Before execution, verify the measured CSV contains data and its row count increases; run `wc -l` from an idle terminal.

## 2. Terminal 4 — execute one traversal

Use the same trial number as Terminal 6. Run after a successful preview and confirmation that the logger is recording.

```bash
TRIAL=05
EVAL_DIR="$HOME/fr3_experiments/evaluation"
mkdir -p "$EVAL_DIR"

ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo \
  application:=baseline \
  repeat_count:=1 \
  execute:=true \
  cost_csv_path:="$EVAL_DIR/baseline_planned_${TRIAL}.csv" \
  2>&1 | tee "$EVAL_DIR/baseline_execution_${TRIAL}.log"
```

Wait for execution to finish and check the result. Stop the logger in Terminal 6 with Ctrl+C before commanding Return Home.

## 3. Terminal 6 — plot after stopping the logger

In the same terminal, `TRIAL` and `EVAL_DIR` retain their values from step 1.

```bash
python3 "$HOME/panda_franka_robot/src/panda_moveit/scripts/plot_experiment.py" \
  "$EVAL_DIR/baseline_measured_${TRIAL}.csv" \
  --out-dir "$EVAL_DIR/baseline_plots_${TRIAL}"
```

To open the generated figures:

```bash
xdg-open "$EVAL_DIR/baseline_plots_${TRIAL}"
```

The plotting command reads measured data from the logger. The tracker separately writes planned metrics and execution logs. Changing the trial number changes the output filenames, not the motion or speed settings.

Validation: command template only; no ROS nodes were launched and no robot motion was performed while preparing this file.
