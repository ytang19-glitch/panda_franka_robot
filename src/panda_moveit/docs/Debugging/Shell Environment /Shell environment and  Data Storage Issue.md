# Shell Environment and Data Storage Issues

**Layer:** Shell Environment / Experimental Evaluation / Data Storage  
**Case:** FR3 Gazebo + MoveIt 2, December 2, 2026

## 1. Actual incident — missing RUN_DIR in Terminal 4

Observed tracker output:

```text
Cartesian path completion: 100.00%
Cartesian trajectory timing validation passed
Application baseline (SCORING ONLY)
invalid_samples=0
Executor failed: Cannot open cost CSV
```

The tracker was running with execute=false. Planning succeeded, but saving the cost CSV failed.

| Terminal 4 | Terminal 6 |
| --- | --- |
| Reference Tracker | Experiment Logger |
| Independent Bash shell | Independent Bash shell |
| RUN_DIR unset | RUN_DIR set |
| CSV saving failed | 112 reference poses received; first measured sample recorded |

### Evidence from Terminal 4

```bash
echo "$RUN_DIR"
ls -lh "$RUN_DIR"
wc -l "$RUN_DIR/baseline_measured.csv"
```

Observed:

```text
ls: cannot access '': No such file or directory
wc: /baseline_measured.csv: No such file or directory
```

### Root cause

Bash variables belong to their shell. Even export does not propagate a variable into another already-running terminal.

The intended argument:

```bash
cost_csv_path:="$RUN_DIR/baseline_preview.csv"
```

Expanded to:

```text
/baseline_preview.csv
```

The directory was missing from the argument; the resulting path pointed to the filesystem root, which is normally not writable by an ordinary user.

## 2. Solution — synchronize the path through ROS 2

Keep Terminal 6 recording. Source the same workspace in Terminal 4 and use simulation domain 10.

```bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node info /experiment_logger
ros2 param get /experiment_logger output_csv
```

Unlike a local Bash variable, a ROS 2 node parameter can be queried from another shell through the ROS graph while the node is alive.

**Terminal 4 — retrieve and validate the output path:**

```bash
unset CSV RUN_DIR
CSV=$(LC_ALL=C timeout 10s ros2 param get /experiment_logger output_csv \
  | sed -n 's/^String value is: //p')

if [[ "$CSV" == "$HOME/fr3_experiments/evaluation/"*/baseline_measured.csv \
      && -f "$CSV" && -w "$(dirname -- "$CSV")" ]]; then
  RUN_DIR=$(dirname -- "$CSV")
  printf 'RUN_DIR=%s\n' "$RUN_DIR"
  wc -l "$CSV"
else
  unset CSV RUN_DIR
  echo "STOP: logger output path unavailable or invalid."
fi
```

Use one intended logger. If the query fails, inspect the node, domain and exact output path. Do not continue with an empty RUN_DIR. The check above assumes the shared-directory naming convention.

**Terminal 4 — retry preview only after synchronization succeeds:**

```bash
if [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ] && [ -w "$RUN_DIR" ]; then
  ros2 launch panda_moveit reference_tracking.launch.py \
    profile:=fr3_gazebo application:=baseline \
    repeat_count:=1 execute:=false \
    cost_csv_path:="$RUN_DIR/baseline_preview.csv"
else
  echo "STOP: synchronize RUN_DIR first."
fi
```

Check the preview CSV and clean completion. Follow the [Terminal Guide](../../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md) for the separate, guarded execution step.

## 3. Related incident — existing CSV

Observed when restarting the logger with baseline_measured_05.csv:

```text
Output exists or is empty; choose a fresh output_csv
```

The logger intentionally rejects existing files and empty output paths. Preserve previous data; create a unique trial directory instead.

**Terminal 6 — new trial:**

```bash
mkdir -p "$HOME/fr3_experiments/evaluation"
RUN_DIR=$(mktemp -d "$HOME/fr3_experiments/evaluation/baseline_$(date +%Y%m%d_%H%M%S)_XXXXXX")
echo "$RUN_DIR"
```

Stop if directory creation fails. Then:

```bash
ros2 launch panda_moveit experiment_evaluation.launch.py \
  output_csv:="$RUN_DIR/baseline_measured.csv"
```

Wait for the first measured sample before T4 retrieves the directory. Do not start a second logger while the existing one is running.

## 4. Quick reference

| Command | Purpose |
| --- | --- |
| echo "$RUN_DIR" | Check local shell variable |
| ros2 param get /experiment_logger output_csv | Retrieve live node's output path |
| dirname "$CSV" | Extract parent directory |
| test -w "$RUN_DIR" | Check write permission |
| wc -l "$CSV" | Check recorded row count |
| mktemp -d | Create a unique experiment directory |

**Status:** Missing RUN_DIR confirmed by terminal output. Logger startup and first sample confirmed. Automatic synchronization is the proposed recovery; successful retry has not yet been supplied. No C++ changes or rebuild needed for this path issue.

Related: [Debugging by layer](../README.md) · [Experiment Terminal Guide](../../Terminal_guide/FR3_EXPERIMENT_TERMINAL_GUIDE.md).
