# ROS 2 C++ Application Architecture

This guide explains the FR3 application through three responsibilities: **`scripts/` automates experiments, `launch/` starts and configures applications, and `src/` implements algorithms.** Headers, configuration, and build files support those responsibilities.

The examples follow the repository's current `panda_moveit` package. Implementation notes were checked against [commit `568a11112c11`](https://github.com/ytang19-glitch/panda_franka_robot/tree/568a11112c110bc35b7ad567d4f9a8f4470c46e4/src/panda_moveit).

> **Implementation status:** `reference_tracker.cpp` and `reference_tracking.launch.py` exist and form the working example. The original README also named `multi_start_reference_tracker.cpp`, `multi_start_reference_tracking.launch.py`, `scripts/run_experiment.py`, and `scripts/plot_experiment.py`. Those four files are absent from the inspected commit; they appear below as **extension examples**. They may exist in a separate local checkout.

## 1. The three application layers

| Folder | Responsibility | Question it answers | FR3 example |
| --- | --- | --- | --- |
| `scripts/` | Experiment automation — 实验管理层 | Which runs should happen, and how will results be compared? | Repeat trials, sweep parameters, save logs, plot metrics |
| `launch/` | Startup and parameter assembly — 启动与参数传递层 | Which executables start, and with which settings? | Start `reference_tracker` with the FR3 profile and surfacing configuration |
| `src/` | C++ implementation — 算法层 | How are trajectories generated, evaluated, and executed? | Receive poses, request planning, retime trajectories, calculate costs |
| `include/` | C++ interfaces | Which functions and types can other source files use? | Declare `timeParameterize()` and `JacobianMetrics` |
| `config/` | Configuration | Which values describe this robot and experiment? | Planning group, TCP link, cost weights, tolerances |
| `CMakeLists.txt` | Build and installation | How do source files become runnable programs? | Build and install the `reference_tracker` executable |
| `package.xml` | Package metadata and dependencies | Which packages does this application require? | Declare `rclcpp`, MoveIt, and message dependencies |

These are responsibility boundaries used to understand this project. Python scripts can also contain algorithms, and a C++ executable can contain several ROS nodes.

```mermaid
flowchart TD
    S["scripts/: experiment automation"] -.->|"start each trial"| L["launch/: startup and parameters"]
    C["config/: robot and task settings"] --> L
    L -->|"start compiled program"| N["reference_tracker executable"]
    N --> A["src/: planning and scoring logic"]
    A --> O["RViz preview and cost CSV"]
    O -.-> P["scripts/: collect and compare"]
    S -.->|"choose trial settings"| P
```

*Figure 1. Responsibilities across the application. Dashed arrows represent the proposed experiment automation; the launch, tracker, and output path already exist.*

**Launch starts the executable. The compiled C++ program performs the computation.**

## 2. Workspace, package, executable, and node

These terms refer to different things:

| Term | Meaning | Example |
| --- | --- | --- |
| Workspace | A directory containing packages and build outputs | `~/panda_franka_robot` |
| Package | A unit of code, dependencies, and installed resources | `panda_moveit` |
| Executable | A program produced by the build | `reference_tracker` |
| Node | A participant in the running ROS graph | `/reference_tracker` |
| Topic | A named stream of typed messages | `/fr3_reference/cartesian_path` |

The workspace's `src/` contains packages. The package's `src/` contains C++ implementations.

| Path relative to the workspace | Role |
| --- | --- |
| `src/panda_moveit/src/reference_tracker.cpp` | Tracker entry point and application logic |
| `src/panda_moveit/src/cost_functions/` | Cost calculations |
| `src/panda_moveit/src/trajectory/` | Time parameterization and validation |
| `src/panda_moveit/include/panda_moveit/` | Public C++ headers |
| `src/panda_moveit/launch/` | Startup descriptions |
| `src/panda_moveit/config/` | YAML settings and robot descriptions |
| `build/` | Generated build intermediates |
| `install/` | Installed executables, resources, and environment setup |
| `log/` | Build logs |

A source file is not automatically a node. Multiple source files contribute to this package's single `reference_tracker` executable.

## 3. From C++ source to a running application

The compiler processes source files and their included headers. The linker combines compiled objects and libraries into an executable. `colcon` coordinates package builds, while CMake and `ament_cmake` define this package's build and installation rules.

```mermaid
flowchart TD
    CPP["src/: C++ source files"] --> B["Compile and link"]
    H["include/: C++ headers"] --> B
    CM["CMakeLists.txt: targets and dependencies"] --> B
    B --> E["Installed reference_tracker executable"]
    R["launch/ and config/ resources"] --> I["Installed package share directory"]
    E --> N["Running reference_tracker node"]
    I --> L["ros2 launch"]
    L -->|"starts executable with settings"| N
```

*Figure 2. Build artifacts and launch resources meet when the application starts. Launch files are installed resources; the C++ compiler does not compile them.*

The current [CMakeLists.txt](../../CMakeLists.txt) includes these relationships:

```cmake
# Selected excerpts; the actual target contains additional source files.
add_executable(reference_tracker
  src/reference_tracker.cpp
  src/cost_functions/joint_cost.cpp
  src/cost_functions/singularity_cost.cpp
  # Other cost, optimization, validation, and timing implementations...
)

target_include_directories(reference_tracker PRIVATE include)

install(TARGETS reference_tracker
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)
```

**Being compiled into an executable does not prove a function is called.** For example, `weightedIK()` and `optimizeTrajectory()` are compiled into this target, but the inspected `reference_tracker.cpp` does not call them.

## 4. How launch arguments become node parameters

A launch argument is a setting interpreted by the launch system. A node parameter is a setting the running C++ node reads. The launch code must explicitly connect them.

In [reference_tracking.launch.py](../../launch/reference_tracking.launch.py):

- `profile:=fr3_gazebo` selects the robot profile.
- `application:=surfacing` selects an application YAML file.
- `execute:=false` becomes the node's Boolean `execute` parameter.
- `cost_csv_path:=...` becomes the node's output-path parameter.

```mermaid
flowchart TD
    CLI["CLI launch arguments"] --> SETUP["setup(): resolve arguments"]
    SETUP -->|"profile"| PROFILE["config/profiles/fr3_gazebo.yaml"]
    SETUP -->|"application"| APP["config/applications/surfacing.yaml"]
    BASE["config/cost_weights.yaml"] --> PARAMS["Assemble ordered parameter sources"]
    PROFILE --> PARAMS
    APP --> PARAMS
    SETUP -->|"execute and output path"| PARAMS
    PARAMS --> NODE["Node parameters read by C++"]
```

*Figure 3. Launch selects configuration files and forwards explicit values into the node.*

The current launch file assembles parameters in this order. Later matching values can override earlier ones.

| Order | Source | Example |
| --- | --- | --- |
| 1 | Selected robot profile | `planning_group: fr3_arm`, `use_sim_time: true` |
| 2 | Default cost configuration | `joint_limit_cost_weight: 0.0` |
| 3 | Selected application configuration | Surfacing overrides that weight to `5.0` |
| 4 | Kinematics and joint-limit dictionaries | Robot planning settings |
| 5 | Shared simulation descriptions, when available | URDF and SRDF |
| 6 | Explicit runtime dictionary | `execute`, repeat settings, `cost_csv_path` |

Example from [surfacing.yaml](../../config/applications/surfacing.yaml):

```yaml
reference_tracker:
  ros__parameters:
    application_name: surfacing
    joint_limit_cost_weight: 5.0
```

C++ then reads the corresponding parameter using the tracker's existing helper:

```cpp
const double joint_margin =
    param<double>(node, "desired_joint_margin", 0.20);
```

Changing a YAML value affects behavior only where the C++ application uses that parameter.

**Current CLI boundary:** the launch file declares `profile`, `application`, `execute`, `cost_csv_path`, `repeat_count`, `repeat_mode`, and `pause_between_cycles`. It does not currently expose `optimization_objective`, `timing_mode`, or `target_tcp_speed_mm_s`. Adding those controls requires launch forwarding and the corresponding C++ behavior.

## 5. The ROS graph at runtime

The reference generator publishes geometric Cartesian poses. The tracker receives them, uses MoveIt interfaces, and publishes a trajectory preview.

```mermaid
flowchart TD
    G["reference_generator"] -->|"nav_msgs/Path"| T["reference_tracker"]
    M["MoveIt move_group"] -->|"planning results and scene"| T
    T -->|"planning, scene, and execution requests"| M
    T -->|"DisplayTrajectory"| V["RViz"]
    T -->|"planned-cost records"| CSV["Cost CSV"]
    M -->|"requested motion execution"| C["Trajectory controller"]
    C --> Z["Gazebo robot"]
    Z -->|"joint-state feedback"| M
```

*Figure 4. The application graph. The controller branch is used when motion execution is requested and accepted. The tracker launch expects the MoveIt server to be running already.*

For the FR3 profile, the configured input topic is `/fr3_reference/cartesian_path`. The preview topic is `/display_planned_path`, and the tracker requests scene snapshots through `/get_planning_scene`.

The generator implementation is in the separate [panda_reference_trajectories package](../../../panda_reference_trajectories/src/reference_generator_node.cpp). Its path publication timestamps are publication times, not a TCP speed schedule.

For the existing high-level simulation overview:

![FR3 experimental architecture and diagnostic checkpoints](figures/fr3_experiment_architecture.svg)

*Figure 5. Reference generation, planning, execution, simulation, and diagnostic checkpoints. See [FR3 Experimental Architecture](Experiment_architecture.md) for the accompanying explanation.*

## 6. What the C++ executor does

The current tracker creates an `rclcpp::executors::MultiThreadedExecutor` and spins it in a separate thread. That executor processes ROS callbacks while application code uses MoveIt and waits for responses.

```mermaid
sequenceDiagram
    participant A as Main algorithm
    participant E as ROS executor thread
    participant M as MoveIt server
    A->>E: Add node and start spinning
    A->>M: Send asynchronous planning-scene request
    Note over A: Wait for future readiness
    M-->>E: Return scene response
    E-->>A: Callback makes future ready
    A->>A: Read scene and evaluate trajectory
```

*Figure 6. Callback processing supports the application's asynchronous ROS requests.*

Three similar words describe separate responsibilities:

| Term | Meaning |
| --- | --- |
| Launch | Starts programs and supplies configuration |
| ROS executor | Schedules callbacks inside a running process |
| Motion execution | Dispatches a robot trajectory through MoveIt and controllers |

## 7. The current C++ planning and execution path

The entry point is [src/reference_tracker.cpp](../../src/reference_tracker.cpp). It receives the reference, prepares waypoints, plans an approach, requests a Cartesian process trajectory, retimes it, and evaluates the result.

```mermaid
flowchart TD
    INPUT["Receive and validate waypoints"] --> PLAN["Plan approach and Cartesian process"]
    PLAN --> TIME["Retiming and timing checks"]
    TIME --> SCORE["Calculate costs and publish preview"]
    SCORE --> MODE{"execute enabled?"}
    MODE -->|"false"| PREVIEW["Preview and planned-cost CSV"]
    MODE -->|"true"| CHECK["Preflight and execute approach"]
    CHECK --> FEEDBACK["Settle and read measured endpoint"]
    FEEDBACK --> REPLAN["Replan, retime, validate, and score process"]
    REPLAN --> RUN["Execute process and verify endpoint"]
    RUN --> MORE{"More traversals?"}
    MORE -->|"yes: reverse waypoints"| FEEDBACK
    MORE -->|"no"| DONE["Finish"]
```

*Figure 7. A simplified view of the existing tracker. Repeated execution replans from measured feedback; it does not simply replay the original preview.*

| C++ location | Responsibility |
| --- | --- |
| `main()` | Initialize ROS, read parameters, coordinate the application |
| `planProcess` lambda | Call `computeCartesianPath()`, retime, and validate timing |
| `scoreProcess` lambda | Calculate diagnostic costs and trajectory metrics |
| `src/trajectory/time_parameterization.cpp` | Implement time parameterization |
| `src/trajectory/trajectory_validator.cpp` | Implement sampled execution checks |
| `src/cost_functions/` | Implement individual cost calculations |
| `include/panda_moveit/reference_tracker.hpp` | Declare timing and validation interfaces |

The inspected launch and C++ code default to preview. Motion execution is restricted by the existing FR3 Gazebo checks. The architecture diagrams describe those implemented checks; they do not establish hardware execution support.

## 8. Evaluating a cost versus selecting a trajectory

This distinction determines whether a weight can improve the robot's posture.

```mermaid
flowchart TD
    subgraph CURRENT["Current tracker: diagnostic scoring"]
        ONE["Generated trajectory"] --> COST["Calculate weighted cost"]
        COST --> REPORT["Report metrics and CSV"]
    end
    subgraph EXTENSION["Extension: candidate selection"]
        MANY["Generate candidate trajectories"] --> EVAL["Evaluate feasible candidates"]
        EVAL --> PICK["Select best candidate"]
        PICK --> SELECTED["Retime and validate selected path"]
    end
```

*Figure 8. A cost influences trajectory selection when an algorithm uses it to compare or update candidates. Reporting a cost after planning provides an evaluation.*

The current tracker explicitly logs `Application ... (SCORING ONLY)`. Its cost weights affect the diagnostic total after planning.

For an implemented candidate-selection extension, the decision could be written as:

$$
P^* = \underset{P_i \in \mathcal{F}}{\arg\min}\; C(P_i),
\qquad
C(P_i) = \sum_j w_j c_j(P_i).
$$

Here, `P_i` is a generated candidate trajectory, `F` is the set of candidates passing the required checks, `c_j` is a cost term, and `w_j` is its weight. This selects among supplied candidates; it does not guarantee a globally optimal continuous trajectory.

The existing [weightedIK()](../../src/optimization/weighted_ik.cpp) selects among supplied configurations, and [optimizeTrajectory()](../../src/optimization/trajectory_optimizer.cpp) uses dynamic programming over a supplied finite candidate graph. Their existence in the build does not connect them to the tracker's runtime path automatically.

## 9. Where multi-start IK belongs

Multi-start IK belongs in the algorithm implementation. Launch can expose its settings, and an experiment script can compare outcomes.

```mermaid
flowchart TD
    TARGET["Same Cartesian path and orientation"] --> S1["Starting seed A"]
    TARGET --> S2["Starting seed B"]
    TARGET --> S3["Starting seed C"]
    S1 --> P1["Candidate trajectory A"]
    S2 --> P2["Candidate trajectory B"]
    S3 --> P3["Candidate trajectory C"]
    P1 --> FILTER["Check feasibility and continuity"]
    P2 --> FILTER
    P3 --> FILTER
    FILTER --> COMPARE["Compare trajectory objectives"]
    COMPARE --> BEST["Select, retime, and validate"]
```

*Figure 9. Conceptual multi-start extension. Different seeds can produce different joint trajectories for the same TCP reference. Seeds can also converge to the same solution or fail.*

| Requested change | Responsible layer |
| --- | --- |
| Generate more starting seeds or change the ranking rule | `src/` |
| Define the optimizer's classes and function interfaces | `include/` |
| Expose seed count or objective as a launch argument | `launch/`, connected to C++ parameters |
| Store default weights and thresholds | `config/` |
| Sweep seed counts and summarize repeated trials | `scripts/` |

Use the same TCP, reference frame, Jacobian scaling, task constraints, and sampling convention when comparing candidates. The current scorer scales angular Jacobian rows by `characteristic_length`; singularity comparisons must retain a consistent value.

## 10. How automated experiments wrap the application

A future `scripts/run_experiment.py` would manage runs around the application. It would call launch, observe completion, save results, and move to the next trial.

```mermaid
flowchart TD
    LIST["Experiment settings and output names"] --> NEXT["Choose next trial"]
    NEXT --> START["Invoke launch and capture logs"]
    START --> STATUS{"Run succeeded?"}
    STATUS -->|"yes"| COLLECT["Collect CSV and metadata"]
    STATUS -->|"no"| FAIL["Record failure and diagnostics"]
    COLLECT --> MORE{"More trials?"}
    FAIL --> MORE
    MORE -->|"yes"| NEXT
    MORE -->|"no"| COMPARE["Compare metrics and create plots"]
```

*Figure 10. Proposed automation workflow. The named experiment and plotting scripts are extension examples, not installed commands in the inspected commit.*

Record explicit settings for each trial: robot profile, Cartesian reference, objective, weights, seed settings, execution mode, repository version, and output filenames.

| Result source | What it establishes |
| --- | --- |
| Current tracker cost CSV | Costs and metrics calculated from the planned process trajectory |
| RViz preview | A visualization of the planned trajectory |
| Feedback logger, when added or run separately | Measured joint or TCP motion over time |
| Repeated-run comparison | Variation across comparable trials, including failures |

The current cost CSV is not a measured TCP-speed log. A measured speed comparison requires timestamped feedback and a measurement procedure. Likewise, changing velocity scaling alone does not establish a constant TCP speed of 10 mm/s.

## 11. Follow the architecture when debugging

```mermaid
flowchart TD
    ISSUE["Observed problem"] --> TYPE{"What failed?"}
    TYPE -->|"program not found"| BUILD["Check CMake install and sourced workspace"]
    TYPE -->|"setting not forwarded"| LAUNCH["Check launch declarations and parameters"]
    TYPE -->|"wrong or missing reference"| TOPIC["Check generator, topic, frame, and QoS"]
    TYPE -->|"posture did not improve"| ALGO["Check whether scoring drives selection"]
    ALGO --> ACTIVE{"Optimizer called at runtime?"}
    ACTIVE -->|"no"| CONNECT["Connect candidate search and selection"]
    ACTIVE -->|"yes"| SEARCH["Inspect candidates, constraints, and objective"]
```

*Figure 11. Choose the debugging location from the failing responsibility.*

A practical edit guide:

| Change | Rebuild or restart |
| --- | --- |
| Edit `.cpp` or `.hpp` | Rebuild the package, then restart the executable |
| Edit launch or YAML settings | Ensure the installed resource is updated, then restart the affected launch or node |
| Add a CMake target or change installation rules | Rebuild and source the workspace |
| Edit an experiment script | Rerun the script; update its installation if it uses an installed copy |

With `--symlink-install`, supported resources may point back to source files. New resources or changes to install rules still require a build.

## 12. Commands for the current package

Build from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/panda_franka_robot
colcon build --packages-select panda_moveit --symlink-install
source install/setup.bash
```

Inspect the available launch arguments:

```bash
ros2 launch panda_moveit reference_tracking.launch.py --show-args
```

With the matching FR3 simulation, MoveIt server, and reference publisher already running, request a preview:

```bash
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo \
  application:=surfacing \
  execute:=false \
  cost_csv_path:=/tmp/fr3_architecture_preview.csv
```

The output path is an example; use a distinct name for each trial. These commands use the current launch interface and do not run the proposed multi-start extension.

Useful inspection commands while the relevant nodes are running:

```bash
ros2 node list
ros2 node info /reference_tracker
ros2 param get /reference_tracker joint_limit_cost_weight
ros2 topic info /fr3_reference/cartesian_path --verbose
ros2 pkg executables panda_moveit
```

## Source map and further reading

| Topic | Repository source |
| --- | --- |
| Application entry point | [reference_tracker.cpp](../../src/reference_tracker.cpp) |
| Launch argument mapping | [reference_tracking.launch.py](../../launch/reference_tracking.launch.py) |
| FR3 profile | [fr3_gazebo.yaml](../../config/profiles/fr3_gazebo.yaml) |
| Default weights | [cost_weights.yaml](../../config/cost_weights.yaml) |
| Surfacing overrides | [surfacing.yaml](../../config/applications/surfacing.yaml) |
| Cost interfaces | [cost_functions.hpp](../../include/panda_moveit/cost_functions.hpp) |
| Build targets | [CMakeLists.txt](../../CMakeLists.txt) |
| Package dependencies | [package.xml](../../package.xml) |
| Simulation overview | [FR3 Experimental Architecture](Experiment_architecture.md) |

Official ROS 2 Jazzy documentation:

- [Creating a package](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html)
- [Integrating launch files into packages](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Launch-system.html)
- [Using parameters in C++](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html)
- [Understanding nodes](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Nodes/Understanding-ROS2-Nodes.html)

