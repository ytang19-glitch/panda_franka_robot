# Joint margin IK：让代价参与轨迹选择

`application:=surfacing` 现在默认启用关节裕度 IK 候选选择。它在 Cartesian 规划之后、时间参数化之前改变关节配置，随后重新定时并检查控制器插值。日志中的 `JOINT-MARGIN IK ACTIVE` 报告是否真正替换了路径。

## 本次实际优化的内容

1. 保留 `computeCartesianPath` 生成的路径，计算每个原始关节配置的 TCP 位姿。
2. 固定第一个关节配置，使过程起点与 approach 终点连续。
3. 对后续同一 TCP 位姿使用多种 seed 调用 `RobotState::setFromIK`，保留原解及有限个候选。
4. 用现有 `optimizeTrajectory` 在候选图中选择整个配置序列。目标包含关节裕度惩罚和关节运动量。
5. 候选不得降低对应原始 waypoint 的最小关节裕度。图的边检查关节跳变、位置限位、碰撞及 TCP 位置/方向插值误差。
6. 只有裕度惩罚和总目标都严格降低、各 waypoint 最小裕度的平均值严格提高，才替换原始关节路径；找不到改善或超过时间预算时保留原路径，并明确记录 `changed=false`。
7. 对实际选中的路径重新进行时间参数化。优化开启或配置了正的最小裕度下限时，预览也进行插值预检；执行前仍使用原有的场景刷新、起点一致性和执行验证。使用同一 surfacing 配置切换优化开关时，两组保留相同的预检及硬下限。

这是一种有限候选图优化，并非连续全局最优算法。多 seed 不能保证发现另一种有效姿态。固定起点会使全程最小裕度可能保持不变，即使后续配置和平均裕度有所改善。

## 目标函数

```math
d_i(q)=\min(q_i-q_{i,\min},q_{i,\max}-q_i)
```

```math
\sum_k\left[
\frac{w_l}{n}\sum_i\max\left(0,1-\frac{d_i(q_k)}{d_d}\right)^2
+\frac{w_q}{s_q^2}\sum_i a_i(q_{k,i}-q_{k-1,i})^2
\right]
```

`a_i` 是 `joint_weights`；`s_q` 是 `joint_step_scale`。本次 V1 中，`joint_limit_cost_weight` 和 `joint_cost_weight` 进入上述实际选择目标。其他代价权重继续用于诊断评分；碰撞和 TCP 姿态要求由候选/边检查及插值预检处理。不能把其他权重理解成已经接入此优化器。

## YAML 参数

| 参数 | surfacing 新值 | 含义 |
| --- | --- | --- |
| `optimize_joint_margin` | `true` | 实际 IK 候选优化开关 |
| `desired_joint_margin` | `0.90` rad | 实验软目标，约 51.6°；不是强制裕度 |
| `joint_limit_cost_weight` | `20.0` | 关节裕度惩罚权重 |
| `joint_cost_weight` | `0.10` | 关节运动量权重；与裕度改善进行折中 |
| `tcp_minimum_joint_margin_rad` | `0.01` rad | 本优化流程的最小允许位置裕度，约 0.57° |
| `joint_margin_ik_attempts` | `24` | 每个后续 waypoint 的 IK 尝试次数 |
| `joint_margin_max_candidates` | `8` | 每层候选上限，包含原始解 |
| `joint_margin_ik_timeout_s` | `0.01` s | 单次 IK 超时 |
| `joint_margin_time_budget_s` | `15.0` s | 候选生成和图搜索的时间预算 |
| `joint_margin_seed_span_rad` | `0.30` rad | 随机 seed 扰动范围 |
| `joint_margin_max_joint_step_rad` | `0.15` rad | 相邻 waypoint 单关节最大变化 |
| `joint_margin_random_seed` | `42` | 控制生成的 seed；IK 超时仍可能带来运行差异 |

原来的 `desired_joint_margin=0.20` rad 小于图中约 0.72 rad 的裕度，所以 hinge 惩罚始终为零。将实验软目标设为 0.90 rad，才会让这些配置进入优化的有效范围。该值需要根据可达性与其他指标调整，不能当成工业验收值。

硬下限在 IK、边检查和重新定时后的过程预检中生效；关闭优化也不会关闭已配置的正裕度下限。边按不超过 0.01 rad 的关节间隔采样；重新定时后的控制器 quintic 插值按不超过 5 ms 采样，检查关节位置裕度、速度、加速度、碰撞和原始 TCP 路径。预览预检位置容差为 1 mm，方向容差为 0.005 rad。这些是离散检查，不是连续碰撞证明或实际跟踪误差保证。

## 构建与 A/B 对比

在依赖齐全、已 source ROS 2 Jazzy 的工作区运行：

```bash
colcon build --packages-select panda_moveit --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select panda_moveit --ctest-args -R joint_margin_optimizer_unit --output-on-failure
colcon test-result --verbose
```

两组都使用同一个 surfacing preset、初始 Home、T3 路径、采样间距、场景及时间参数化设置，仅切换优化开关：

```bash
# A：相同配置，关闭实际关节裕度优化。
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  optimize_joint_margin:=false execute:=false \
  cost_csv_path:="$PWD/joint_margin_off.csv"

# B：开启实际关节裕度优化。
ros2 launch panda_moveit reference_tracking.launch.py \
  profile:=fr3_gazebo application:=surfacing \
  optimize_joint_margin:=true execute:=false \
  cost_csv_path:="$PWD/joint_margin_on.csv"
```

`optimize_joint_margin:=auto`（默认）沿用 YAML。预览验证成功后，可在已有 FR3 Gazebo 实验流程中使用 `execute:=true`；新代码保留原来的仿真执行限制。执行时每次从 measured endpoint 重规划，也会再次运行候选优化。

日志示意（数值不是实验结果）：

```text
JOINT-MARGIN IK ACTIVE: changed=true; objective ... -> ...; margin penalty ... -> ...;
min ... -> ... rad; mean ... -> ... rad; lower-cost joint-margin candidate sequence selected
```

`changed=false` 表示没有替换路径，应结合原因判断阈值是否已满足、候选是否不足、边是否不可行或时间预算是否耗尽。不要仅凭 `application:=surfacing` 认定发生了优化。

CSV 仍是重新定时后的计划指标，Gazebo 执行结果需用 evaluation logger 单独记录。比较同一工艺段的最小/平均裕度、TCP 速度和路径/方向误差，同时检查条件数、碰撞间隙及关节动态限制。不要把全程固定起点或等待段的最小值误认为工艺段没有改善。

## 版本与验证范围

修改基于 GitHub main `3b9077157bfa9b946fc85265c1150795e1c658b7`。该版本的 tracker 使用现有 `timeParameterize` 入口；本次没有改写 TCP 速度时间参数化。合入你本地较新的 TCP 定时代码时，保留原有 `timing_mode`、目标速度和 process fraction 设置，将 `improveJointMarginIK` 调用放在所有定时入口之前，并在最终定时后保留预检。

该 main 快照的 `time_parameterization.cpp` 已引用但仓库尚未包含 `tcp_speed_profile.hpp` 和 `tcp_speed_timing.hpp`。完整包构建需要先补齐原有 TCP 定时模块；本次未替换或删除它。

本次环境没有 ROS 2/MoveIt/Gazebo，未声称完成整包编译或 Gazebo A/B 验证。已直接编译运行候选优化 C++ 测试及原有代价回归测试；新增测试验证在相同解析任务位置下实际选择不同配置，并检查固定起点、裕度不退化、碰撞边拒绝、关节跳变、硬下限和无效 hinge 情形。
