# FR3：Gazebo 时钟与 Home 超时

**现象：** ROS 未发现 `/clock`，`return_home` 报 `No fresh stable joint feedback`。

## 1. 原因图

![Gazebo 时钟选择与 ROS 桥接](figures/clock_debugging.svg)

*图 1：上半部分解释时钟话题选择；下半部分展示世界时钟的单向桥接。*

Gazebo 启动时若发现 **Gazebo Transport 的 `/clock` 已有发布者**，本世界就只发布 `/world/<世界名>/clock`。其他仿真或双向桥接可能影响这个检查。

ROS 的 `/clock` 需要桥接。`return_home` 使用仿真时间；缺少时钟或反馈过期会使前置检查超时。**本次具体根因和修复结果仍待验证。**

## 2. 检查

在已加载[统一环境](../README.md#0-environment--workspace-b)的诊断终端操作，保持 T1 运行、Gazebo ▶ 播放；Gazebo、桥接和诊断终端的 `GZ_PARTITION` 应一致。

```bash
export ROS_DOMAIN_ID=10
gz topic -l | rg '(^/clock$|^/world/.*/clock$)'
ros2 topic info /clock --verbose
```

以下用世界 `empty` 举例，先确认它与实际话题一致：

```bash
gz topic -e -t /world/empty/clock
```

观察 **`sim` 时间是否推进**，然后 Ctrl+C。

| 观察 | 处理 |
| --- | --- |
| Gazebo 时钟不推进 | 检查仿真是否暂停或卡住 |
| 世界时钟推进，ROS 无时钟 | 检查桥接来源、ROS 域和发现配置 |
| ROS 时钟推进，关节时间戳持续不变 | 检查关节状态发布者和控制器 |

两条相同时间戳不足以证明仿真暂停；话题存在也不代表时间推进。

## 3. 修复：选择一个时钟来源

先替换旧时钟桥接；下列两种方式选一种。手动桥接可在原终端 Ctrl+C；由 T1 管理的桥接应在其启动配置中替换。

**A — Gazebo 全局 `/clock` 有有效数据：**

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

**B — 已确认世界时钟 `/world/empty/clock` 正常：**

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/world/empty/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  --ros-args -r /world/empty/clock:=/clock
```

`[` 表示 **Gazebo → ROS**；`-r` 将 ROS 输出改名为 `/clock`。保留引号，并保持一个明确的 ROS 仿真时钟来源。

## 4. 验证 Home

桥接保持运行，在另一终端逐条检查；每条连续观察后 Ctrl+C：

```bash
ros2 topic echo /clock rosgraph_msgs/msg/Clock --field clock
```

```bash
ros2 topic echo /joint_states sensor_msgs/msg/JointState --field header.stamp
```

两边时间应推进且接近。确认上一条运动结束，再运行规划预览：

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

预期看到 `HOME PLAN READY` 或 `HOME ALREADY REACHED`。预览不会执行回零；检查仍失败时，核对[反馈条件](../../../src/execution/return_home.cpp)：8 s 内获得新鲜、静止且时间一致的连续样本。

参考：[Gazebo 桥接](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md) · [时钟选择源码（gz-sim8）](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/SimulationRunner.cc#L847) · [ROS 时间](https://design.ros2.org/articles/clock_and_time.html) · [Gazebo 分区](https://gazebosim.org/api/transport/13/envvars.html)。
