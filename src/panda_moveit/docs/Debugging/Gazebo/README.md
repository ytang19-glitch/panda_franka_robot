# FR3 调试：Gazebo 时钟话题与 Return Home 反馈超时

记录日期：2026-12-04。适用流程：ROS 2 Jazzy、Gazebo Sim、FR3 仿真实验。

**关键结论：Gazebo 的全局时钟取决于启动时已有的发布者；ROS 节点能否收到时钟，还取决于桥接和通信环境。** 先确认实际时钟来源，再桥接到 ROS 的 `/clock`。

## 1. 本次出现了什么

```text
Return Home failed: No fresh stable joint feedback
WARNING: topic [/clock] does not appear to be published yet
Could not determine the type for the passed topic

/joint_states header.stamp:
sec: 13093
nanosec: 869000000
（连续两条相同）
```

| 证据 | 能确认的内容 | 仍需检查 |
| --- | --- | --- |
| ROS CLI 未发现 `/clock` | 当前诊断终端没有发现该 ROS 话题 | 桥接是否运行、ROS 域和发现配置是否一致 |
| 两条关节时间戳相同 | 这两条样本没有显示时间推进 | 持续观察；仅两条样本不足以证明 Gazebo 暂停 |
| 最后速度为 0 rad/s | 最后接受的样本表示关节静止 | 数据是否持续更新、时间戳是否有效 |
| Home 最大偏差约 0.229 rad | 当前姿态与 Home 不同 | 起始反馈检查允许不在 Home；先处理反馈 |
| `A message was lost` | CLI 报告过消息丢失 | 单次丢失不足以确定本次根因 |

**本次尚未提供 Gazebo 话题列表和修复后的输出。世界时钟回退是待验证的原因之一，恢复结果尚未验证。**

## 2. 为什么有时只有世界时钟

准确的话题格式是 **`/world/<world_name>/clock`**，例如 `/world/empty/clock`；世界名应从实际运行的话题确定。

| 通信侧 | 话题 | 用途 |
| --- | --- | --- |
| Gazebo Transport | `/world/empty/clock` | 指定世界的时钟 |
| Gazebo Transport | `/clock` | 可选的全局时钟 |
| ROS 2 | `/clock` | `use_sim_time=true` 节点使用的仿真时钟 |

Gazebo Transport 和 ROS 2 是不同的通信系统；同名话题需要桥接才能交换数据。

官方说明和 Gazebo `gz-sim8` 源码表明：世界会创建自己的时钟发布者；启动运行时检查 Gazebo Transport 的全局 `/clock`。若发现已有发布者，就不再创建本世界的全局时钟发布者，以避免多个世界争用全局时钟。[1][2]

```mermaid
flowchart TD
    A["启动时检查 Gazebo Transport /clock"] --> B{"已有发布者？"}
    B -->|没有| C["发布世界时钟和全局时钟"]
    B -->|已有| D["本世界只发布世界时钟"]
    C --> E["选择一个实际来源桥接到 ROS /clock"]
    D --> E
```

因此，启动顺序和残留进程可能改变结果。可检查的候选包括：

- 另一个仍在运行的 Gazebo 仿真或另一个世界。
- 向 Gazebo 发布 `/clock` 的程序。
- 双向时钟桥接：它可能先在 Gazebo 侧注册发布者，影响上述检查。官方建议使用 **Gazebo → ROS 单向时钟桥接**。[1]

这些是机制解释和排查方向，不能直接当成本次已确认的根因。单纯订阅时钟的程序不会因此成为发布者。

`ROS_DOMAIN_ID` 管理 ROS 侧通信；Gazebo Transport 使用自己的分区机制。诊断终端与 Gazebo、桥接进程的 `GZ_PARTITION` 也应一致，不能只检查 ROS 域。[4]

## 3. 为什么 Return Home 会失败

`return_home` 设置了 `use_sim_time=true`，其节点时间依赖 ROS 的 `/clock`。未收到初始化时钟时，ROS 时间可能为 0；停止接收时也不会自动按电脑时间外推。[3]

记录时的 [return_home.cpp](../../../src/execution/return_home.cpp) 在发送回零轨迹前检查：

| 条件 | 源码要求 |
| --- | --- |
| 数据完整 | 七个 FR3 关节都有有限的位置和速度，且时间戳为正 |
| 本地接收新鲜度 | 距离接收最后有效消息不超过 500 ms（单调时钟） |
| 仿真时间一致性 | 节点时间减关节时间戳在 −10 ms 到 500 ms 之间 |
| 静止条件 | 最大关节速度不超过 0.01 rad/s |
| 持续有效反馈 | 至少五个不同的递增时间戳，覆盖至少 0.2 s 仿真时间 |
| 等待期限 | 8 s（单调时钟） |

缺少时钟、时间不推进或反馈时间不同步，都可能让检查超时。此错误发生在该次 Home 轨迹发送之前。

## 4. 按顺序诊断

在诊断终端加载与 T1 相同的环境：

```bash
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws_jazzy/install/setup.bash
source ~/panda_franka_robot/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
cd ~/panda_franka_robot
```

### A. 确认仿真及两侧话题

保持 T1 运行，确认 Gazebo 已点击 ▶ 播放。逐条执行：

```bash
printenv GZ_PARTITION
gz topic -l | rg '(^/clock$|^/world/.*/clock$)'
ros2 topic info /clock --verbose
ros2 topic info /joint_states --verbose
```

未设置 `GZ_PARTITION` 时通常使用默认分区；不必为本次诊断单独更改它。若已有自定义值，确保 Gazebo、桥接和诊断终端一致。

### B. 验证 Gazebo 真正输出的时间

仅检查列表中实际存在的话题。以下世界名 `empty` 必须与实际列表一致：

```bash
gz topic -e -t /world/empty/clock
```

观察消息的 **`sim` 字段**是否推进，随后 Ctrl+C。如果列表也包含全局时钟，再检查：

```bash
gz topic -e -t /clock
```

话题被发现或有消息，并不等于仿真时间推进；暂停时应重点比较 `sim`，而不是 `real` 或 `system`。

### C. 对照结果定位

| 观察结果 | 下一步 |
| --- | --- |
| Gazebo 世界时钟推进，ROS 无时钟 | 检查桥接源话题、桥接进程的 ROS 域及发现配置 |
| 世界时钟推进，全局 Gazebo 时钟没有有效数据 | 将该世界时钟单向桥接到 ROS `/clock` |
| 世界时钟的仿真时间不推进 | 先恢复仿真运行，检查 T1；桥接不能让仿真自动推进 |
| ROS 时钟推进，关节时间戳持续不变 | 检查关节状态发布者、控制器和重复发布源 |
| 两侧时间正常，Return Home 仍失败 | 检查七关节数据、速度、延迟及本地安装版本的反馈检查 |

## 5. 修复桥接：选择一个来源

先检查现有桥接。若已有健康的 ROS 时钟发布者，不再启动第二个。以下两种配置选一种；替换手动启动的旧桥接时，先在其终端 Ctrl+C。由 T1 管理的桥接，应在后续重启配置中替换。

### 方案 A：Gazebo 全局时钟有有效数据

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

### 方案 B：使用实际世界时钟

下面假设已确认 `/world/empty/clock` 的仿真时间推进：

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/world/empty/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  --ros-args -r /world/empty/clock:=/clock
```

| 参数 | 含义 |
| --- | --- |
| `/world/empty/clock` | Gazebo 侧实际时钟来源 |
| `rosgraph_msgs/msg/Clock` | ROS 消息类型 |
| `gz.msgs.Clock` | Gazebo 消息类型 |
| ROS 类型后的 `[` | Gazebo → ROS 单向桥接 |
| `-r /world/empty/clock:=/clock` | ROS 侧输出改名为标准 `/clock` |

保留命令中的引号。恢复后的同一 ROS 域应使用一个明确的仿真时钟来源。

### 后续启动配置示例

当前 [FR3 Gazebo 启动文件](../../../../fr3_sim_bringup/launch/fr3_gazebo.launch.py) 使用全局 `/clock` 作为来源。若确认该实验应使用世界 `empty`，可将原时钟桥接节点替换为以下配置；世界名不同则同步修改：

```python
Node(
    package="ros_gz_bridge",
    executable="parameter_bridge",
    arguments=[
        "/world/empty/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
    ],
    remappings=[("/world/empty/clock", "/clock")],
    output="screen",
),
```

这是后续配置示例，尚未在本机运行验证。不要同时保留另一条相同用途的时钟桥接。

## 6. 验证恢复后再预览 Home

桥接终端保持运行。在另一个已加载相同环境的终端逐条执行，连续观察后用 Ctrl+C 结束：

```bash
ros2 topic echo /clock rosgraph_msgs/msg/Clock --field clock
```

```bash
ros2 topic echo /joint_states sensor_msgs/msg/JointState --field header.stamp
```

两边时间应持续推进且接近。随后检查：

```bash
ros2 topic info /clock --verbose
ros2 param get /move_group use_sim_time
ros2 param get /controller_manager use_sim_time
ros2 control list_controllers
```

本实验预期 `use_sim_time=true`，且 `joint_state_broadcaster` 和 `fr3_arm_controller` 为 active。确认上一条运动已结束，再运行规划预览：

```bash
ros2 launch panda_moveit return_home.launch.py execute:=false
```

看到 `HOME PLAN READY` 或 `HOME ALREADY REACHED`，才说明该次运行通过了前置反馈检查。预览不会执行回零。

| 本次复查项目 | 结果 |
| --- | --- |
| Gazebo 实际世界时钟路径及递增输出 | 待记录 |
| ROS 时钟发布者及递增输出 | 待记录 |
| 关节时间戳、控制器状态 | 待记录 |
| Home 预览通过 | 待记录 |

## 参考资料

1. [ros_gz_bridge：Jazzy 时钟说明与桥接配置](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md)
2. [Gazebo gz-sim8：SimulationRunner 时钟发布者检查](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/SimulationRunner.cc#L847)
3. [ROS 2 Clock and Time：ROS 时间来源及初始化行为](https://design.ros2.org/articles/clock_and_time.html)
4. [Gazebo Transport：GZ_PARTITION 环境变量](https://gazebosim.org/api/transport/13/envvars.html)

源码机制核对分支为 `gz-sim8`；用户本机的 Gazebo 具体版本尚未提供。项目源码核对基于 `9d94c1f229b94dc229546de7775b0b2da848c88c`。
