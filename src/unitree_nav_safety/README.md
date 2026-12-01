# unitree_nav_safety

`unitree_nav_safety` 是宇树元包式导航栈的安全包，当前提供可供 topo nav 和后续独立安全监督器
复用的 `unitree_nav_safety_core` 纯 C++17 库，并提供 Task 12 的独立 `nav_safety_supervisor` ROS 节点。

## 当前范围

- 提供 Q/C/G/P/O/H 证据分类、安全状态和停车观察 phase 的基础枚举。
- 提供平面位姿 `PlanarPose` 与候选速度 `VelocityCommand` 基础类型。
- 提供闭区间 `[-pi, pi]` 的 `normalizeAngle(double)`；`+pi`、`-pi` 保持不变，`3pi` 映射为 `pi`，`-3pi` 映射为 `-pi`。
- 提供纯 C++ `StoppedTfDriftGuard`：对停车后的 odom/map single、保守时间窗口、
  net/cumulative motion 和 map-frame baseline innovation 进行检查，并输出 typed state、reason
  与 metrics。
- Guard 使用 `source_stamp_sec` 识别唯一 TF 样本、使用 `steady_stamp_sec` 计算 freshness、
  healthy hold 和观察超时；重复 source stamp 完全忽略，不能刷新 freshness。
- hard single/window/innovation 采用达到阈值即锁定，net/cumulative 最大允许值采用超过才锁定；
  stale、时间回退、非法配置/样本和观察超时均 fail-closed，锁存后只能显式 `reset()`。
- 提供 `ObstacleCloudHealth` 和四向矩形 ROI 点计数：front/rear/left/right 独立记录，重叠 ROI
  可以同时计数，非有限点忽略，计数饱和而不回绕。
- 提供 `RotationSweptRoiConfig` 和旋转扫掠 ROI 点计数：按矩形 footprint、旋转中心偏置、额外
  clearance margin 和高度范围形成保守环形净空；内切本体圆内的点不作为旋转净空障碍，外圈边界计入。
- 提供 `DirectionalCommandGate`：对候选 `vx/vy` 的实际正负方向检查对应 ROI，对角平移同时检查
  两个方向；配置了旋转 swept ROI 时，任何非零 `wz` 都检查 `rotation_count`。从未收到点云、
  frame/parse/time 无效、source/steady 过期、配置非法均输出完整零速度。
- gate 同时暴露 required/obstacle/unverified direction mask 和 typed reason。test 模式可记录未验证
  ROI，strict coverage 模式下未验证方向或未验证旋转 ROI fail-closed。
- 提供纯 C++ `SafetyCoordinator`：融合 Q/C/G/P/O/H 证据，输出 `SafetyStatusSnapshot` 与
  `SafetyEventRecord`；同一 category 的多个子证据只算一票，两个异源 suspect 或任一 hard 进入
  `FAULT_LOCKED` 并锁存，O 障碍会冻结 P，单帧 healthy 不会清除 fault latch。
- 提供纯 C++ `SupervisorGate`：消费 supervisor 侧快照，只有 `/cmd_vel_nav`、`/topo_nav/safety_status`、
  `/topo_nav/route_context` 和 `/localizer/quality` 全部新鲜、健康且 route/segment 一致时才透传候选速度；
  命令过期、topo nav 断流、quality 断流、route mismatch 或 status 自相矛盾均输出零速度。
- 提供 `nav_safety_supervisor` executable：订阅 `/cmd_vel_nav`、`/topo_nav/safety_status`、
  `/topo_nav/route_context` 和 `/localizer/quality`，发布最终 `/cmd_vel`。

Task 6 已由 `unitree_topo_nav::NavigationSession` 把 `StoppedTfDriftGuard` 接入每个 action/segment
控制循环；core 仍不依赖 ROS。Q 的 ROS adapter 当前位于 topo nav，Task 8 已通过 topo nav runtime
adapter 发布结构化 `NavigationSafetyStatus` / `SafetyEvent`；Task 12 已新增独立 `nav_safety_supervisor`，
但默认由 bringup 关闭，显式启动 bridge 时必须同时启动 supervisor。
Task 7A/7B 的平移方向门和旋转 swept ROI 已接入最终候选命令
发布前，但只能用于 bridge-off/test 代码验收：G1/Go2 镜像 ROI、旋转 footprint、传感器盲区和阈值均未实机标定，
不能宣称达到 production 安全基线。

## 依赖边界

`unitree_nav_safety_core` 不依赖 ROS 运行库，不链接 `rclcpp`、`tf2`、PCL、`PointCloud2` 或 action。所有输入输出均为普通 C++ enum、struct 和标量；ROS 消息转换和 topic 订阅发布只在 `nav_safety_supervisor` 这类 node adapter 中完成。

## StoppedTfDriftGuard API

```cpp
bool stoppedTfDriftConfigValid(const StoppedTfDriftConfig & config);

void begin(const StopObservationBaseline & baseline, double steady_stamp_sec);
void begin(
  const StopObservationBaseline & baseline,
  double baseline_steady_stamp_sec,
  double observation_begin_steady_stamp_sec);
void begin(
  const PlanarPose & segment_start,
  const PlanarPose & segment_target,
  const PlanarPose & map_body,
  const PlanarPose & odom_body,
  double source_stamp_sec,
  double steady_stamp_sec);
void observeSample(
  const PlanarPose & odom_body,
  const PlanarPose & map_body,
  double source_stamp_sec,
  double steady_stamp_sec);
StoppedTfDecision evaluate(double now_sec) const;
void reset();
```

`StopObservationBaseline::trigger_stamp_sec` 与 `source_stamp_sec` 属于 TF/source 时间域；
`begin()`、`observeSample()` 的 steady 参数和 `evaluate(now_sec)` 必须属于同一个单调时钟域。
三参数 `begin()` 用于运行时把“可信 baseline 样本时间”与“实际进入停车观察的时间”分离，
freshness 从前者计算，`observe_timeout` 从后者计算；原两参数重载保持二者相同。
Guard 的 recovery-ready 仅表示 C 证据满足；Task 6 的 topo `NavigationSession` 还会检查
Q/G/O/H、route/segment 和当前位置，且恢复 transition tick 保持零速。

头文件内默认阈值只用于当前单元测试与后续 bridge-off 标定起点，不代表 production 已验证参数。
recovery/window 阈值必须严格小于对应 hard 阈值，且观察总超时必须大于 healthy hold。

## 点云健康与方向门 API

```cpp
void countObstaclePoint(
  const DirectionalObstacleRoiConfig & config,
  double x, double y, double z,
  ObstacleCloudHealth & health);

DirectionalGateDecision DirectionalCommandGate::evaluate(
  const VelocityCommand & command,
  const ObstacleCloudHealth & health,
  double now_source_stamp_sec,
  double now_steady_stamp_sec) const;

void countRotationSweptObstaclePoint(
  const RotationSweptRoiConfig & config,
  double x, double y, double z,
  ObstacleCloudHealth & health);
```

`ObstacleCloudHealth` 保存 source/header stamp 和 callback receipt steady stamp；两者任一过期或时间
回退都禁止非零平移。重复 source stamp 不能刷新 steady freshness。PointCloud2 frame、字段和字节布局
验证属于 topo nav 的 ROS adapter，core 只消费已经转换成普通 struct 的快照。

纯零命令不依赖点云。若构造 gate 时没有提供 `RotationSweptRoiConfig`，非零 `wz` 会保留旧的
`rotation_unchecked=true` 标记；topo nav Task 7B 运行接线会提供旋转配置，因此纯旋转和
平移加旋转组合命令都会要求新鲜、有效、未阻挡的点云证据。

## nav_safety_supervisor

默认 topic：

```text
订阅 /cmd_vel_nav                  geometry_msgs/msg/Twist
订阅 /topo_nav/safety_status       unitree_navigation_msgs/msg/NavigationSafetyStatus
订阅 /topo_nav/route_context       unitree_navigation_msgs/msg/RouteContext
订阅 /localizer/quality            unitree_navigation_msgs/msg/LocalizationQuality
发布 /cmd_vel                      geometry_msgs/msg/Twist
```

关键参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `cmd_vel_nav_topic` | `/cmd_vel_nav` | topo nav 发布的 supervisor 前置候选速度。 |
| `cmd_vel_topic` | `/cmd_vel` | supervisor 门控后的最终速度，供 `unitree_cmd_vel_bridge` 订阅。 |
| `command_stale_timeout_sec` | `0.5` | 候选速度断流后输出零速度。 |
| `safety_status_stale_timeout_sec` | `0.5` | safety status 断流后输出零速度。 |
| `route_context_stale_timeout_sec` | `1.0` | route context 断流后输出零速度。 |
| `quality_stale_timeout_sec` | `2.5` | tracking quality 断流后输出零速度。 |

supervisor 不读取 topology JSON、不规划路径、不调用宇树 SDK。它只验证证据和拦截速度；若 topo nav
持续发布错误非零命令、进程崩溃导致命令断流、route/segment 与 status 不匹配或 quality/status 过期，最终
`/cmd_vel` 都保持零速度。

## 构建与测试

```bash
cd /home/lsu/test_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select unitree_nav_safety --cmake-args -DCMAKE_BUILD_TYPE=Debug
ctest --test-dir build/unitree_nav_safety --output-on-failure
```

当前共 8 个 CTest target，其中 supervisor launch test 只使用 `/task12/*` 隔离 topic，不启动 bridge。
上述验证不包含 Foxy、真实 PointCloud2 回放、故障注入或实机运动。
