# unitree_topo_nav

`unitree_topo_nav` 是本工作区的 C++ ROS 2 拓扑导航执行层。它读取当前地图的
`topology.json`，在拓扑边上规划节点序列，基于 `map -> body` TF 做逐段直线跟踪，
发布 supervisor 前置速度 `/cmd_vel_nav`；Task 12 的 `nav_safety_supervisor` 再门控并发布最终
`/cmd_vel`，`unitree_cmd_vel_bridge` 把最终速度转换为 G1 或 Go2 的运动请求。

它替代 Nav2 的执行职责，但不替代建图、重定位或宇树 SDK。

```text
FAST-LIO2: odom -> lidar -> body
localizer: map -> odom
                 ↓
          map -> body
                 ↓
     unitree_topo_nav
  拓扑规划 + Q/C NavigationSession + SafetyCoordinator 事件 + 段控制 + 平移/旋转停障
                 ↓ /cmd_vel_nav
     nav_safety_supervisor
                 ↓ /cmd_vel
  unitree_cmd_vel_bridge
                 ↓ /api/sport/request
              Unitree G1
```

## 1. 职责边界

### 本包负责

- 加载、校验和按 service 重载当前地图的 `topology.json`。
- 从当前三维位姿收集距离阈值内的拓扑边，为每个投影点虚拟拆边并规划；排除无路径/逆向候选后，按接入距离、航向和路径权重选择预计耗时最小的起始边。
- 按相邻节点形成的直线段逐段前进；沿边阶段默认不横移，进入目标点精调后可同时输出前后、左右和旋转速度。
- 通过 `PoseProvider` 先冻结最新 `map -> body` source stamp，再在同一 stamp 查询
  `odom -> body`，为 C guard 提供一致、去重、双时钟 freshness 的 TF 样本。安全核心仍使用平面
  `PlanarPose`，但 adapter 会从同一冻结样本单独保留 `map -> body z`，供三维最近边投影和距离检查使用。
- `TfJumpGuard` 区分短样本间隔内的超物理速率与长 sample gap；长 gap 返回
  `kSampleGap` 并重建 baseline，不再把间隔内累计运动判为单样本 jump。
- 以 reliable、KeepLast 10 消费 `/localizer/quality`，按严格递增 sequence、steady freshness 和
  accepted/state/连续计数交叉检查，在最终非零速度发布前执行 fail-closed Q gate。
- 每个 action/segment 使用无 ROS `NavigationSession` 融合 Q/C/G/O/H：可恢复 Q 或 C suspect
  进入 `PROTECTIVE_STOP` 并保持 action active；hard、必要输入失效或观察超时进入
  `FAULT_LOCKED` 并 abort；cancel 在所有 phase 优先。
- 通过 `SafetyRuntimeAdapter` 把 Q/C/G/P/O/H 证据提交给无 ROS `SafetyCoordinator`，发布
  `/topo_nav/safety_status` 和 `/topo_nav/safety_event`；hard 或异源两票锁定会零速并失败，O 障碍
  只进入停障等待且冻结 P，不清除定位锁定。
- 为每个 action 分配单调 `route_id`，为真实拓扑段发布 `/topo_nav/route_context`；当前仅作为未来
  local planner 的上下文，实际速度仍由 fallback `SegmentController` 产生。
- 在从静止切换为前进时发送一次短时起步速度，成功前进 5 cm 或到达 1 s 后交回普通比例控制。
- 校验 `body` 点云的 frame、字段/字节布局、双时钟 freshness，并按最终候选速度检查
  front/rear/left/right 平移 ROI 与旋转 swept ROI，执行停障等待。
- 发布 `/cmd_vel_nav`，提供 action 和 service；最终 `/cmd_vel` 由 `nav_safety_supervisor` 发布。

### 本包不负责

- FAST-LIO2、PGO、HBA、地图生成和 ICP 重定位。
- Nav2 costmap、栅格重规划、绕障或曲线轨迹回放。
- 宇树 SDK/FSM/步态切换；速度桥是唯一的机器人 SDK 边界。
- 上层多任务业务编排；当前 action 接收一个目标节点。

## 2. 运行前提与安全边界

1. `localizer` 已锁定，且 `/localizer/quality` 已有新鲜、有效的 tracking 证据。localizer 主要
   发布 `map -> odom`，系统结合 FAST-LIO 的 `odom -> body` 得到稳定的 `map -> body`。
2. 当前 `topology.json` 必须属于已加载 PCD 地图，节点坐标与 `map` 一致。
3. Task 7A/7B/12 只允许 bridge-off/test 验收；未获用户明确允许前，不启动 `unitree_cmd_vel_bridge`。
4. 当前旋转 `wz` 已接入 swept ROI 代码路径，但 footprint、旋转中心、传感器盲区和点数阈值仍未实机标定；
   真实点云标定、故障注入和实机验收完成前，不得把本实现用于 production 或无人值守自主运动。
5. 本包不会绕障；方向 ROI 被阻挡时整条候选命令置零，不保留对角命令的另一个分量。
6. Task 6 已接入 Q+C 统一停车 phase。两条 accepted 只允许进入 `RECOVERY_CHECK`；还必须满足
   stopped C guard、原 segment/目标圆 G、O clear、必要输入 H fresh，才以零速 transition tick
   重置 guard/boost/控制计时，并从当前位姿继续同一 action/segment，不重新吸附或 Dijkstra。

检查命令：

```bash
source /opt/ros/humble/setup.bash
source /home/lsu/test_ws/install/setup.bash

ros2 topic info -v /cmd_vel_nav
ros2 topic info -v /cmd_vel
ros2 node list | grep -E 'localizer|topo|cmd_vel'
ros2 run tf2_ros tf2_echo map body
ros2 run tf2_ros tf2_echo odom body
```

## 3. 拓扑数据和规划

每张地图维护独立文件：

```text
src/unitree-b2-slam-web/maps/<map_name>/topology.json
```

最小示例：

```json
{
  "map_name": "lab_01",
  "nodes": [
    {"name": "p1", "x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "p2", "x": 2.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
  ],
  "edges": [
    {
      "name": "p1_to_p2",
      "start_node": "p1",
      "end_node": "p2",
      "weight": 2.0,
      "bidirectional": true,
      "obstacle_policy": "stop_wait",
      "gait": "normal"
    }
  ],
  "tasks": []
}
```

- `weight` 决定 Dijkstra 路径代价；缺省或非正时由节点三维欧氏距离补全。
- `bidirectional=true` 允许反向规划。注意：节点 `yaw` 是一个固定终点朝向；反向进入该节点时，它可能与驶入方向相差接近 π，最终点会按记录 yaw 原地转向。这是数据语义，不是规划器随机转向。
- `speed` 会被读取以兼容拓扑格式，但当前第一版控制器尚未按边级 `speed` 限速；实际速度由 YAML 控制。
- 中间节点不使用节点记录 `yaw`，而对齐“中间节点 -> 下一节点”的方位；最终目标才对齐节点记录 yaw。

## 4. action、service 和 topic

### Action

`/navigate_to_node`，类型 `unitree_navigation_msgs/action/NavigateToNode`：

```text
# Goal
string target_node
bool loop                  # 当前实现保留接口字段，尚未使用

# Result
bool success
string message
string[] planned_nodes

# Feedback
string state
string current_node
string target_node
float32 distance_remaining
uint32 obstacle_wait_count
```

单点 action 示例：

```bash
ros2 action send_goal /navigate_to_node \
  unitree_navigation_msgs/action/NavigateToNode \
  "{target_node: 'p2', loop: false}" --feedback
```

常见 `state`：

| 状态 | 含义 |
|---|---|
| `planned` | 已完成拓扑规划。 |
| `moving` | 正在按直线段跟踪。 |
| `fine_adjusting_position` / `coarse_adjusting_position` | 已进入目标点附近，正在对准位置。`coarse_*` 当前主要是反馈标签。 |
| `fine_adjusting_yaw` / `coarse_adjusting_yaw` | 位置满足要求，正在原地对齐 yaw。 |
| `aligning_next_segment` | 中间节点已到位，正在对齐下一条边方向。 |
| `blocked_waiting` | 当前候选平移方向的 ROI 有障碍，持续发布零速度等待。 |
| `obstacle_sensor_invalid` | 点云缺失、frame/parse/time/配置无效或 strict coverage 不完整，action 以 `SAFETY_OBSTACLE_SENSOR_INVALID` 失败。 |
| `command_invalid` | controller 产生非有限候选速度，action 以 `SAFETY_COMMAND_INVALID` 失败。 |
| `SAFETY_PROTECTIVE_STOP` | 单个可恢复 Q 或 C suspect；持续零速，action 保持 active。 |
| `SAFETY_RECOVERY_WAITING_Q` | stopped C 尚未 ready，或 Q 尚未 normal/recovery-eligible。 |
| `SAFETY_RECOVERY_WAITING_G` | 当前 pose 已离开原 segment 和目标节点容忍圆，保持零速。 |
| `SAFETY_RECOVERY_WAITING_O` | 恢复检查时对应方向仍有障碍，保持零速。 |
| `SAFETY_RECOVERY_COMMIT_Q` | Q/C/G/O/H 已通过，正在按最新 sequence 原子提交 Q 恢复；本 tick 仍为零速。 |
| `SAFETY_RECOVERY_TRANSITION` | Level 1 已通过，重置 TF guard、boost 和控制计时；下一 tick 才允许非零速度。 |
| `SAFETY_LOCALIZATION_QUALITY_HARD` | Q hard 或锁存 provenance；进入 `FAULT_LOCKED` 并 abort。 |
| `SAFETY_TF_HARD` / `SAFETY_STOPPED_TF_FAULT` | TF hard、缺失/过期、停车累计运动超限或观察超时；进入 `FAULT_LOCKED` 并 abort。 |
| `SAFETY_INDEPENDENT_Q_C_VOTES` | Q 与 C 两个异源 suspect 同时成立；按两票规则锁定并 abort。 |

### Service

| 名称 | 类型 | 用途 |
|---|---|---|
| `/topo_nav/set_topology_file` | `SetTopologyFile` | 切换或重载地图对应的拓扑 JSON；存在 active/reserved action goal 时拒绝切换并发布零速度。 |
| `/topo_nav/plan_path` | `PlanPath` | 只规划节点序列，不发布速度。 |
| `/topo_nav/record_waypoint` | `RecordWaypoint` | 从当前 `map -> body` 记录拓扑点，可选连接边。 |

只规划示例：

```bash
ros2 service call /topo_nav/plan_path unitree_topo_nav/srv/PlanPath \
  "{start_node: '', target_node: 'p3'}"
```

复合拓扑的跨图编排由 Web/FastAPI 完成：先导航到当前地图共同点，等待 action 成功并停车，再完成
localizer 重定位质量恢复，最后调用 `/topo_nav/set_topology_file` 切到目标地图拓扑。该 service 的
active-goal 拒绝规则保证 topology store 不会在控制线程仍使用旧路径时被替换；它不读取复合拓扑 JSON，
仍只加载当前 component map 的原始 `topology.json`。

### Topic 与 TF

| 方向 | 名称 | 说明 |
|---|---|---|
| 发布 | `/cmd_vel_nav` (`geometry_msgs/msg/Twist`) | supervisor 前置候选速度；沿边阶段使用 `linear.x` 和 `angular.z`，末端点位精调可同时使用 `linear.x`、`linear.y` 和 `angular.z`。 |
| 订阅 | `/localizer/quality` (`unitree_navigation_msgs/msg/LocalizationQuality`) | reliable、KeepLast 10；tracking 作为运动证据，relocalize 只建立 epoch 边界并停车；freshness 只使用 adapter 锁内采样的 steady clock。 |
| 订阅 | `/fastlio2/body_cloud` (`sensor_msgs/msg/PointCloud2`) | 平移 ROI 与旋转 swept ROI 停障输入，`frame_id` 必须与 `body_frame` 完全一致。 |
| 发布 | `/topo_nav/safety_status` (`unitree_navigation_msgs/msg/NavigationSafetyStatus`) | Task 8 结构化安全状态，包含 global state、phase、Q/C/G/P/O/H、fault code 和 route/segment。 |
| 发布 | `/topo_nav/safety_event` (`unitree_navigation_msgs/msg/SafetyEvent`) | 只在状态触发或 Level 1 恢复事件时发布，包含触发 category/level、质量 sequence 和 C metrics。 |
| 发布 | `/topo_nav/route_context` (`unitree_navigation_msgs/msg/RouteContext`) | Task 9A 当前拓扑 route/segment 上下文；真实 segment 从 1 开始，preflight 只体现在 safety status 的 segment 0。 |
| 查询 | `map -> body` | 最新全局控制位姿；导航控制会冻结其 source stamp。 |
| 查询 | `odom -> body` | 以冻结的 `map -> body` stamp 精确查询，供起步确认和 C guard 使用。 |

## 5. 执行状态机

```text
接收目标
  -> Q/C/O/H 零速 preflight
  -> 读取同 source stamp 的 map -> body / odom -> body
  -> 按 map -> body 的 x/y/z 收集 max_start_edge_distance 范围内的有限拓扑边
  -> 范围内无边：零速并失败
  -> 为每条候选边在内存中以投影点 P 虚拟拆边，保留原边方向和比例权重
  -> 分别从 P 规划到目标，排除无路径或单向逆行候选
  -> 使用已有 max_vx/max_wz 比较接入距离、航向误差和路径权重对应的预计耗时
  -> 选择代价最小的候选；同分按 topology JSON 边顺序稳定选择并锁定到 action 结束
  -> 所有候选均无路径：在接入运动前零速失败
  -> 当前位置到 P 超过 line_follow_position_tolerance 时，先沿接入段驶向 P
  -> 进入该接入范围即完成接边，不在 P 使用 precise/coarse 位置或航向精调
  -> 执行 P 到第一规划节点；航向误差超过 heading_align_tolerance 时原地旋转，进入阈值后立即前进并继续用 wz 纠偏
  -> 投影落在端点时直接复用该端点，因此位于端点时直接进入上述首段航向门控
  -> 对每条拓扑边：
       创建固定 segment 的 NavigationSession
       -> NORMAL：对齐初始朝向
       -> 起步脉冲
       -> 直线段跟踪
       -> 目标点位置精调
       -> 中间点：对齐下一边 / 最终点：对齐记录 yaw
       -> Q/C suspect：STOP_OBSERVE -> RECOVERY_CHECK -> 零速 transition
  -> 成功或失败，发布零速度
```

每个控制周期先检查 cancel，再读取一致 TF、Q 和 O 快照，由 `NavigationSession` 先做一次安全
决策；包含 boost 的最终候选速度在 `publishTwist()` 前会再次采样 TF/Q/O 并二次 tick。软停、
恢复检查和 transition tick 均显式返回全零命令；callback 只更新快照，不跨线程直接发布速度。

### 5.1 起步脉冲机制

部分机器狗从完全静止起步需要较高线速度，而已经稳定行走后可接受较低速度。
全局 `min_vx` 无法同时满足这两件事：把它设高会令末端也高速冲点；设低又可能无法起步。

本包使用独立起步状态：

```text
控制器首次请求正 linear.x
  -> 记录当前 odom -> body 平面位置
  -> 输出 start_boost_vx

累计平面位移 >= start_boost_confirm_distance_m
  -> 立即结束 boost，交回 SegmentController 比例速度

持续时间 >= start_boost_timeout_sec
  -> 结束 boost，交回 SegmentController 比例速度
```

默认值是 `0.36 m/s`、`1.0 s`、`0.05 m`。起步期不会修改控制器算出的
`angular.z`，因此仍会保持朝向纠偏。下列情况会 reset；下次再次从静止前进时可重新起步：

- 原地 yaw 对齐；
- 候选平移方向停障；
- `odom -> body` 候选跳变造成的安全暂停；
- action 取消、到点或失败；
- 当前直线控制因航向误差过大而停止前进。

超时不是 action 失败条件。1 秒后即使未累计到 5 cm，也会退出 boost，避免因为 TF 或运动观测异常永久保持高速；现场可结合 `/cmd_vel_nav`、最终 `/cmd_vel` 和 `odom -> body` 判断是否需要增加重试/失败策略。

### 5.2 直线段跟踪原理

设段起点为 `S`，目标节点为 `T`，当前 `map -> body` 平面位置为 `P`：

```text
line_yaw = atan2(T.y - S.y, T.x - S.x)
remaining = |T-S| - dot(P-S, T-S) / |T-S|
cross_track = ((P-S).x * (T-S).y - (P-S).y * (T-S).x) / |T-S|

desired_yaw = line_yaw + clamp(kp_y * cross_track,
                               -max_line_heading_correction,
                               +max_line_heading_correction)
yaw_error = wrap(desired_yaw - current_yaw)
wz = clamp(kp_yaw * yaw_error, -max_wz, +max_wz)
```

若 `abs(yaw_error) > heading_align_tolerance`，输出 `vx=0`，只转向；否则：

```text
vx = clamp_min_max(kp_x * remaining, min_vx, max_vx)
vy = 0
```

2026-09-14 起，沿边纠偏和进入线段时的原地航向对齐不再使用 `min_wz`：例如
`kp_yaw=2.0`、`yaw_error=0.01rad` 时，控制器输出 `0.02rad/s`，不会抬高到配置的
最小角速度。零长度线段或越过终点后的沿边位置回调也遵循这一规则。只有到点位置精调和
到点朝向精调使用原有 `min_wz`，包括禁用后退/横移时的位置精调分支。
本次不增加参数，不改变 `min_vx/min_vy`、`max_wz` 或节点层的起步 boost；boost 生效期间
仍可覆盖控制器输出。未限制 Go2W 的轮式角速度阈值，不能据此保证所有转弯都保持滑行。

这不是完整 PID 或 pure-pursuit：没有积分项、导数项、曲率前馈，也不会因为横向误差自动降低 `vx`。因此起步速度、巡航速度、末端速度和航向阈值必须保守配置。

### 5.3 到点与朝向策略

1. 距节点大于 `line_follow_position_tolerance`：按拓扑边直线跟踪。
2. 进入该范围后：直接以目标点为朝向做位置精调。
3. 位置进入 `precise_xy_tolerance` 或中间点的 `coarse_xy_tolerance` 后：原地调整 yaw。
4. 中间点 yaw 目标为下一条边方位，阈值为 `transit_heading_tolerance`。
5. 最终点 yaw 目标为节点记录 yaw，使用 `precise_yaw_tolerance`；超过 `final_adjust_timeout_sec` 后可按 `coarse_*` 兜底成功，否则失败并返回残余误差。

`fine_adjust_timeout_sec` 目前只影响 feedback 中 `fine_*`/`coarse_*` 的标识；它不会切换实际增益、速度或容差。不要误认为 10 秒后会自动降速。

### 5.4 Tracking quality 门

`LocalizationQualityAdapter` 只把 `MODE_TRACKING` 当作运动质量证据，但会记录所有更新
quality sequence。更新的 `MODE_RELOCALIZE` 建立 epoch 边界、清空本地连续计数/恢复累积并
立即停车，但不刷新最后 tracking callback freshness。duplicate 完整忽略；低于 last-seen
sequence 立即 hard 并锁存。tracking sequence 出现 gap 表示中间 outcome 未知：首条 gap 证据
只做单消息契约校验并进入停车/恢复路径，不会直接放行；后续相邻 tracking 才恢复
producer counter/state 连续性校验。
更新但必要字段无效的 tracking 报告仍推进内部 last-seen anti-replay 边界，但会先清空
producer/local run 与恢复连续性再 hard 锁存；它不会覆盖最后有效 tracking snapshot，也不会
刷新 tracking freshness。

production `update()/evaluate()` 在持有 adapter 同一 mutex 后再采样
`std::chrono::steady_clock`，避免线程先采时后争锁造成虚假时间回退。显式时间注入只通过名称
带 `WithInjectedSteadyTimeForTest` 的测试 API 提供；node callback/control 不传 Q steady timestamp。
ROS `header.stamp/report_stamp` 只做格式和证据审计，不用于 freshness，所以 ROS time 前跳/
回跳不会延长或缩短 1.5/2.5 秒 steady 超时。

启动后只有新鲜、字段一致的 accepted/healthy 才允许非零速度。一次 rejected/SUSPECT 立即停车；
LOST、连续失败达到 hard 阈值、必要字段/config 无效、steady time 回退或 hard stale 都 hard
fail-closed。adapter 同时维护本地连续 accepted/rejected 计数；只有同一 epoch 内的相邻
tracking evidence 才要求相同 outcome 的 producer active counter 严格递增。该范围内 producer
计数停滞/倒退或 state/accepted/counter 转换矛盾 hard fail-closed。failure
hard 判断取本地观察与 producer 报告的保守结果。停车后只有本地连续 accepted、producer
`consecutive_successes` 均达到恢复阈值且最新 state 为 `HEALTHY`，才进入 recovery-required。
Task 6 只在 C/G/O/H 同时通过时，用预期 sequence 在 adapter mutex 内重新检查 freshness、hard
latch 和最新 sequence 后原子清除 soft stop；提交失败继续零速，hard latch 永不由 Level 1 清除。

### 5.5 TF 定位安全策略

`PoseProvider` 每个控制周期先查询最新 `map -> body`，冻结其 header/source stamp，再以该精确
stamp 查询 `odom -> body`。frame、stamp、数值、四元数、source/steady freshness、回退和重复样本
均 fail-closed；重复 source stamp 不刷新 freshness。两条链路含义不同：

- `odom -> body` 由 FAST-LIO2 局部里程计给出，用于判断 LIO/odom 是否可信。
- `map -> body = map -> odom * odom -> body`，由 localizer 的全局 `map -> odom` 修正叠加局部 odom 得到，用于实际导航控制。

NORMAL 先看单样本和 `tf_guard_window_sec` 窗口：

1. TF 缺失、过期、stamp 回退/不一致，或 `odom -> body` 达到 hard：立即全零、锁定并 abort。
2. `map -> body`/map 窗口或 map/odom mismatch 达到 suspect、但未到 hard：保存触发前最后可信
   baseline，进入 `STOP_OBSERVE`，当前 action 和 segment 保持不变。
3. 停车期间只累计唯一 TF 样本，检查 single/window、odom net/cumulative 和相对 baseline 的
   map-frame along/cross/yaw innovation；hard、断流或 `stopped_tf_observe_timeout_sec` 到期即锁定。
4. Q 与 C 两个异源 suspect 同时成立时按两票规则锁定；同一 C 内的多个指标不重复计票。
5. stopped C 达到 fresh sample 数和 healthy hold 后仍只进入 `RECOVERY_CHECK`，还要检查 Q/G/O/H。

Level 1 成功后从当前位姿继续原 segment，不吸附、不重跑 Dijkstra；`FAULT_LOCKED` 不自动清除。

## 6. 停障策略

Task 7A/7B 将点云回调和控制循环分开：ROS adapter 先把每帧 `/fastlio2/body_cloud` 转成不可变
`ObstacleCloudHealth` 快照，控制循环在最终候选速度发布前读取快照。

点云必须同时满足：

- `frame_id == body_frame`；
- x/y/z 均是唯一的 little-endian `FLOAT32` 字段，字段 offset、`point_step`、`row_step`、
  width/height 和 data 长度一致；
- header/source stamp 与 callback receipt steady stamp 都未超过
  `obstacle_cloud_stale_timeout_sec`；
- source/now 时钟未回退，重复 source stamp 没有刷新 steady freshness；
- ROI、本体宽度、余量和 `obstacle_min_points` 配置合法。

空云、错 frame、缺字段、错误 datatype/endian、畸形字节布局、过期或时间回退全部 fail-closed；
只要候选命令需要点云保护，action 就以 `SAFETY_OBSTACLE_SENSOR_INVALID` 失败。非有限控制命令使用
独立的 `SAFETY_COMMAND_INVALID`，不会误报为点云故障。

有效快照按候选方向检查：

```text
vx > 0 -> front       vx < 0 -> rear
vy > 0 -> left        vy < 0 -> right
对角平移 -> 同时检查对应两个方向
wz != 0 -> rotation swept ROI
```

任一所需 ROI 点数达到 `obstacle_min_points` 后视为障碍：

```text
检测到障碍
  -> 立即发布零速度
  -> 维持 obstacle_wait_sec 秒，同时继续检查取消、TF 和最新点云健康
  -> 障碍消失：重置等待次数并恢复导航（恢复前会重新触发起步 boost）
  -> 障碍仍存在：等待次数加 1
  -> wait_count > obstacle_max_wait_count：action 失败
```

这不是绕障。只要一个所需方向被阻挡，`vx/vy/wz` 整条候选命令都会置零；机器人不会因为障碍
自动保留另一平移分量、侧移、倒退、换边或重新规划。

有效横向 ROI 会至少覆盖：

```text
[-robot_body_width / 2 - obstacle_side_margin,
 +robot_body_width / 2 + obstacle_side_margin]
```

所以 front/rear 的配置横向范围小于这个最小安全走廊时不会缩窄实际检测范围；负数、NaN 本体
宽度或余量不会被夹成零，而是使平移门 fail-closed。

G1/Go2 当前四向矩形均是镜像 test 起点，`*_roi_verified=false`。test 模式允许 bridge-off 采集
覆盖数据，但会持续报告 unverified direction mask；`obstacle_require_verified_coverage=true` 时，
所需方向未验证会直接 fail-closed。手工把 verified 改成 true 不代表完成 production 标定。

Task 7B 新增矩形 footprint 的旋转 swept ROI。运行时按 `robot_body_length`、`robot_body_width`、
`rotation_center_x/y` 和 `rotation_clearance_margin` 计算绕旋转中心的保守环形净空：外半径取旋转中心
到 footprint 四角最大距离加 margin，内切本体圆内的点不作为旋转净空障碍，边界点计入。
纯旋转和“平移 + 旋转”组合命令都会检查 `rotation_count`；只要旋转或任一所需平移方向被阻挡，
`vx/vy/wz` 整条候选命令都会置零并进入同一 stop-wait 策略。

G1/Go2 当前 `obstacle_rotation_roi_verified=false`，`robot_body_length`、`robot_body_width`、旋转中心和余量仍是
bridge-off/test 初值；实机本体点过滤、遮挡、盲区和阈值标定完成前不能把该配置视为 production。

## 7. 全部 YAML 参数

配置文件：G1 使用 `config/topo_nav_g1.yaml`，Go2 使用 `config/topo_nav_go2.yaml`。launch 默认加载安装目录下同名文件；当前
`--symlink-install` 工作区会让安装配置链接到源码。已经运行的节点不会自动重载参数，修改后必须重启节点。

### 7.1 接口、坐标与 TF 安全

| 参数 | 默认 | 实际作用与调节影响 |
|---|---:|---|
| `topology_file` | `""` | 初始 JSON 路径；launch 参数或 `set_topology_file` 通常会覆盖。 |
| `cmd_vel_topic` | `/cmd_vel_nav` | supervisor 前置候选速度话题；最终 `/cmd_vel` 由 `nav_safety_supervisor` 发布。 |
| `robot_model` | `g1` | 当前用于标识和日志，不改变控制算法。 |
| `drive_mode` | `forward_only` | 当前只实现前进+原地转；其他值仅告警，不能启用横移。 |
| `body_frame` | `body` | 控制基体 TF child frame；必须与 LIO/localizer 一致。 |
| `map_frame` | `map` | 全局控制 frame；填错会无法导航或跟踪错误地图。 |
| `odom_frame` | `odom` | FAST-LIO 局部 frame；用于起步位移、LIO/odom 健康检查和 TF 安全窗口。 |
| `odom_body_translation_jump_m` | `0.35` | odom 单周期位移跳变门限；超过即 `SAFETY_ODOM_FAULT`。 |
| `odom_body_yaw_jump_rad` | `0.60` | odom 单周期 yaw 跳变门限；超过即 `SAFETY_ODOM_FAULT`。 |
| `map_body_translation_jump_m` | `0.35` | map 单周期位移跳变门限；odom 正常时超过即 `SAFETY_LOCALIZATION_JUMP`。 |
| `map_body_yaw_jump_rad` | `0.30` | map 单周期 yaw suspect 门限；达到 stopped hard 门限前进入停车观察。 |
| `tf_guard_window_sec` | `0.5` | 时间窗口长度；用于发现相邻帧没超限但一段时间内累计运动异常的慢漂/跳变。 |
| `odom_body_window_translation_m` | `1.0` | 窗口内 odom 位移上限；调小更敏感，误触发风险更高。 |
| `odom_body_window_yaw_rad` | `1.0` | 窗口内 odom yaw 上限。 |
| `map_body_window_translation_m` | `1.0` | 窗口内 map 位移上限；odom 正常时超过判为全局定位跳变。 |
| `map_body_window_yaw_rad` | `1.0` | 窗口内 map yaw 上限。 |
| `map_odom_window_translation_mismatch` | `0.5` | 同窗口 map/odom 位移量差异上限；超过判为两条定位链路不一致。 |
| `map_odom_window_yaw_mismatch_rad` | `0.5` | 同窗口 map/odom yaw 变化差异上限。 |
| `tf_lookup_timeout_sec` | `0.20` | 每次一致 TF 查询超时；失败立即 fail-closed。 |
| `tf_source_stale_timeout_sec` | `0.50` | TF source age 和重复 source 的 steady age 上限。 |
| `tf_source_future_tolerance_sec` | `0.05` | 允许 TF stamp 轻微超前于当前 ROS/sim 时间；A2 当前为 `0.1`。 |
| `stopped_tf_observe_window_sec` | `0.50` | 停车后 C single/window 统计窗口。 |
| `stopped_tf_observe_timeout_sec` | `5.00` | `STOP_OBSERVE` 总上限；达到即 `FAULT_LOCKED`，即使同 tick 刚满足 recovery 也以 timeout 优先。 |
| `stopped_tf_sample_stale_timeout_sec` | `0.50` | 停车期间相邻唯一 TF steady 间隔和最后样本 age 上限。 |
| `stopped_tf_healthy_hold_sec` | `1.50` | C recovery 指标必须连续健康的 steady 时长。 |
| `stopped_tf_minimum_fresh_samples` | `6` | C recovery 至少需要的唯一 TF 样本数。 |
| `stopped_tf_max_{odom,map}_window_{translation_m,yaw_rad}` | `0.05/0.10` | 停车窗口内允许的 odom/map 可恢复抖动。 |
| `stopped_tf_hard_odom_single_{translation_m,yaw_rad}` | `0.35/0.60` | odom 单样本 hard；达到即锁定。 |
| `stopped_tf_hard_map_single_{translation_m,yaw_rad}` | `1.00/0.60` | map 单样本 hard；达到即锁定。 |
| `stopped_tf_hard_{odom,map}_window_{translation_m,yaw_rad}` | `1.00` | 停车窗口 hard；达到即锁定。 |
| `stopped_tf_max_net_{translation_m,yaw_rad}` | `0.15/0.30` | 停车后 odom 相对 baseline 的净运动最大允许值。 |
| `stopped_tf_max_cumulative_{path_m,yaw_rad}` | `0.30/0.60` | 停车后 odom 累计运动最大允许值，移动后返回也不会抵消。 |
| `stopped_tf_max_recovery_{along, cross}_innovation_m` | `0.20/0.15` | map 相对 baseline+odom 预测的沿边/横边 recovery innovation 上限。 |
| `stopped_tf_max_recovery_yaw_innovation_rad` | `0.30` | recovery yaw innovation 上限；A2 当前为 `0.50`，必须严格小于 hard `0.60`。 |
| `stopped_tf_hard_{along,cross}_innovation_m` | `1.00/1.00` | along/cross innovation hard。 |
| `stopped_tf_hard_yaw_innovation_rad` | `0.60` | yaw innovation hard。 |
| `stopped_tf_use_map_body_evidence` | `false` | A2/G1/Go2 均显式关闭停车观察阶段的 map 运动和 map/odom innovation 判定，只以 odom 运动证据决定该阶段恢复或锁定。 |
| `route_recovery_tolerance_m` | `1.00` | Level 1 当前 pose 到原有限 segment 的最大距离；目标节点自身 tolerance 圆也可放行 G。 |
| `route_context_corridor_half_width` | `1.00` | `RouteContext.corridor_half_width` test 初值；仅发布上下文，当前不改变控制或安全判定。 |
| `route_context_absolute_max_deviation` | `2.00` | `RouteContext.absolute_max_deviation` test 初值；未来 local planner/supervisor 使用前仍需标定。 |
| `control_rate_hz` | `20.0` | 控制频率；调大更新更细但增加 TF/CPU 压力。 |
A2 室外 test profile 已同步 chen 实测参数，当前覆盖：
`odom_body_translation_jump_m=1.5`、`odom_body_yaw_jump_rad=1.0`、
`map_body_translation_jump_m=2.0`、`map_body_yaw_jump_rad=1.0`、
`odom_body_window_translation_m=1.2`、`map_body_window_translation_m=1.2`、
`map_odom_window_translation_mismatch=0.6`、`tf_source_stale_timeout_sec=3.0`、
`tf_source_future_tolerance_sec=0.1`、
`stopped_tf_observe_timeout_sec=10.0`、`stopped_tf_sample_stale_timeout_sec=3.0`、
`stopped_tf_max_odom_window_translation_m=0.30`、`stopped_tf_max_odom_window_yaw_rad=0.30`、
`stopped_tf_max_map_window_translation_m=0.25`、`stopped_tf_max_map_window_yaw_rad=0.20`、
`stopped_tf_hard_odom_single_translation_m=1.00`、`stopped_tf_hard_odom_single_yaw_rad=0.75`、
`stopped_tf_hard_odom_window_translation_m=1.50`、`stopped_tf_hard_odom_window_yaw_rad=1.00`、
`stopped_tf_max_net_translation_m=0.40`、`stopped_tf_max_net_yaw_rad=0.45`、
`stopped_tf_max_cumulative_path_m=1.0`、`stopped_tf_max_cumulative_yaw_rad=1.8`，并保持
`stopped_tf_use_map_body_evidence=false`。这些较宽阈值会减少正常运动、低频 TF 或局部抖动造成的误停，
同时也会推迟真实 TF/定位异常的停车或锁定时机，因此仍不代表 production 安全标定完成。

| `localization_quality_topic` | `/localizer/quality` | tracking quality 输入；空 topic 会因无必要证据 fail-closed。 |
| `localization_quality_stale_suspect_timeout_sec` | `1.5` | 严格递增 sequence 的 callback steady age 超过该值立即停车。 |
| `localization_quality_stale_hard_timeout_sec` | `2.5` | steady age 超过该值 hard；必须严格大于 suspect timeout。 |
| `localization_quality_suspect_consecutive_failures` | `1` | 连续 tracking 失败达到该值才进入 protective stop；取 adapter 本地计数与 producer `consecutive_failures` 的较大值，次数必须为正。A2 profile 当前为 `5`。 |
| `localization_quality_hard_consecutive_failures` | `2` | 连续失败达到该值 hard；次数必须为正。A2 profile 当前为 `5`，因此第 5 次连续失败会直接满足 hard。 |
| `localization_quality_recovery_consecutive_successes` | `2` | 停车后达到该 accepted 次数只进入 `RECOVERY_CHECK`，不直接放行。 |

### 7.2 到点、节点和起步

| 参数 | 默认 | 实际作用与调节影响 |
|---|---:|---|
| `goal_xy_tolerance` | `0.1` | 旧兼容默认；当前显式设置 `coarse_xy_tolerance` 时不参与实际到点。 |
| `goal_yaw_tolerance` | `0.1` | 旧兼容默认；当前显式设置 `coarse_yaw_tolerance` 时不参与实际到点。 |
| `line_follow_position_tolerance` | G1 `0.10` / Go2 `0.2` | 距目标小于该值时退出沿边跟踪、进入点位精调；调大更早精调。 |
| `precise_xy_tolerance` | `0.05` | 最终点立即成功的位置阈值；调小更精确但更容易受定位噪声影响。 |
| `precise_yaw_tolerance` | G1 `0.4` / Go2 `0.3` | 最终点立即成功的 yaw 阈值；调大减少末端转向。 |
| `coarse_xy_tolerance` | G1 `0.10` / Go2 `0.2` | 中间点成功阈值，也用于最终点精调期间的粗精度成功；调大过点更快但更粗。 |
| `coarse_yaw_tolerance` | G1 `0.60` / Go2 `0.75` | 最终点粗精度成功 yaw 阈值；0.75 rad 约 43°，过大会接受明显偏航。 |
| `final_relaxed_xy_tolerance` | G1 `0.20` / Go2 未设置 | 只用于最终点；精调超过 `fine_adjust_timeout_sec` 后，若启用则允许该位置误差内成功；负数或未设置表示禁用。 |
| `final_relaxed_yaw_tolerance` | G1 `0.75` / Go2 未设置 | 只用于最终点；精调超过 `fine_adjust_timeout_sec` 后，若启用则允许该 yaw 误差内成功。 |
| `transit_heading_tolerance` | `0.75` | 中间点进入下一段前允许的出边偏航；应明显小于 `heading_align_tolerance`，否则会带大偏航直接前进。 |
| `fine_adjust_timeout_sec` | `10.0` | 切换 feedback 标签，并作为最终点 `coarse_*` / `final_relaxed_*` 宽松成功窗口的开始时间；不改变控制增益或速度。 |
| `final_adjust_timeout_sec` | G1 `20.0` / Go2 `15.0` | 最终或中间精调最大时间；调大可能更久地调姿，调小更早成功或失败。 |
| `max_start_edge_distance` | `1.0` | 起点候选边的最大三维接入距离；使用有限线段投影且 z 参与楼层区分，范围内无有效边时在运动前失败，`<=0` 禁用距离限制。 |
| `min_waypoint_distance` | `1.0` | 录点时与已有节点的最小三维距离；调小允许更密节点。 |
| `start_boost_vx` | A2 `0.25` / G1、Go2 `0.40` | 从静止开始前进的短时线速度；会被 `max_vx` 限幅，建议等于可稳定起步的实机值。 |
| `start_boost_timeout_sec` | `0.3` | boost 最长持续时间；从原 1 秒缩短后，高起步速度持续距离更短，但克服静止死区的时间也更少。 |
| `start_boost_confirm_distance_m` | `0.05` | odom 位移达到该值即提前结束 boost；调小更早进入低速巡航，调大更保守。 |
| `start_boost_wz` | A2 `0.4` / G1、Go2 `0.85` | 从静止起转时的短时角速度；会被 `max_wz` 限幅，调大更容易起转但更冲。 |
| `start_yaw_boost_timeout_sec` | `0.3` | 起转 boost 最长持续时间；超时后回到当前阶段的比例控制，只有到点精调使用 `min_wz`。 |
| `start_yaw_boost_confirm_rad` | `1.047` | odom yaw 累计变化达到该值即提前结束起转 boost；1.047 rad 约 60°。 |

### 7.3 线速度、角速度和比例增益

| 参数 | 默认 | 实际作用与调节影响 |
|---|---:|---|
| `max_vx` | G1 `0.6` / Go2 `0.7` | 前进上限，也是 `start_boost_vx` 的硬上限；调大更快但更易走弧线和过冲。 |
| `max_vy` | G1 `0.6` / Go2 `0.25` | 末端点位精调的横移上限；沿边跟踪仍不直接输出 `vy`。 |
| `max_wz` | `0.9` | 角速度上限；调大转得快但更易摆动。 |
| `min_vx` | `0.2` | 已稳定行走后的最小前进速度；必须低于 `max_vx`，否则 `kp_x` 无法降速。 |
| `min_wz` | A2 `0.15` / G1 `0.3` / Go2 `0.20` | 仅到点位置/朝向精调的非零角速度下限；沿边纠偏及线段初始航向对齐不使用。末端抖动时可降低它。 |
| `allow_reverse` | `false` | 当前 `requested_vx` 始终为正，开关暂不产生实际倒车行为。 |
| `allow_strafe` | `false` | 当前没有横移速度生成，开关暂不产生实际横移行为。 |
| `kp_x` | `0.8` | `remaining_distance -> vx` 比例；调大更早达到 `max_vx`，调小更柔。 |
| `kp_y` | `0.8` | 横向偏差转目标航向修正；调大回线更快，也更易 S 形摆动。 |
| `kp_yaw` | `2.0` | 航向误差转 `wz`；沿边按比例计算并只受 `max_wz` 限幅。到点精调另受 `min_wz` 下限约束。 |
| `heading_align_tolerance` | `0.8` | 超过该偏航才停止前进；0.8 rad 约 46°，过大时会明显偏着走。 |
| `max_line_heading_correction` | `0.6` | 横向误差导致的航向修正上限；调大回线更激进，调小更平滑。 |

### 7.4 停障和对外名称

| 参数 | 默认 | 实际作用与调节影响 |
|---|---:|---|
| `obstacle_cloud_topic` | `/fastlio2/body_cloud` | 障碍点云输入；必须是 body 坐标。 |
| `obstacle_min_x/max_x` | `0.25/0.5` | front ROI 前后界；源码无 YAML 默认的 max 仍是兼容值 `0.9`。 |
| `obstacle_min_y/max_y` | `-0.35/0.35` | front ROI 左右界；运行时至少扩展到本体宽度加余量。 |
| `obstacle_min_z/max_z` | `-1.3/0.3` | 四向共用高度范围。 |
| `obstacle_rear_min_x/max_x` | `-0.5/-0.25` | rear 镜像 test ROI 的 x 范围。 |
| `obstacle_rear_min_y/max_y` | `-0.35/0.35` | rear 横向范围，同样至少覆盖本体宽度加余量。 |
| `obstacle_left_min_x/max_x` | `-0.5/0.5` | left test ROI 的 x 范围。 |
| `obstacle_left_min_y/max_y` | `0.25/0.5` | left test ROI 的正 y 范围。 |
| `obstacle_right_min_x/max_x` | `-0.5/0.5` | right test ROI 的 x 范围。 |
| `obstacle_right_min_y/max_y` | `-0.5/-0.25` | right test ROI 的负 y 范围。 |
| `robot_body_length` | `1.0` | 旋转 swept ROI 的 footprint 长度 test 初值；需按 G1/Go2 实测覆盖重新标定。 |
| `robot_body_width` | `0.6` | 机器人本体宽度，决定最小横向安全走廊。 |
| `rotation_center_x/y` | `0.0/0.0` | 旋转中心相对 body frame 原点的位置；偏置会改变 swept ROI 半径和中心。 |
| `rotation_clearance_margin` | `0.2` | 旋转 swept ROI 外扩余量；过小可能漏检贴身障碍，过大容易误停。 |
| `obstacle_side_margin` | `0.2` | 两侧额外余量；负数或非有限值使平移 fail-closed。 |
| `obstacle_cloud_stale_timeout_sec` | `0.5` | source 或 steady age 任一超过该值即判无效。 |
| `obstacle_require_verified_coverage` | `false` | 当前 false 只用于 bridge-off/test；true 时严格拒绝未验证所需方向。 |
| `obstacle_{front,rear,left,right}_roi_verified` | `false` | 各方向实机覆盖证据；当前全部未验证，不是 production 参数。 |
| `obstacle_rotation_roi_verified` | `false` | 旋转 swept ROI 实机覆盖证据；当前未验证，不是 production 参数。 |
| `obstacle_min_points` | `5` | 对应方向 ROI 点数阈值；`<=0` 是无效配置并 fail-closed。 |
| `obstacle_wait_sec` | `5.0` | 每次阻挡等待时长。 |
| `obstacle_max_wait_count` | `6` | 允许的完整等待次数；实现以 `wait_count > max` 失败，值 6 会在第 7 次仍阻挡后失败。 |
| `safety_status_topic` | `/topo_nav/safety_status` | Task 8 结构化安全状态输出 topic。 |
| `safety_event_topic` | `/topo_nav/safety_event` | Task 8 结构化安全事件输出 topic。 |
| `route_context_topic` | `/topo_nav/route_context` | Task 9A `RouteContext` 输出 topic；无消费者时不影响 fallback 导航。 |
| `navigate_action_name` | `/navigate_to_node` | action 名称；改后 Web/客户端必须同步。 |
| `set_topology_service` | `/topo_nav/set_topology_file` | 拓扑重载 service 名称。 |
| `plan_path_service` | `/topo_nav/plan_path` | 只规划 service 名称。 |
| `record_waypoint_service` | `/topo_nav/record_waypoint` | 录点 service 名称。 |

A2 已原样同步 chen 的四向 ROI。其中 front ROI 为 `x=[0.3,0.3]`、`y=[-0.35,0.35]`、
`z=[-0.25,0.25]`。`AxisAlignedRoi` 校验允许 `min_x == max_x`，但点数统计要求点的 x 同时
满足 `x >= 0.3 && x <= 0.3`，普通浮点点云几乎不会恰好命中该平面，所以前向障碍检测实际上接近
失效。这是同步实测参数时保留的部署风险，不能据此宣称 A2 obstacle gate 已完成 production 标定。

## 8. 启动方式

### 8.1 dry-run：不启动 G1 bridge

```bash
cd /home/lsu/test_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch unitree_topo_nav topo_nav_g1.launch.py \
  topology_file:=/home/lsu/test_ws/src/unitree-b2-slam-web/maps/<map_name>/topology.json \
  start_g1_bridge:=false
```

dry-run 前再次确认：

```bash
ros2 topic info -v /cmd_vel_nav
ros2 topic info -v /cmd_vel
```

预期 `/cmd_vel` 没有机器人运动 bridge 订阅者。此时可观察 action feedback、`/cmd_vel_nav` 和 supervisor
输出的 `/cmd_vel`，但不会下发实机运动。

### 8.2 实机 bridge 入口

实机联调统一使用 `unitree_navigation_bringup`，默认同时启动 `nav_safety_supervisor` 和 bridge。不要把
本包的 `topo_nav_*.launch.py` 当成默认实机入口；其内置 bridge 参数仍保持 `false`，防止形成绕过独立
supervisor 的第二条速度链。当前安全阈值仍未标记为 production，实机结果必须记录为 test profile 验证。

### 8.3 重新加载 YAML

ROS 参数在构造节点时读取，编辑 YAML 后需重启：

```bash
ros2 lifecycle list 2>/dev/null || true
pkill -f topo_nav_node
# 之后以原 launch 命令重启
```

不要在不清楚进程归属时使用 `pkill`。由 Web 启动时，应优先使用 Web 的停止导航操作。

## 9. 调参与验证顺序

不要同时修改多个组。每次修改后重启节点并保存 `/cmd_vel_nav`、最终 `/cmd_vel`、action feedback 与 TF 记录。

### 第一步：起步

```text
固定 max_vx = start_boost_vx = 可稳定起步速度
固定 timeout = 1.0s
固定 confirm_distance = 0.05m
逐步调低 min_vx，直到稳定行走仍不丢步
```

观察：boost 的结束后，`linear.x` 应从 `start_boost_vx` 降为 `kp_x * remaining_distance` 或 `min_vx`，而非全程保持高速度。

### 第二步：直线

1. 选一条超过 1.5m 的直拓扑边，先只测单向。
2. 保持 `max_vx` 固定，先从低 `kp_y` 开始调横向回线。
3. 再调 `heading_align_tolerance`，保证明显偏航时先转正再走。
4. 最后调 `kp_yaw/max_wz`。

沿边不使用 `min_wz`；它只作用于后续到点精调。节点层的起步 boost 保持独立，观察比例控制时
应区分 boost 生效期间的输出。

### 第三步：末端

先验证 `map -> body` 在原地转动时 yaw 连续变化，再调 `precise_*`。
进入 `fine_adjusting_position` 后，`/cmd_vel_nav.linear.x` 和 `/cmd_vel_nav.linear.y`
应随目标点在 body 坐标下的前后、左右误差出现正负变化，`/cmd_vel_nav.angular.z`
同时向节点记录 yaw 收敛。若位置误差不收敛：

1. 确认 `allow_reverse=true`、`allow_strafe=true`，且 `max_vy` 不是 `0`。
2. 对照 `tf2_echo map body`，确认 x/y 变化方向与实机前后、左右运动一致。
3. 先保守降低 `max_vx/max_vy`，再微调 `kp_x/kp_y`。

若位置已经到达但长时间 `fine_adjusting_yaw`：

1. 对照节点记录 yaw 与实际驶入方向。
2. 观察 `/cmd_vel_nav.angular.z` 是否同向持续输出。
3. 观察 `tf2_echo map body` 的 yaw 是否实际收敛。
4. 再考虑调低 `min_wz/max_wz` 或放宽 `precise_yaw_tolerance`。

### 第四步：停障

在安全场地用静态障碍物验证：进入 ROI 停止、障碍移走后恢复、连续阻挡到失败。不要先扩大 ROI；先确认点云确实是 `body` 坐标。

## 10. 运行诊断

建议用不同终端同时观察：

```bash
# topo nav 候选速度与 supervisor 最终输出
ros2 topic echo /cmd_vel_nav
ros2 topic echo /cmd_vel

# localizer 每次真实 alignment 的 tracking quality
ros2 topic echo /localizer/quality

# Task 8 结构化安全状态和事件
ros2 topic echo /topo_nav/safety_status
ros2 topic echo /topo_nav/safety_event

# Task 9A 当前 route/segment 上下文
ros2 topic echo /topo_nav/route_context

# bridge 发往机器人 API 的实际请求
ros2 topic echo /api/sport/request

# action 状态
ros2 action send_goal /navigate_to_node \
  unitree_navigation_msgs/action/NavigateToNode \
  "{target_node: 'p2', loop: false}" --feedback

# 全局与局部位姿
ros2 run tf2_ros tf2_echo map body
ros2 run tf2_ros tf2_echo odom body

# 当前加载参数
ros2 param dump /topo_nav_node
```

| 现象 | 优先检查 |
|---|---|
| action `moving` 但机器人不动 | `/cmd_vel_nav`、最终 `/cmd_vel`、bridge 进程、`/api/sport/request`。 |
| 直线走弧线 | `transit_heading_tolerance`、`heading_align_tolerance`、`kp_y`、`kp_yaw/max_wz` 和起步 boost。 |
| 到点后大幅转身 | 目标节点记录 yaw 是否与该行驶方向兼容。 |
| 到点后持续同向转 | `map -> body` yaw 是否随实机变化；检查 bridge/FSM 后再改增益。 |
| 到点后左右摆 | `min_wz=max_wz`、`kp_yaw` 过高、目标 yaw 噪声。 |
| 频繁 `blocked_waiting` | 点云 frame、ROI、地面点和 `obstacle_min_points`。 |
| `SAFETY_RECOVERY_WAITING_Q` 长时间不继续 | 检查 quality sequence/freshness、两次 accepted、stopped TF fresh sample/healthy hold；任一 hard 不允许 Level 1。 |
| `SAFETY_RECOVERY_WAITING_G/O` | 当前 pose 是否仍在原 segment/目标圆，以及候选方向 ROI 是否 clear；恢复不会重吸附或重规划。 |
| 修改 YAML 无效 | 节点未重启、未 source 正确工作区，或 launch 覆盖了参数。 |

## 11. 编译与测试

```bash
cd /home/lsu/test_ws
source /opt/ros/humble/setup.bash

colcon build --packages-select unitree_topo_nav \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug

ctest --test-dir build/unitree_topo_nav --output-on-failure
colcon test-result --test-result-base build/unitree_topo_nav --verbose
```

关键单测覆盖：拓扑加载、Dijkstra、障碍等待、直线控制、到点判断、下一段朝向、
TF 突变防护、拓扑约束、起步 boost，以及 PointCloud2 frame/字段/datatype/endian/字节布局、
source/steady 回退与重复 stamp、四向 runtime 决策、invalid/obstacle/clear 转换和本体安全宽度装配；
Q adapter 还覆盖必要证据缺失、sequence duplicate/rollback/gap、relocalize epoch、steady
stale/回退、ROS time 跳变、相邻 producer counter 停滞/倒退、state/accepted/计数交叉检查和
recovery-required、原子 sequence commit、hard/stale/newer evidence 拒绝恢复边界。`PoseProvider`
覆盖冻结 map stamp、精确 odom 查询、保留同一 map TF 样本的 z、TF 无效/不一致、双时钟过期和回退；
拓扑约束测试覆盖楼层高度参与最近点选择，防止 XY 重合的跨楼层节点被误吸附。`NavigationSession`
覆盖 Q/C soft stop、异源两票、hard/timeout、cancel 优先、G/O 恢复门、transition 零速和同 segment
继续。bridge-free launch test 只启动 topo node 与测试发布器，验证 O clear 前持续停留零速
preflight、action soft stop 保持 active、cancel、同一 goal 恢复以及 clean shutdown；它不启动
bridge、不发布实机运动。
Task 8 新增 `SafetyCoordinator` 与 `SafetyRuntimeAdapter` 测试，覆盖同源不重复计票、异源两票锁定、
hard 直接锁定、O 障碍冻结 P、fault latch 不被单帧健康清除、RECOVERY_CHECK 不提前报 normal，
以及 `NavigationSafetyStatus` / `SafetyEvent` ROS 消息转换。
并发回归使用 condition variable 反转 callback/control 进入时序，验证 production steady clock
采样被同一 adapter mutex 串行化，不误锁 `STEADY_TIME_ROLLBACK`。

## 12. 代码索引

| 文件 | 职责 |
|---|---|
| `src/topo_nav_node.cpp` | ROS action/service、TF 查询、分段循环、最终安全复查和停障。 |
| `src/localization_quality_adapter.cpp` | `/localizer/quality` immutable snapshot、锁内 steady 采时、epoch/gap/sequence 连续性、Q 决策与错误码分类。 |
| `src/pose_provider.cpp` | 冻结 `map -> body` source stamp、保留该样本的 z、精确查询 `odom -> body`，校验一致性和双时钟 freshness。 |
| `src/navigation_session.cpp` | 无 ROS 的 action/segment Q+C 停车 phase、两票、恢复条件和最终安全命令。 |
| `src/safety_runtime_adapter.cpp` | 将 topo nav 的 Q/C/G/P/O/H 运行证据转成 `SafetyCoordinatorInput`，并转换 ROS status/event 消息。 |
| `src/route_context_builder.cpp` | 构建 Task 9A `RouteContext`，校验 route/segment、pose 和走廊参数。 |
| `src/command_source_selector.cpp` | 当前选择 fallback `SegmentController` 候选速度；未来 local planner proposal 在此接入。 |
| `src/obstacle_cloud_adapter.cpp` | PointCloud2 严格解析、双时钟快照、ROI 宽度装配和 runtime 错误分类。 |
| `src/segment_controller.cpp` | 直线、点位和 yaw 的速度计算。 |
| `src/start_boost_controller.cpp` | 无 ROS 依赖的起步位移/超时状态机；当前 profile 为 5cm/0.3s。 |
| `src/arrival_evaluator.cpp` | 精确/粗到点状态决策。 |
| `src/transition_heading.cpp` | 中间节点下一出边方位。 |
| `src/obstacle_wait_policy.cpp` | 停障等待次数策略。 |
| `src/tf_jump_guard.cpp` | `odom/map -> body` 单帧与窗口定位安全分类。 |
| `config/topo_nav_g1.yaml` | G1 全部运行时调参。 |
| `config/topo_nav_go2.yaml` | Go2 全部运行时调参。 |

## 13. 当前限制

- `PoseProvider` 已改用 Foxy/Humble 共有的 `tf2/time.h`、`tf2/exceptions.h` 和
  `tf2_ros/buffer_interface.h`；Foxy 设备端已越过原 `.hpp` 缺失错误，但全工作区实编仍在继续。
- 起步成功由 odom 平面位移确认；若 odom 本身失真，0.3 秒超时会兜底结束 boost，但不会判定机器人真实走动。
- 未实现起步失败重试、速度反馈闭环、每边速度、曲率减速、沿边倒车/横移和绕障。
- Task 7A/7B 覆盖平移方向矩形 ROI 和旋转 swept ROI，但只完成 bridge-off/test 代码验收。
- 四向 ROI、旋转 footprint、旋转中心、点数和 0.5 秒 freshness 只是 G1/Go2 分别写入的 test 起点，尚无真实传感器遮挡、
  盲区、地面噪声或实机数据标定；Foxy 全包实编尚未完成。
- Task 8 已完成同进程 `SafetyCoordinator` 与结构化 status/event，Task 9A 已发布
  `/topo_nav/route_context`，Task 12 已新增独立 supervisor；但 future local planner 尚未消费
  `RouteContext/VelocityProposal`，真实点云/TF/quality 故障注入、Foxy 实编和实机标定仍未完成，不能用于 production。
- 最终目标固定使用节点记录 yaw；双向边的终点朝向需要通过拓扑数据或后续策略明确处理。
- `min_wz` 只在到点精调使用；已有起转 boost 独立保留，安全停车和控制状态重置后可能再次触发。
