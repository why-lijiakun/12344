# unitree_navigation_msgs

`unitree_navigation_msgs` 是宇树元包式导航栈的跨包 ROS 接口包，只生成消息和 Action
typesupport，不包含节点、规划、安全判定、参数或运动控制代码。接口仅依赖 Foxy/Humble
共同支持的 `std_msgs`、`builtin_interfaces`、`geometry_msgs` 和 action 元数据所需的
`action_msgs`。

## 当前迁移状态

消息包本身仍只生成接口；当前运行接入进度如下：

- `localizer` 已完成 Task 2，使用本包的 `LocalizationQuality` 在
  `/localizer/quality` 发布每次真实 ICP alignment 的质量结果。
- `unitree_topo_nav` 已完成 Task 8/9A，发布 `/topo_nav/safety_status`、
  `/topo_nav/safety_event` 和 `/topo_nav/route_context`；其中 `RouteContext` 当前只作为未来
  local planner 的上下文，fallback `SegmentController` 仍负责实际候选速度。

- Task 9B 已完成 `/navigate_to_node` 运行类型迁移：`unitree_topo_nav` action server 与
  Web/FastAPI action client 均使用 `unitree_navigation_msgs/action/NavigateToNode`。
- 旧 `unitree_topo_nav/action/NavigateToNode` 定义已删除，运行时不并行暴露两种同名 action type。
- 除下表已经由最终方案固定的 topic 外，其余 topic 名在对应生产者/消费者任务中冻结；
  本包不创建 publisher 或 subscriber。

## 通用约定

- 距离和位置单位为 m，角度单位为 rad。
- 线速度单位为 m/s，角速度单位为 rad/s。
- 所有时间字段都是 ROS time，不用于安全状态机的持续时间计量；运行时持续时间使用
  `steady_clock`。
- `route_id` 标识一次导航 route，`segment_index` 标识该 route 内的 segment。消费者必须
  同时核对两者，序号不一致时不得复用旧上下文或旧非零速度。
- `header.frame_id` 由生产者按消息所描述的坐标数据填写；没有坐标语义的状态消息可留空。

## 接口总览

| 接口 | 计划中的 topic/action | 生产者 | 消费者 | 当前状态 |
| --- | --- | --- | --- | --- |
| `LocalizationQuality.msg` | `/localizer/quality` | `localizer`（Task 2） | topo Q gate、safety supervisor（Task 4/12） | producer 与 topo consumer 已接入；supervisor 待 Task 12 |
| `NavigationSafetyStatus.msg` | `/topo_nav/safety_status`，Task 12 后 supervisor 输出 | topo safety runtime / supervisor | Web、诊断与记录 | topo runtime 已发布；Web/supervisor 待接入 |
| `SafetyEvent.msg` | `/topo_nav/safety_event`，Task 12 后 supervisor 输出 | topo safety runtime / supervisor | Web、诊断与记录 | topo runtime 已发布；Web/supervisor 待接入 |
| `RouteContext.msg` | `/topo_nav/route_context` | `unitree_topo_nav`（Task 9A） | future local planner、会话诊断 | topo producer 已接入；local planner 待未来任务 |
| `VelocityProposal.msg` | future local planner 任务冻结 | fallback/local planner | navigation session、safety supervisor | 仅生成类型 |
| `NavigateToNode.action` | `/navigate_to_node` | `unitree_topo_nav` | Web/FastAPI、业务层 | Task 9B 已接入运行接口 |

## LocalizationQuality

每次实际 ICP alignment 完成后发布一条，accepted 与 rejected 都必须可见。

- `header.stamp`：本次 alignment 使用的输入点云 stamp。
- `report_stamp`：alignment 完成并形成报告的 ROS time。
- `sequence`：每次实际 alignment 单调递增；同一输入点云不能重复生成 healthy 结果。
- `mode`：`MODE_RELOCALIZE=0` 或 `MODE_TRACKING=1`。
- `state`：`STATE_UNKNOWN=0`、`STATE_HEALTHY=1`、`STATE_SUSPECT=2`、
  `STATE_LOST=3`。
- `accepted`、`rough_converged`、`refine_converged`：本次匹配各阶段结果。
- `rough_score`、`refine_score`：localizer 使用的 ICP score，量纲和判定方向以
  localizer 配置为准，不应跨算法直接比较。
- `input_points`：本次输入点数。
- `correction_xy`：平面修正距离，m。
- `correction_yaw`：yaw 修正绝对量，rad。
- `consecutive_failures`、`consecutive_successes`：当前 mode 的连续结果计数。
- `reason`：机器可检索的原因或补充说明，例如后续 Task 2 使用的
  `NO_FRESH_INPUT`。

初始化锁定 `localize_success` 与本消息的 tracking health 相互独立。

## NavigationSafetyStatus

描述当前安全总状态、内部停车 phase、Q/C/G/P/O/H 六类证据和速度缩放。

- `header.stamp`：本次安全决策生成时间。
- `event_id`：最近安全事件 ID；没有事件时为 0。
- `route_id`、`segment_index`：决策绑定的 route/segment。
- `global_state`：`GLOBAL_STATE_NORMAL=0`、`GLOBAL_STATE_PROTECTIVE_STOP=1`、
  `GLOBAL_STATE_FAULT_LOCKED=2`、`GLOBAL_STATE_RECOVERING=3`。
- `internal_phase`：`PHASE_INACTIVE=0`、`PHASE_STOP_OBSERVE=1`、
  `PHASE_RECOVERY_CHECK=2`。
- `q_state` 到 `h_state`：均使用 `EVIDENCE_UNKNOWN=0`、`EVIDENCE_HEALTHY=1`、
  `EVIDENCE_WARNING=2`、`EVIDENCE_SUSPECT=3`、`EVIDENCE_HARD_FAULT=4`、
  `EVIDENCE_STALE=5`。
- `speed_scale`：无量纲速度缩放；0 表示安全门输出零速度，1 表示不缩放。
- `fault_code`：稳定、可检索的 `SAFETY_*` 错误码。
- `reason`：面向诊断的补充原因。

## SafetyEvent

记录一次安全触发、恢复或锁定事件的结构化证据。

- `header.stamp`：事件生成时间。
- `event_id`：单调事件 ID；嵌套 `status.event_id` 应与之相同。
- `status`：事件发生后的完整 `NavigationSafetyStatus` 快照。
- `trigger_category`、`trigger_level`：触发证据类别和级别；枚举值由 Task 8 的生产者与
  消费者一起冻结，本任务不擅自定义未定 wire value。
- `observed_translation`、`threshold_translation`：观测和平移阈值，m。
- `observed_yaw`、`threshold_yaw`：观测和 yaw 阈值，rad。
- `innovation_along`、`innovation_cross`：沿 segment 和横向 baseline innovation，m。
- `innovation_yaw`：baseline yaw innovation，rad。
- `odom_net_translation`、`odom_cumulative_path`：停车后的 odom 净平移和累计路径，m。
- `odom_net_yaw`、`odom_cumulative_yaw`：停车后的 odom 净 yaw 和累计绝对 yaw，rad。
- `quality_sequence`：事件使用的最近 `LocalizationQuality.sequence`。
- `recovery_level`、`recovery_result`：恢复等级和结果；未执行恢复时使用生产者定义的
  未设置值与空字符串，wire value 在恢复任务中冻结。

## RouteContext

描述 topo nav 当前有限 segment、局部目标和允许走廊，未来 local planner 不读取拓扑 JSON，
只消费该消息。

- `header.stamp`：上下文快照生成时间；`header.frame_id` 应为 topology/map frame。
- `route_id`、`segment_index`：上下文身份。
- `navigation_mode`：`FOLLOW_TOPO_EDGE=0`、`LOCAL_AVOIDANCE_ACTIVE=1`、
  `RETURNING_TO_TOPO_EDGE=2`。
- `segment_start`、`segment_target`、`local_goal`：平面位姿，x/y 为 m，theta 为 rad。
- `corridor_half_width`：当前模式允许的走廊半宽，m。
- `absolute_max_deviation`：任何模式都不能突破的绝对最大偏离，m。
- `final_segment`：当前 segment 是否为本 route 的最后一段。

只有 `LOCAL_AVOIDANCE_ACTIVE` 可以扩大拓扑走廊，且仍受
`absolute_max_deviation` 限制。

## VelocityProposal

描述一个有时限的候选速度；它不是最终 `/cmd_vel`，必须经过会话选择和 safety gate。

- `header.stamp`：proposal 生成时间；`header.frame_id` 应描述速度使用的 robot frame。
- `route_id`、`segment_index`：proposal 绑定的上下文身份。
- `source`：候选来源；具体枚举由 fallback/local planner 接入任务与消费者一起冻结，本任务
  不擅自定义未定 wire value。
- `valid_until`：proposal 失效的 ROS time。
- `velocity`：候选速度，`linear.*` 为 m/s，`angular.*` 为 rad/s。
- `valid`：生产者是否声明候选有效。
- `reason`：无效、降级或诊断原因。

route/segment 不一致、超过 `valid_until` 或 `valid=false` 时，消费者不得继续使用最后一条
非零速度。

## NavigateToNode

当前运行中的 `/navigate_to_node` action 类型为
`unitree_navigation_msgs/action/NavigateToNode`：

- Goal：`target_node` 是拓扑目标节点 ID；`loop` 表示是否循环执行。
- Result：`success`、`message` 和规划出的 `planned_nodes`。
- Feedback：`state`、`current_node`、`target_node`、`distance_remaining`（m）和
  `obstacle_wait_count`。

Task 9B 只迁移 action 类型归属，不改变 action 名称、字段语义、Web 启动入口或机器人运动链路。

## 构建与测试

Humble：

```bash
cd /home/lsu/test_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select unitree_navigation_msgs --cmake-args -DCMAKE_BUILD_TYPE=Debug
colcon test --packages-select unitree_navigation_msgs --event-handlers console_direct+
colcon test-result --verbose
```

Foxy 使用相同命令并改为 `source /opt/ros/foxy/setup.bash`。若目标机器没有 Foxy 环境，必须
明确记录为未验证，不能用 Humble 结果代替。
