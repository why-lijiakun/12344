# localizer

`localizer` 使用 FAST-LIO 的实时 `body_cloud` 与里程计，对 PCD 全局地图执行粗到细 ICP 重定位，并在锁定后发布 `map -> odom` TF。它不负责路径规划或速度控制。

Foxy/Humble 使用不同 PCL 智能指针实现。localizer 创建点云时统一通过 `CloudType::Ptr`，
只读 ICP 输入通过 `CloudType::ConstPtr` 传递，不直接使用 `std::make_shared` 或
`std::const_pointer_cast`。这样在 Foxy 的 Boost pointer 与 Humble 的 std pointer 下使用同一份源码。

## 运行 Profile

终端、RViz 和 Web 后端通过同一个 `config/runtime_profiles/<robot_profile>.yaml` 选择 FAST-LIO 与 localizer YAML。当前 G1 使用 `g1.yaml`：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch localizer localizer_launch.py \
  robot_profile:=g1 \
  map:=/home/lsu/test_ws/src/unitree-b2-slam-web/maps/<map_name>/pgo_global_map \
  use_localizer_rviz:=true
```

Web 管理模式使用相同命令，只把 `use_localizer_rviz` 设为 `false`。不要在业务接口分别传 `lio_config_file` 或 `localizer_config_file`；只有排查兼容问题时才使用 launch 的同名覆盖参数。

## 重定位初值

RViz `/initialpose` 仍是 2D 初值：使用外部 `x/y/yaw`，高度使用最新 LIO `z`。
`/localizer/relocalize` 服务额外支持可选高度：

- `use_z=false`：忽略请求中的 `z`，使用最新 LIO 高度。
- `use_z=true`：使用请求中的 `z`，包括显式 `z=0`。
- `preserve_initial_pose_roll_pitch=true`：`roll/pitch` 继续使用最新 LIO 姿态，不影响上述 z 选择。
- `use_roll_pitch=true`：显式使用请求中的 `roll/pitch`，优先于
  `preserve_initial_pose_roll_pitch`；用于复合拓扑地图切换的完整 6D 初值。
- 旋转组合顺序统一为 `yaw * pitch * roll`。

因此 Web 留空 z 时保持原有行为；多楼层场景可填写地图坐标系下的楼层高度作为 ICP 初值。
`use_z/use_roll_pitch` 是服务接口字段，修改接口后必须重新编译 `interface`、`localizer` 和所有服务客户端。

`/localizer/relocalize` 请求到达时，如果 FAST-LIO 同步输入尚未满足 readiness 条件，service 不会立即返回
`LIO_NOT_READY`。节点会在由 `relocalize_min_ready_inputs` 与 `relocalize_input_stale_timeout_sec`
推导出的内部等待窗口内等待新的有效 `body_cloud + lio_odom` 输入；一旦满足连续有效组数和 freshness
要求，即自动把本次重定位请求入队。超过等待窗口仍不满足时才返回 `LIO_NOT_READY: <reason>`，reason
会区分无有效输入、连续有效组数不足、最新输入过期、frame 错误、时间戳不递增或位姿非法等情况，并同步写入
ROS warning。

## 双地图预加载与热切换

localizer 最多缓存两张 PCD 对应的粗/细 ICP target。`/localizer/preload_map` 只读盘、体素滤波并加入缓存，
不会改变当前 active map；读盘和滤波使用独立临时对象，不占用 tracking 的 ICP 主锁。真正调用
`/localizer/relocalize` 时才在主锁内原子激活目标地图，并使用请求的 6D 初值开始新一轮重定位。

当 `/localizer/relocalize` 请求同时设置 `use_z=true`、`use_roll_pitch=true`，且目标 `pcd_path` 与
当前 active map 不同时，localizer 将该请求判定为跨图热切换重定位。此类请求的 rough ICP 候选筛选可
单独使用 `map_switch_rough_score_thresh`，refine ICP 最终接受门限可单独使用
`map_switch_refine_score_thresh`。这两个参数只影响跨图热切换重定位，不改变普通 Web 初始化、
RViz `/initialpose`、连续 tracking、普通 `refine_score_thresh` 或最终修正量门限。

复合拓扑运行时会在第一段导航前预加载两张地图，因此到达共同点后的地图切换不再重复读盘和体素滤波。
切换成功后 `/localizer/global_pcd_map` 会重新发布当前 active PCD。缓存上限固定为两张；预加载第三张图时
只淘汰非 active 地图，避免正在 tracking 的 target 被移除。

热切换与滑动子图共用同一 active-map 状态：`activateMap()` 切换粗/细完整地图后会同步重建
`SlidingSubmapManager` 的 full-map 索引，并清空旧图的 active submap 和 ICP target，下一次 alignment
只能从新图重新取子图。异步 worker 会一次性快照重定位的 `request_id`、初值和 `pending_map_path`；耗时
预加载期间若收到更新请求，旧请求不能继续发布地图或写回 alignment 结果。

## 室外初始化调试

G1 的 `localizer_g1.yaml` 已打开 ICP 调试日志：

- `debug_alignment: true`：输出重定位请求、点云点数、粗/精 ICP 结果和失败原因。
- `debug_log_candidates: true`：逐个输出候选粗匹配得分；`fitnessScore` 越低越好。
- `candidate_search_enabled: true`：仅 `/localizer/relocalize` 初始化请求启用局部候选粗搜索，连续定位仍使用上一帧位姿单候选跟踪。

当前候选搜索范围是初值周围 `+-0.4m`、步长 `0.2m`，yaw 周围 `+-15deg`、步长 `5deg`，粗匹配得分最低的 `5` 个候选进入精 ICP。重定位最终锁定要求相对用户初值的修正量低于对应 profile YAML 中的 `max_final_correction_xy` / `max_final_correction_yaw_deg`；修改这些门限时必须以对应 YAML 为准。

从 2026-08-28 起，室外模式使用滑动局部子图：完整 PCD 只在加载或切换地图时建立索引，之后按
预测 `map -> body` 位置查询局部 KD-tree 子图，而不是把整张地图直接作为 ICP target。2026-09-03
修正了时间到期强制重建的问题：A2 正常 tracking 每 `5s` 检查一次当前位置到“上一次成功创建的
submap 中心”的累计平面距离，小于 `8m` 一直复用原 target，达到 `8m` 才创建新 submap。时间只控制
检查频率，不再单独触发重建，因此静止位姿噪声不会持续改变 ICP target。

完整地图激活和显式重定位仍强制立即创建新 submap；A2 距离达到 `16m` 硬有效范围时也不等待检查周期。
普通距离刷新查询失败、但旧 submap 仍在硬有效范围内时继续使用旧 target，并在下一检查周期重试；超过
硬范围后仍创建失败则返回 `local submap unavailable`，通过 `/localizer/quality` 保持 fail-closed。
节点只在实际重建、失败回退或不可用时输出 `[submap]` 日志，包含刷新原因、旧新中心、累计距离、构建耗时
和点数。旧 YAML 的 `submap_max_refresh_period_sec` 暂时兼容为检查周期，但不再具有按时间强制刷新语义；
新配置统一使用 `submap_refresh_check_period_sec`。重定位候选按中心、平移、yaw 层级排序，首个通过 rough、
refine、修正量和 generation 校验的候选立即退出。

连续 tracking 使用独立且更严格的 `tracking_max_final_correction_xy` / `tracking_max_final_correction_yaw_deg`，当前 A2/G1/Go2 test 初值为 `0.30m / 12deg`。tracking ICP 相对上一帧预测的最终修正超过任一门限时，整次 alignment 记为 rejected，不钳位也不写入新的 `last_offset_*`；节点继续广播上一次 accepted 的 `map -> odom`，并通过 `/localizer/quality` 触发导航质量门停车。这样可直接拦截 `odom -> body` 连续、但错误 ICP 结果令 `map -> body` 突跳的情况，同时不缩小显式重定位的捕获范围。

A2 当前 ICP 阈值为：普通 rough `rough_score_thresh=0.25`、跨图热切换 rough
`map_switch_rough_score_thresh=0.35`、普通 refine `refine_score_thresh=0.25`、跨图热切换 refine
`map_switch_refine_score_thresh=0.35`。ICP fitness score 越低越好，
因此阈值降低会更严格地拒绝坏匹配，阈值提高会提升退化或大图切换场景的候选进入率，但误匹配风险也会增加。
跨图热切换专用 refine 初值仍受最终修正量门限、连续 healthy tracking 和 supervisor 门控约束，
当前属于 test 标定值，不能自动进入 production。

A2 的 alignment 更新频率采用 chen 分支的实机修复：

```yaml
update_hz: 1.0
```

该频率同时约束初始化请求处理和锁定后的连续 tracking。A2 不再使用 `10Hz` 高频 ICP 修正；现场
左右摆动按重定位修正频率和 tracking 质量排查，本次不引入额外执行方向反转门。

如果需要把 ROS log 固定到文件目录：

```bash
export ROS_LOG_DIR=/tmp/localizer_logs
ros2 launch localizer localizer_launch.py robot_profile:=g1 map:=/path/to/pgo_global_map
```

## ROS 接口

- 输入：`/fastlio2/body_cloud`、`/fastlio2/lio_odom`、`/initialpose`
- 服务：`/localizer/relocalize`、`/localizer/relocalize_check`、`/localizer/preload_map`。其中
  `Relocalize.srv` 的 `use_z` 区分“未填写高度”和“显式高度为 0”，`use_roll_pitch` 控制是否使用
  请求中的显式 `roll/pitch`；`PreloadMap.srv` 只预加载、不激活地图。
- 输出：`map -> odom` TF、`/localizer/global_pcd_map`、`/localizer/map_cloud`、
  `/localizer/quality` (`unitree_navigation_msgs/msg/LocalizationQuality`)

`/localizer/quality` 使用 reliable、KeepLast 10。`header.stamp` 是本次 ICP 使用的输入点云
时间，`report_stamp` 是 ICP 完成时间；`sequence` 是每次真实 alignment 单调加一的报告
序号，不等同于内部输入序号。

## Tracking health 与 quality 发布

纯 C++ `TrackingHealthTracker` 用于记录当前 tracking ICP 的
`unknown/healthy/suspect/lost`、连续成功/失败次数、输入 sequence 和最近 alignment 时间。
相同 input sequence 不会重复计数；sequence 回退会 fail-safe 到 `lost`；从
`suspect/lost` 恢复需要连续两次新 sequence 的 accepted。

Task 2 已将 tracker 接入 `localizer_node`。每组同步 cloud/odom 都递增内部
`input_sequence`；timer 只消费比上一轮更新的输入，并在 message mutex 下取得 cloud、
pose、stamp、sequence 一致快照后释放锁，再运行 ICP。若 alignment 周期没有新输入，节点
不会重跑旧点云，也不会发布新的 healthy quality，而是记录 `NO_FRESH_INPUT` 日志并让消费
者按 quality freshness fail-stop。

2026-08-28 起，输入 callback、TF timer 和 ICP worker 分离。ICP worker 只消费最新
`InputSnapshot`，忙碌期间的旧输入被覆盖而不是排队；timer 持续发布当前 committed
`map -> odom`，不执行 ICP 或子图构建。每次重定位请求带单调 `request_id`，旧请求结果不能
完成或覆盖新请求。服务层先检查连续新鲜的 cloud/odom readiness，重定位首帧进入 provisional，
按 profile 的 `provisional_tracking_successes` 验证后才对外报告锁定。

每次真实 alignment（accepted 或 rejected）都无条件生成 `AlignmentReport` 并恰好发布一条
quality；`debug_alignment` 只控制诊断日志。tracking rejected 会更新 quality 到
`suspect/lost`，但不会清除旧的初始化锁 `localize_success`，所以现有 TF 保留策略不变；
安全门必须根据 quality 独立停车。新的 `/initialpose` 或 `/localizer/relocalize` 请求会重置
tracking 恢复证据，但不会允许重复消费已经 alignment 过的旧点云；relocalize mode 保留自己
独立的连续结果历史，因此两个 mode 的成功/失败计数互不混用。

G1/Go2 YAML 的 `quality_topic` 默认均为 `/localizer/quality`。该 topic 是后续安全栈的稳定
接口，修改时必须同步所有消费者配置。

## 验证

```bash
source /home/lsu/test_ws/install/setup.bash
colcon build --packages-select localizer
ctest --test-dir build/localizer -R 'test_(startup|initial_pose|candidate_search)_policy' --output-on-failure
ctest --test-dir build/localizer -R '^test_tracking_health$' --output-on-failure
ctest --test-dir build/localizer \
  -R '^test_(alignment_quality_policy|alignment_report_adapter|localization_quality_publisher|alignment_execution_policy|icp_map_cache)$' \
  --output-on-failure
```

不启动实机运动时，可在 RViz 设置 `2D Pose Estimate` 后检查：

```bash
ros2 service call /localizer/relocalize_check interface/srv/IsValid "{code: 0}"
ros2 run tf2_ros tf2_echo map body
```
