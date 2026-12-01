# FAST-LIO2 / PGO / Localizer / Unitree 拓扑导航工作区

这个工作区面向 ROS 2 Humble，主链路是：

```text
LiDAR + IMU
  -> fastlio2 激光惯性里程计
  -> pgo 回环与地图保存
  -> hba 离线一致性地图精修
  -> localizer ICP 重定位
  -> unitree_topo_nav 拓扑规划与控制
  -> unitree_cmd_vel_bridge 下发 Unitree 速度指令
```

当前默认传感器配置是 Livox MID360。标准 `sensor_msgs/msg/PointCloud2` 雷达（例如 Hesai JT128）也保留模板配置。

2026-09-10 根据 Foxy 实机工作区的首次完整编译反馈，源码已统一使用 Foxy/Humble 共有的
tf2 `.h` 头文件、PCL `CloudType::Ptr/ConstPtr` 类型别名和 Python 3.8 可解析的
`Optional[Path]` 标注。已暴露的兼容编译错误已修复，但 Foxy 全工作区构建仍需在设备端继续完成，
不能据此视为 Foxy 验收完成。

## 1. 包结构

| 包 | 作用 |
| --- | --- |
| `fastlio2` | FAST-LIO2 前端，输出里程计、算法点云和 RViz 专用降采样点云。 |
| `livox_ros_driver2` | Livox 官方 ROS 2 驱动，主要用于 MID360。 |
| `pgo` | 基于关键帧、ICP 和 GTSAM 的回环优化与地图保存。 |
| `hba` | 离线一致性地图精修，读取 PGO 的 `patches/` 和 `poses.txt`。 |
| `localizer` | 粗到细 ICP 重定位，发布 `map -> odom`；支持两张 PCD 的非阻塞预加载、active target 原子切换、显式 6D 重定位初值，以及按检查周期和累计位移更新的滑动 submap。 |
| `unitree_navigation` | 元包式导航栈聚合包，只通过 `exec_depend` 聚合当前导航运行包，不放运行代码。 |
| `unitree_navigation_bringup` | 统一 A2/G1/Go2 bringup/profile；实机入口默认启动独立 supervisor 和 bridge，future local planner 关闭，production profile 未标定时 fail-fast。 |
| `unitree_navigation_msgs` | 元包式导航栈的公共 msg/action；`LocalizationQuality` 已由 localizer/topo nav 生产和消费，其余接口待后续迁移。 |
| `unitree_nav_safety` | 导航安全包；当前提供无 ROS safety core、`StoppedTfDriftGuard`、点云健康、四向平移速度门、旋转 swept ROI、`SafetyCoordinator` 和 Task 12 独立 `nav_safety_supervisor`。 |
| `unitree_topo_nav` | 自定义 C++ 拓扑导航，读取 `topology.json`，执行拓扑规划、Q+C `NavigationSession` 停车恢复、结构化 safety status/event 发布、直线段跟踪和按最终平移/旋转候选停障等待，并发布 supervisor 前置 `/cmd_vel_nav`。 |
| `unitree_cmd_vel_bridge` | 将 supervisor 输出的 `/cmd_vel` 转为 Unitree `/api/sport/request`，支持 A2/Go2/G1；默认允许输出并提供 Web 停止/恢复 gate。 |
| `unitree/unitree_api`、`unitree/unitree_go` | Unitree ROS 2 消息定义。 |
| `interface` | 自定义服务接口，例如保存地图、重定位、地图预加载、地图生成、HBA 精修。 |

导航安全栈 Task 0/1/2/3/4/5/6/7A/7B/8/9A/9B/10/11 已完成。Task 2 已由 `localizer_node` 在
`/localizer/quality` 发布每次真实 ICP 的质量结果，Task 4 已在 topo nav 最终非零速度前按
last-seen sequence、relocalize/gap epoch 边界和锁内 steady freshness fail-closed。Task 5 的
`StoppedTfDriftGuard` core 已由 Task 6 通过无 ROS `NavigationSession` 接入 Q+C 统一停车 phase：
soft 保持 action active，hard/TF 失效/观察超时 abort，两次 accepted 仍需 C/G/O/H 全部通过才
从当前位姿继续原 segment。Task 7A/7B 已在 topo nav 最终候选速度发布前接入点云
frame/布局/source+steady freshness fail-closed、front/rear/left/right 平移 ROI 和非零 `wz`
旋转 swept ROI。Task 8 已由无 ROS `SafetyCoordinator` 统一融合 Q/C/G/P/O/H 证据，并由
topo nav 发布 `/topo_nav/safety_status` 与 `/topo_nav/safety_event`；hard 或异源两票锁定会零速失败，
O 障碍保持 stop-wait 并冻结 P。Task 9A 已为每个 action 分配单调 `route_id`，真实 segment 从
1 开始发布 `/topo_nav/route_context`，并把 fallback `SegmentController` 输出包进
`CommandSourceSelector`；当前没有 local planner 消费者时 fallback 导航行为保持不变。
Task 9B 已把运行中的 `/navigate_to_node` action 类型从 `unitree_topo_nav/action/NavigateToNode`
原子迁移到 `unitree_navigation_msgs/action/NavigateToNode`，并同步 Web/FastAPI action client；旧
topo action 定义已删除，不并行暴露两种同名 action type。Task 10 已新增 `unitree_navigation`
聚合包和 `unitree_navigation_bringup` G1/Go2 统一 launch/profile：
通用入口为 `navigation.launch.py`，profile wrapper 为 `navigation_g1.launch.py` 与
`navigation_go2.launch.py`。Task 10 只做装配和启动期校验，不创建
`unitree_local_planner`。Task 11 已把 Web/FastAPI 导航启动入口切到
`unitree_navigation_bringup navigation_g1/go2.launch.py`，managed 模式由 bringup 同时启动 localizer 和
topo nav，external 模式以 `start_localizer=false` 连接终端已有 localizer；Web 默认启动
`start_safety_supervisor=true` 和 `start_bridge=true`。Web 已订阅并通过 `/api/status` 暴露 `/topo_nav/safety_status` 与
`/topo_nav/safety_event`，导航页会显示 state/phase、Q/C/G/P/O/H、fault、route/segment 和最新事件。

Task 8/9A/10/11/12 的自动化证据仍主要来自 bridge-off/test；2026-09-02 起正式入口默认打开受 supervisor
门控的 bridge，用于后续实机验证。四向镜像 ROI、旋转 footprint、传感器盲区、阈值和 RouteContext
走廊参数仍未实机标定，因此不能宣称达到 production 或无人值守安全基线。
后续实施状态以根 `AGENTS.md` 和 `docs/context/拓扑导航元包式安全栈-详细实施计划.md` 为准。

2026-09-02 已新增 Web 复合拓扑与两图热切换：用两张地图共同点的完整 `xyz/rpy` 计算
`T_map1_map2`，生成 `composite_topologies/<name>/topology.json`，节点以 `_map1/_map2` 后缀隔离。
跨图运行先预加载两张 PCD，到共同点停车后直接使用目标图已记录共同点的完整 6D 初值激活目标地图，
并单独校验源图实际停车残差；超过 test 上限时保持停车失败。等待新鲜 healthy tracking，
再切换 component topology 并发送第二段 action。该能力已做 bridge-off 自动化和前端视口验证，未做实机运动。

2026-09-03 增加跨图热切换专用 rough ICP 阈值：localizer 仅在 `/localizer/relocalize` 请求使用显式
`z/roll/pitch` 且目标 PCD 不同于当前 active map 时启用 `map_switch_rough_score_thresh`。A2 普通
`rough_score_thresh` 保持 `0.25`，切图 rough 阈值为 `0.35`，refine 与最终修正量门限不随之放宽。
Web 复合切图调用 `/localizer/relocalize` 的 service RPC 超时由 `5s` 提高为 `20s`。

2026-09-03 手动 `/localizer/relocalize` 请求增加 LIO readiness 等待：如果请求到达时同步
`body_cloud + lio_odom` 还没有满足连续有效组数或 freshness 要求，localizer 会在
由现有 readiness 参数推导出的内部等待窗口内等待新输入，ready 后自动把同一次请求入队，避免 Web 第一次
点击只收到 `LIO_NOT_READY`、必须再点一次。超时后返回带具体原因的 `LIO_NOT_READY`，Web 黄色提示改为
`Relocalization request rejected`；本次不新增 YAML 参数。

2026-09-03 修复 localizer 滑动 submap 的时间到期强制重建：正常 tracking 只按配置周期检查
当前位置到上一次成功建图中心的累计平面位移，位移未达到阈值时持续复用原 target；完整地图激活、
显式重定位和硬有效范围仍立即重建。A2 当前为每 5 秒检查、累计 8 米刷新、16 米硬上限。普通刷新查询
失败且旧 submap 仍有效时继续使用旧 target，避免一次局部查询失败直接产生质量中断。该行为尚待实机
日志确认静止阶段 `submap_id` 不再变化。

2026-09-04 补强 Web 复合拓扑切图与实时显示：目标图重定位第一次 quality rejected 或健康恢复失败后，
Web 只再发送一次相同的目标共同点完整 `xyz/rpy`，两次失败继续 fail-closed。复合页面复用普通导航页
的实时 odom/path/world/body cloud 轮询，按 map1/map2 的 `transform_to_reference` 在 Three.js 父组中
完成 6D 显示变换；切图后保留并冻结源图点云和实际路径，目标图使用新 visual-session baseline 继续
累计，每图实时 world cloud 上限 11 万点。该改动不修改 localizer ICP、topo nav、安全门或 bridge。

## 2. FAST-LIO2 配置

G1 主配置：

```text
fastlio2/config/fastlio_g1.yaml
```

Go2 主配置：

```text
fastlio2/config/fastlio_go2.yaml
```

三种机器人使用相同的显式 frame 配置结构：

```yaml
lidar_frame: lidar
body_frame: body
world_frame: odom
publish_stamp_as_ros_time: false
publish_lidar_to_body_tf: true
```

统一 TF 和点云含义：

```text
odom -> body      # FAST-LIO2 动态位姿
body -> lidar     # lidar_to_body_xyz/rpy 对应的静态传感器外参
```

`/fastlio2/body_cloud` 在发布前使用同一组 `lidar_to_body_xyz/rpy` 把 LiDAR 点值转换到
`body`，消息 `frame_id` 也统一为 `body`。G1 当前使用绕 X 轴 `pi` 的旋转；A2 和 Go2 当前使用
单位外参。`r_il/t_il` 仍是 LiDAR 到 IMU 的 IESKF 内部外参，不再作为 `body_cloud` 转换外参。
源码已删除 `body_base_frame` legacy 路径；缺少 `lidar_frame` 或显式 LiDAR-to-body 外参的旧 YAML
会在启动时失败，不能再静默切换转换语义。

A2、G1、Go2 的 IMU 输入均按实测归一化 `1g` 处理，统一配置为
`imu_acc_scale: 9.7913`。IESKF 的重力模长、默认重力向量和节点缺少 YAML 时的默认缩放也使用
同一个 `9.7913m/s^2` 基准，避免输入加速度与滤波器重力模型不一致。实机启动后应先静止确认缩放后
加速度模长接近 `9.7913m/s^2`；若某个驱动已经输出 `m/s^2`，则该 profile 不能使用此缩放值。

A2 当前采用 chen 分支的 MID360 实机接口：`/livox/imu`、`/livox/lidar`、
`lidar_msg_type: livox_custom`、`lidar_frame: lidar`、`body_frame: body`，并发布
`body -> lidar` 静态 TF。其 LiDAR 到 IMU 平移外参为
`t_il: [-0.011, -0.02329, 0.04412]`。A2 localizer 使用 `update_hz: 1.0`，避免以 `10Hz`
连续修正 `map -> odom`；本次不保留额外的执行方向反转门。

## 3. 可视化降负载

算法消费者继续使用：

```text
/fastlio2/body_cloud
/fastlio2/lio_odom
```

RViz 显示使用降采样流：

```text
/fastlio2/viz_body_cloud
/fastlio2/viz_world_cloud
/fastlio2/lio_path
```

调节位置在 `fastlio2/config/fastlio_g1.yaml` 或 `fastlio2/config/fastlio_go2.yaml`：

```yaml
visual_publish_period: 0.2
visual_cloud_resolution: 0.3
path_publish_period: 0.2
path_max_size: 5000
```

不要为了 RViz 流畅而改小 `/fastlio2/body_cloud` 的算法点云质量；PGO、localizer 和
`unitree_topo_nav` 的四向平移停障检测都依赖它。

Web 前端没有 RViz 的 TF 树能力，因此网页 3D 可视化不再在浏览器里做 `body/odom -> map`
坐标变换。`unitree-b2-slam-web` 后端会用 ROS TF 优先把 odom、path、viz 点云转到
`map` frame；建图阶段如果还没有 `map -> odom`，则退回 `odom` frame 显示。
接口会返回 `source_frame`、`display_frame`、`transform_applied` 和 `transform_error`，用于现场判断是否已经和 PCD 地图对齐。

Web 拓扑编辑和导航运行上下文已经分离：拓扑编辑页按 `map_name` 修改指定地图的
`topology.json`，不会隐式切换导航页当前使用的地图；导航发目标前会恢复到
`start_navigation` 绑定的 `active_navigation_map_name`。拓扑边会保留 C++ 导航栈使用的
`weight`、`bidirectional`、`obstacle_policy` 和 `gait` 字段。

## 4. 编译

从 `src` 的上一级执行：

```bash
cd /home/lsu/test_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

只编译主链路包：

```bash
cd /home/lsu/test_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select interface unitree_api unitree_go livox_ros_driver2 fastlio2 pgo hba localizer unitree_topo_nav unitree_cmd_vel_bridge \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 5. 启动 MID360 驱动

先检查 `livox_ros_driver2/config/MID360_config.json` 中主机 IP、雷达 IP 和网口配置，然后启动：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

## 6. 单独运行 LIO

G1：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch fastlio2 fastlio_g1.launch.py
```

不启动 RViz：

```bash
ros2 launch fastlio2 fastlio_g1.launch.py rviz:=false
```

Go2：

```bash
ros2 launch fastlio2 fastlio_go2.launch.py
```

## 7. PGO 建图与保存

G1 PGO 启动入口：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch pgo pgo_g1.launch.py
```

Go2 PGO 启动入口：

```bash
ros2 launch pgo pgo_go2.launch.py
```

`pgo_g1.launch.py` / `pgo_go2.launch.py` 常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_lio` | `true` | 是否同时启动 FAST-LIO2。 |
| `rviz` | `true` | 是否启动 PGO RViz。 |
| `lio_config_file` | `fastlio_g1.yaml` 或 `fastlio_go2.yaml` | FAST-LIO2 配置。 |
| `pgo_config_file` | `pgo_g1.yaml` 或 `pgo_go2.yaml` | PGO 配置。 |

回环检测只在对应的 PGO YAML 中控制：

```yaml
loop_detection_mode: 3
```

- `0`：关闭回环，保留关键帧、相邻里程计约束、普通位姿图更新和地图保存。
- `1`：只使用原有位置半径候选，适合累计漂移小的场景。
- `2`：室内多楼层 NDT-Map-Code 模式；当前 5 帧 LIO 局部子图生成描述子和 yaw 初值，
  排除与历史 target 共享关键帧的候选，再执行双向多分辨率 NDT、连续 4 关键帧 SE(3) 修正
  统计一致性、完整 SE(3) 试优化和保守 Huber 因子；不设绝对 xyz/z/yaw 拉回上限，不生成
  或搜索 Scan Context。
- `3`：位置和 Scan Context 分别执行 ICP，并对通过目标做同一/相近关键帧交叉仲裁。

模式 `2/3` 都复用现有 PGO 关键帧的 `/fastlio2/body_cloud`，但候选描述子彼此独立：模式 2 使用
NDT-Map-Code，模式 3 使用 Scan Context。模式 `2` 不使用 `floor_id`、固定高度或楼梯斜率状态；
关键帧始终保存并参与候选索引。模式 2 的主要参数是 `ndtmc_voxel_resolution`、
`ndtmc_distance_threshold`、`ndt_resolutions`、`ndt_fitness_threshold` 和
`loop_confirm_keyframes`；SE(3) 一致性从已有 NDT 分辨率、fitness 和子图尺度估计统计不确定度，
不新增绝对米数或角度参数。
模式 `3` 的位置目标描述子交叉阈值在内部使用主阈值两倍，
不会放宽 ICP。为避免长路线漏掉真实旧地点，内部常规 ring-key 预筛扩大到 200，并每 25 个关键帧
做一次全历史描述子比较；逐 sector cosine 提高部分视野下的召回，候选再按连续历史段聚类。单帧 ICP
失败时会以当前帧和前 4 个关键帧组成的 source 子图重试，但不新增 YAML 参数，也不改变主描述子
阈值。旧 `enable_loop_closure=false/true` 分别兼容映射为模式 `0/1`；修改配置后需重启 PGO。
详细参数、仲裁日志和不依赖 rosbag 的 MID360 人工测试流程见
[`pgo/README.md`](pgo/README.md)。

保存地图：

```bash
ros2 service call /pgo/save_maps interface/srv/SaveMaps \
"{file_path: '/home/lsu/lsu_ws/map/test5f_nav2', save_patches: true}"
```

说明：当前工作区保留的是 G1 适配后的 PGO 本体滤除和现有 PGM 生成逻辑；没有同步旧工作区中有问题的 2.5D 灰度 PGM 生成器。

## 8. HBA 离线精修

使用前修改：

```text
hba/config/hba.yaml
```

关键字段：

```yaml
input_maps_path: "/home/lsu/lsu_ws/map/lsu5102/"
save_pcd_path: "/home/lsu/lsu_ws/map/lsu5102/hba_perfect_map.pcd"
```

启动：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch hba hba_launch.py
```

## 9. ICP 重定位

启动 localizer：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch localizer localizer_launch.py \
  robot_profile:=g1 \
  map_dir:=/home/lsu/lsu_ws/map/test5f_nav2 \
  map_basename:=pgo_global_map
```

也可以直接传地图前缀，不带后缀：

```bash
ros2 launch localizer localizer_launch.py \
  robot_profile:=g1 \
  map:=/home/lsu/lsu_ws/map/test5f_nav2/pgo_global_map
```

G1 localizer 配置：

```bash
ros2 launch localizer localizer_launch.py \
  robot_profile:=g1 \
  map:=/home/lsu/lsu_ws/map/lsu11/pgo_global_map
```

## 10. 自定义拓扑导航

自定义拓扑导航负责读取 `topology.json`、规划拓扑路径、发布 `/cmd_vel_nav`，并执行 localizer
tracking quality、同 stamp TF 连续性停车 phase 与点云健康/平移和旋转 ROI 的 fail-closed 门控。
Task 12 `nav_safety_supervisor` 再检查 Q/C/O/H、RouteContext freshness 和 route/segment 一致性，
发布最终 `/cmd_vel`。重定位仍由 `localizer_launch.py` 启动，实机速度下发仍由
`unitree_cmd_vel_bridge` 负责。

Web 的复合拓扑不把两张 PCD 做 ICP 拼接，也不把复合 JSON直接交给 `unitree_topo_nav`。它只在 Web
业务层规划跨图节点序列；运行时 topo nav 始终加载当前 component map 的原始 `topology.json`，地图切换
发生在两段 action 之间。localizer 激活目标图时会同步替换 sliding-submap 的 full-map 索引并清空旧图
target；异步重定位请求用 `request_id` 隔离，旧请求不能覆盖新请求。具体目录、API 和状态机见
`unitree-b2-slam-web/README.md`。

先启动 localizer，并完成 `/localizer/relocalize` 与 `/localizer/relocalize_check`：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch localizer localizer_launch.py \
  robot_profile:=g1 \
  map:=/home/lsu/test_ws/src/unitree-b2-slam-web/maps/lab_01/pgo_global_map
```

再启动拓扑导航 dry-run，不下发实机速度：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch unitree_topo_nav topo_nav_g1.launch.py \
  topology_file:=/home/lsu/test_ws/src/unitree-b2-slam-web/maps/lab_01/topology.json \
  start_g1_bridge:=false
```

需要 bridge-off 启动装配验证时必须显式关闭：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch unitree_navigation_bringup navigation_g1.launch.py \
  map_dir:=/home/lsu/test_ws/src/unitree-b2-slam-web/maps/lab_01 \
  start_bridge:=false
```

`unitree_navigation_bringup` 默认 `start_bridge=true`、`start_safety_supervisor=true`、
`start_local_planner=false`。`safety_profile:=production` 在 A2/G1/Go2 profile 未标定
`thresholds_calibrated=true` 前仍会启动期失败；当前默认 `test` profile 用于实机联调，不代表 production。
当前 Web 已使用 bringup 启动完整速度链，导航页和复合拓扑页均可随时停止/恢复 bridge motion gate。

常用接口：

```text
/navigate_to_node
/topo_nav/set_topology_file
/topo_nav/plan_path
/topo_nav/record_waypoint
```

Web 后端会在“启动拓扑导航”时默认启动 `unitree_navigation_bringup navigation_g1.launch.py`，Go2 使用
`navigation_go2.launch.py`；发目标前仍调用 `/topo_nav/set_topology_file` 重载最新拓扑。

## 11. Unitree 速度桥

Go2：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch unitree_cmd_vel_bridge go2_cmd_vel_bridge.launch.py
```

G1：

```bash
source /home/lsu/test_ws/install/setup.bash
ros2 launch unitree_cmd_vel_bridge g1_cmd_vel_bridge.launch.py
```

固定速度烟测命令：

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.2}}" \
--rate 10
```

bridge 行为边界：

```text
订阅 /cmd_vel
重复发布最新速度
超时发布零速度
节点退出前发布零速度
Web 停止时持续发布零速度并丢弃 /cmd_vel
Web 恢复后继续转换最新 /cmd_vel
```

Web 使用 `/cmd_vel_bridge/set_motion_enabled` 控制桥的最终输出；停止速度不会取消导航 action，也不会
停止 topo nav、supervisor、localizer 或建图进程。

## 13. 常用检查

话题：

```bash
ros2 topic hz /fastlio2/body_cloud
ros2 topic hz /fastlio2/viz_body_cloud
ros2 topic hz /fastlio2/lio_odom
ros2 topic echo /api/sport/request
```

TF：

```bash
ros2 run tf2_ros tf2_echo odom body
ros2 run tf2_ros tf2_echo body lidar
ros2 run tf2_ros tf2_echo map odom
```

localizer 是否成功：

```bash
ros2 service call /localizer/relocalize_check interface/srv/IsValid "{code: 0}"
```

## 14. 配置索引

| 文件 | 用途 |
| --- | --- |
| `fastlio2/config/fastlio_g1.yaml` | G1 MID360 LIO 配置。 |
| `fastlio2/config/fastlio_go2.yaml` | Go2 MID360 LIO 配置，雷达与 body 重合。 |
| `pgo/config/pgo_g1.yaml` | G1 PGO、地图保存、本体滤除和当前 PGM 参数。 |
| `pgo/config/pgo_go2.yaml` | Go2 PGO、地图保存、本体滤除和当前 PGM 参数。 |
| `hba/config/hba.yaml` | HBA 离线优化参数。 |
| `localizer/config/localizer_g1.yaml` | G1 ICP 重定位参数。 |
| `localizer/config/localizer_go2.yaml` | Go2 ICP 重定位参数。 |
| `unitree_topo_nav/config/topo_nav_g1.yaml` | G1 拓扑导航控制、障碍 ROI、等待次数和精度参数。 |
| `unitree_topo_nav/config/topo_nav_go2.yaml` | Go2 拓扑导航控制、障碍 ROI、等待次数和精度参数。 |
| `unitree_cmd_vel_bridge/config/go2.yaml` | Go2 `/cmd_vel` 桥参数。 |
| `unitree_cmd_vel_bridge/config/g1.yaml` | G1 `/cmd_vel` 桥参数。 |

## 15. 注意事项

- A2/G1/Go2 均显式区分 `lidar` 与 `body`，发布 `body -> lidar` 静态 TF；G1 使用绕 X 轴
  `pi` 的轴向变换，A2/Go2 当前使用单位外参。
- PGO 的 `body_filter_min/max` 已在 YAML 中，G1 改 `pgo/config/pgo_g1.yaml`，Go2 改 `pgo/config/pgo_go2.yaml`。
- RViz 显示用 `viz_*`，算法输入仍保持 `/fastlio2/body_cloud`。
- Go2/G1 bridge 已合并到 `unitree_cmd_vel_bridge`，不要再依赖旧 `go2_controller`。
