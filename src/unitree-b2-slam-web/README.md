# Unitree B2 SLAM Web

面向 Unitree 机器人实机部署的 ROS2 Web 控制台，用浏览器完成地图管理、建图、地图预览、导航启动、重定位初始化、拓扑编辑和 3D 可视化。

当前版本只连接真实 ROS2 接口，不再提供模拟后端。后端启动时需要 ROS2、工作空间、`pgo`、`fastlio2`、`localizer`、`interface`、`unitree_navigation_msgs`、`unitree_navigation_bringup`、`unitree_topo_nav`、`unitree_nav_safety` 和 `unitree_cmd_vel_bridge` 等包都可用。Task 9B 已把 Web 的 `/navigate_to_node` action client 切到 `unitree_navigation_msgs/action/NavigateToNode`；Task 11 已把 Web 导航进程入口切到 `unitree_navigation_bringup`，并展示 `/topo_nav/safety_status` 与 `/topo_nav/safety_event`；Task 12 已新增独立 supervisor。当前 Web 实机入口默认同时启动 supervisor 和 bridge，并默认允许 bridge 输出。

## 当前功能

- 地图管理：扫描 `unitree-b2-slam-web/maps` 下已有地图，显示地图名、文件状态、大小、patch 数量和修改时间。
- 地图预览：点击已有地图后，在网页 3D 视图中加载 `pgo_global_map.pcd`；大点云由后端按 PCD 文件顺序等比例抽样，不再只取文件开头。导航页与拓扑编辑页按地图名和 `modified_at` 共享最多 20 万点的内存预览缓存，切换 Tab 不重复下载；地图删除、建图停止、版本变化或手动刷新会使对应缓存失效。
- 地图删除：只允许删除默认地图目录下的地图文件夹，后端会直接删除整个地图目录树，避免只删 PCD 后遗留拓扑或 patches。
- 新建地图：从右侧抽屉填写地图名和建图参数，地图名就是生成的文件夹名。
- 建图控制：点击开始后启动 `ros2 launch pgo pgo_g1.launch.py`；点击停止后调用 `/pgo/save_maps` 保存地图并关闭建图 launch。
- 建图实时渲染：建图运行中，“建图/地图”页会轮询 `/api/ros/odom`、`/api/ros/trajectory` 和 `/api/ros/viz-cloud`，显示 FAST-LIO 降采样点云；后端会先按 TF 把 odom、path 和点云转到可显示坐标系。world cloud 接口只返回最新帧，浏览器按时间戳和体素累计一小时，避免每次轮询重复传输历史帧；全局点云暗色稀疏显示，当前帧 body 点云亮色显示。`/api/status.visualization_health` 会区分世界点云未到达、空点云与 TF 转换失败。
- 拓扑导航启动：选择地图后可选择 Web 管理的 `localizer`，或连接终端/RViz 已启动的唯一 `localizer`；默认使用 `robot_profile:=g1` 并启动 `ros2 launch unitree_navigation_bringup navigation_g1.launch.py`，传 `robot_profile:=go2` 时改用 `navigation_go2.launch.py`，不再启动 Nav2。
- 进程清理：后端正常退出、收到 FastAPI shutdown 或 Python 正常退出时，只停止 Web 启动的 `unitree_navigation_bringup` 和建图 launch；external localizer 不会被 Web 停止。
- 导航重定位：在地图预览中点击并拖动设置 `x/y/yaw`，也可填写地图坐标系下的可选 `z`，调用 `/localizer/relocalize` 后再用 `/localizer/relocalize_check` 检查是否锁定。z 留空时保留实时 LIO 高度；显式填写时使用该高度，包括 `z=0`；`roll/pitch` 继续使用实时 LIO 姿态。若 localizer 已启动但 LIO 同步输入尚未满足 readiness，service 会在内部等待窗口内等待新输入并自动入队，不要求用户再次点击；超时后前端显示 localizer 返回的具体 `LIO_NOT_READY` 原因。
- 单点调试导航：重定位锁定后，可从 Web 发送一个目标节点；正式任务序列由上层业务层调用后端接口。
- 导航状态：后端缓存 `/navigate_to_node` action 的 accepted、moving、result 和停障等待次数，并订阅 `/topo_nav/safety_status` 与 `/topo_nav/safety_event`；前端通过 `/api/status` 显示当前目标、剩余距离、停障次数、state/phase、Q/C/G/P/O/H、fault、route/segment 和最新 safety event。一次业务导航建立独立实时可视化会话；结束、失败、拒绝或停止后，导航页会清空本次 path、world/body 点云，下一次任务不会复用旧帧。
- 速度桥停止/恢复：导航页和复合拓扑页都提供“停止速度”和“恢复速度”按钮，只切换
  `unitree_cmd_vel_bridge` 的最终宇树输出；停止时不取消 action、不停止 topo nav/supervisor/localizer，
  恢复后继续消费 supervisor 输出的 `/cmd_vel`。导航启动成功后默认处于“已开启”。
- 拓扑编辑：维护指定地图目录下的 `topology.json`，遥控器移动到位后记录当前 `map -> body` 的 `xyz/rpy` 为航点，并手动编辑拓扑边；编辑页不会隐式改变“用于导航”的当前地图。
- 复合拓扑：选择两张已有拓扑地图及各自的共同物理点，根据完整 `xyz/rpy` 计算两图 6D 相对位姿，
  生成独立复合拓扑 JSON；前端把两张 PCD、后缀节点、黄色共同点和虚拟切换边渲染到同一坐标系。
  复合导航期间复用普通导航页的 700ms 实时数据轮询，并按 component map 分组保留 world/body 点云和
  实际路径；切图后源图点云与路径冻结保留，机器人标记只显示当前图位姿，目标图实时层继续累计。
- 跨图热切换：仅支持 Web 管理的 localizer。导航前预加载两张 PCD，到达共同点后停车并关闭原本已开启的
  bridge gate；用 `odom -> body` 连续观察确认机体稳定后，再读取 `map -> body`，以目标图共同点的
  直接使用目标图已记录的共同点完整 `xyz/rpy` 作为 ICP 初值，同时单独校验源图实际停车残差；超过 test 上限时保持停车失败。
  每次切图最多尝试两次；第一次 quality rejected 或持续 healthy tracking 恢复失败后，Web 会重新发送
  一次完全相同的目标共同点 `xyz/rpy`，不根据失败结果修改 seed，也不放宽 ICP 阈值。只有收到本次新 sequence
  的 relocalize accepted 且 tracking 连续 healthy 后，才切换 component topology、恢复原 gate 状态并发送
  第二段目标。切图调用 `/localizer/relocalize` 的 service RPC 超时为 `20s`，后续质量恢复确认仍由
  `/localizer/quality` 驱动。
- 实时可视化：显示 FAST-LIO odom、path、body/world 点云，以及 PCD 静态地图；浏览器只负责绘制，坐标变换由后端 TF 完成。导航地图预览只叠加后端明确标记为 `map_coordinate_ready` 的实时层，避免 `odom/body` 覆盖层与静态 PCD 混用。
- 页面状态保活：已访问过的主页面不会因切换到“诊断”等 Tab 而卸载，导航地图、重定位位姿、拓扑选择和任务状态不会被 Tab 切换重置。

## 地图目录约定

默认地图根目录固定为：

```text
unitree-b2-slam-web/maps
```

每个地图是一个独立文件夹，文件夹名就是地图名：

```text
unitree-b2-slam-web/maps/
└── lab_01/
    ├── pgo_global_map.pcd
    ├── pgo_global_map.yaml
    ├── pgo_global_map.pgm
    ├── poses.txt
    └── patches/
```

复合拓扑单独保存在：

```text
unitree-b2-slam-web/composite_topologies/
└── <composite_name>/
    └── topology.json
```

目录中不复制 PCD。JSON 保存两张源地图的名称、目录、PCD/topology 绝对路径、源文件签名、
`transform_to_reference`、后缀节点和共同点切换边。`map1` 是参考坐标系，`map2` 变换为：

```text
T_map1_map2 = T_map1_anchor * inverse(T_map2_anchor)
```

源 PCD 或 `topology.json` 的路径、大小或修改时间变化后，复合拓扑标记为 stale，必须重新生成后才能导航。

PCD/YAML/PGM 文件名保持统一，不在前端单独改名。默认配置在：

```text
backend/config/slam_web.yaml
```

关键字段：

```yaml
map_root: maps
map_basename: pgo_global_map
global_map_name: pgo_global_map.pcd
navigation_launch_file: navigation_g1.launch.py
```

## 启动方法

后端建议使用项目内虚拟环境：

```bash
cd ~/test_ws/src/unitree-b2-slam-web/backend
source /opt/ros/humble/setup.bash
source ~/test_ws/install/setup.bash
source .venv/bin/activate
python3 main.py
```

如果部署在 ROS 2 Foxy 设备上，可以改为：

```bash
source /opt/ros/foxy/setup.bash
source ~/test_ws/install/setup.bash
source .venv/bin/activate
python3 main.py
```

Foxy 默认 Python 3.8。后端公共代码使用 `typing.Optional` 表示可选路径，避免 Python 3.10 才支持的
`Path | None` 在导入阶段触发 `TypeError`；同一写法也兼容 Humble 的 Python 3.10。

后端启动子进程时会优先使用 `UNITREE_ROS_SETUP`；未设置时按当前 `ROS_DISTRO` 推导 `/opt/ros/<distro>/setup.bash`。

前端：

```bash
cd ~/test_ws/src/unitree-b2-slam-web/frontend
npm install
npm run dev
```

默认访问：

```text
http://localhost:5173/
```

前端默认连接：

```text
http://localhost:8000/api
```

如果浏览器不在机器狗本机运行，可以设置：

```bash
VITE_API_BASE_URL=http://<robot-ip>:8000/api npm run dev -- --host 0.0.0.0
```

## 使用流程

### 1. 地图管理和预览

打开“建图/地图”页：

1. 页面会自动扫描 `unitree-b2-slam-web/maps`。
2. 点击地图卡片可以加载 `pgo_global_map.pcd` 并预览地图；如果 PCD 点数超过前端上限，后端先按 header 计算总点数，再按文件顺序比例抽样，未超过上限则全量返回。导航页与拓扑编辑页使用最多 20 万点并共享同一份版本缓存；建图/地图页仍使用自己的轻量预览。前端 API client 不设置固定 10 秒超时，避免大 PCD 预览请求被浏览器端提前中断。
3. 点击“用于导航”会把该地图设为后续导航和重定位默认地图。
4. 点击删除会删除该地图文件夹；建图、导航运行中，或 ROS graph 中仍有 `/localizer/localizer_node`、`/topo_nav_node` 时会拒绝删除。

只有包含 `pgo_global_map.pcd` 的文件夹会被识别为有效地图。

### 2. 新建地图

在“建图/地图”页点击“新建地图”：

1. 填写地图名称，例如 `lab_01`。
2. 保存根目录默认是 `unitree-b2-slam-web/maps`。
3. 最终保存目录会显示为 `maps/lab_01`。
4. 点击“开始建图”后，后端启动：

```bash
ros2 launch pgo pgo_g1.launch.py use_lio:=true rviz:=false lio_config_file:=fastlio_g1.yaml pgo_config_file:=pgo_g1.yaml
```

点击“停止建图”后，后端会先调用：

```text
/pgo/save_maps
```

保存到本次地图文件夹，然后关闭建图 launch。

建图运行期间，地图预览区域自动切换成实时建图视图：

- `/fastlio2/viz_world_cloud`：后端每次只提供最新 world 帧，前端按 header stamp 去重、按体素累计并用暗色显示，点云保留 3600 秒。
- `/fastlio2/viz_body_cloud`：作为当前局部点云，前端按 odom 位姿转换后用亮色显示。
- `/fastlio2/lio_odom` 和 `/fastlio2/lio_path`：用于显示当前位姿、轨迹和把 body 点云放到世界坐标。

如果页面显示“实时建图”但点数一直为 0，先在后端同一终端确认 `go2` DDS 环境已经生效，并检查 `/livox/lidar`、`/livox/imu` 和 `/fastlio2/viz_*` 话题是否有频率。

建图页的世界点云状态有三种可区分结果：

- “世界点云未收到”：后端没有收到 `/fastlio2/viz_world_cloud`，优先检查 FAST-LIO 发布开关、ROS graph 和 DDS。
- “世界点云 TF 失败”：点云已到达，但转换到展示 frame 失败；状态栏会显示 source/display frame 与错误文本。
- “世界点云已收到”：后端收到的最新帧点数会显示在状态栏；前端仍可能因自身稀疏化显示更少点。

关闭后端时，正常的 `Ctrl+C`、FastAPI shutdown 或 Python 正常退出会触发清理，停止 Web 后端持有的 ROS launch 进程。若使用 `kill -9` 或系统强制断电，Python 没有机会执行清理，现场重新测试前应先检查并清理残留：

```bash
pgrep -af "localizer_launch.py|topo_nav_(g1|go2).launch.py|pgo_g1.launch.py|localizer_node|topo_nav_node"
ros2 node list | grep -E "localizer|topo"
```

### 3. 拓扑导航和重定位

打开“拓扑导航与重定位”页：

> 点击“启动拓扑导航”会默认启动 supervisor、速度桥并打开 bridge motion gate。实机周围必须留出安全
> 空间，并确保页面上的“停止速度”可操作；需要无运动检查时应通过后端参数显式设置
> `start_g1_bridge=false`。

1. 选择一个已有地图。
2. 页面会加载该地图最多 20 万点的 PCD 预览；导航页和拓扑编辑页共享按 `map_name + modified_at` 校验的内存缓存，切回页面时只刷新拓扑点边，不重置重定位锁和目标选择。
3. 选择定位源后点击“启动拓扑导航”。

   - “Web 启动定位”由后端通过 `unitree_navigation_bringup` 启动 localizer 和 topo nav，后端负责整个 bringup launch 的生命周期。
   - “连接终端定位”要求 ROS graph 中恰好存在一个 `/localizer/localizer_node`；后端以 `start_localizer:=false` 启动 bringup，只启动 topo nav，不会停止该 localizer。

   两种方式使用同一运行 profile：

```bash
ros2 launch unitree_navigation_bringup navigation_g1.launch.py \
  map_dir:=<map_dir> \
  topology_file:=<map_dir>/topology.json \
  start_localizer:=true \
  start_safety_supervisor:=true \
  start_bridge:=true
```

该 bringup launch 提供 `map -> body` 定位、拓扑规划、Q/C 停车恢复、结构化
`/topo_nav/safety_status` / `/topo_nav/safety_event`、`/topo_nav/route_context` route/segment 上下文、
直线段控制、按最终候选平移 ROI 与旋转 swept ROI 停障等待、`/cmd_vel_nav` 候选速度和 supervisor
最终 `/cmd_vel` 输出。当前 Web 使用
`unitree_navigation_msgs/action/NavigateToNode` 调用 `/navigate_to_node`；Web 默认
`start_safety_supervisor=true`、`start_bridge=true`，bridge 的 motion gate 也默认开启。没有新鲜且一致的
安全证据时 supervisor 仍只发布零速度。

启动前后端会检查 ROS graph。managed 模式发现已有 localizer 时会拒绝重复启动；external 模式要求恰好一个 localizer；无论哪种模式，只要已有 `/topo_nav_node` 都会拒绝重复启动。

4. 在右侧输入或在 3D 静态 PCD 地图上点击拖动设置初始 `x/y/yaw`，多楼层地图可选填地图坐标系下的 `z`。留空 z 与 RViz `2D Pose Estimate` 一致，使用实时 LIO 高度；填写 z 时后端设置 `use_z=true`，显式 `0` 不会被当成“未填写”。`roll/pitch` 仍使用实时 LIO 姿态。
5. 点击“发送重定位”，后端调用：

```text
/localizer/relocalize
```

6. 点击“检查锁定”，后端调用：

```text
/localizer/relocalize_check
```

7. 定位锁定后，可用“目标节点调试”发送单个目标；后端发目标前会切回导航启动时绑定的地图，并调用 `/topo_nav/set_topology_file` 重载该地图的最新 `topology.json`。
8. 页面会显示 action 运行态，例如 `planned/moving/reached/blocked`、当前节点、目标节点、剩余距离和停障等待次数，并显示 safety state/phase、Q/C/G/P/O/H、fault、route/segment 和最新事件编号。
9. 真正发送目标后，导航页才显示该业务会话的实时 path/点云；任务结束后这些实时层自动清空，静态 PCD 地图与拓扑覆盖层保留。

### 4. 拓扑编辑

“拓扑编辑”页只维护导航节点和边：

- 用户用遥控器把机器人移动到目标位置后，点击记录当前点。
- 打点直接读取当前 `map -> body` 的 `xyz/rpy`。
- 新点到最近已有拓扑点距离必须大于等于 1m。
- 可通过节点列表按钮或 3D 地图节点点击选择拓扑点。
- 可手动添加、删除拓扑边；边长和 `weight` 默认按节点欧式距离计算，默认 `bidirectional=true`、`obstacle_policy=stop_wait`、`gait=normal`。
- 页面会叠加实时 FAST-LIO 降采样点云，方便打点和连边时确认当前环境。
- 页面与导航页共享最多 20 万点的静态 PCD 预览缓存；“刷新”会清除当前地图缓存并重新下载，地图仍存在时不会因普通操作强制跳回后端默认地图。
- Web 不再创建导航任务；任务构建和节点序列由上层业务层负责。
- 拓扑数据保存到指定地图目录的 `topology.json`，重启后按选中地图自动加载。
- 拓扑编辑接口会显式传入 `map_name`，不会为了编辑拓扑而覆盖导航页当前选中的地图。

### 5. 复合拓扑与跨图导航

打开“复合拓扑”页：

1. 选择两张不同地图，并分别选择代表同一物理位置的拓扑点；两个点都应由现场打点记录完整 `xyz/rpy`。
2. 填写复合拓扑名称并生成。所有节点名称增加 `_map1` 或 `_map2` 后缀，两个共同点带
   `is_common_point/requires_map_switch`，并由 `edge_type=map_switch` 的零长度虚拟边连接。
3. 页面以蓝色显示 map1、橙色显示变换后的 map2、黄色显示共同点、虚线显示跨图切换边。
4. 启动其中一张 component map 的 managed 拓扑导航并完成定位锁定，再在复合页面选择目标后发送。
5. 同图目标直接使用当前 topology action；跨图目标按 `PRELOADING -> NAVIGATING_TO_SWITCH ->
   SWITCH_STOPPED -> WAITING_FOR_SETTLE -> RELOCALIZING -> QUALITY_RECOVERY -> SWITCHING_VISUAL_SESSION ->
   NAVIGATING_TO_TARGET` 执行。停车稳定判据使用 `odom -> body`，避免把 localizer 的 `map -> odom`
   校正误判为机器人仍在运动。
6. 任一预加载、重定位、质量恢复、topology 切换或第二段 action 失败，状态进入 `FAILED`，发布零速度并
   关闭已开启的 bridge gate。`stop all` 会使当前复合会话失效，迟到 action 回调不能恢复 gate 或继续发目标。
7. 自动切图直接使用目标图已记录共同点的完整 `xyz/rpy`；源图实际停车残差超过 `0.25m / 15deg`
   test 上限时 fail-closed，不进入目标图重定位。切图调用 `/localizer/relocalize` 的 service RPC
   超时为 20 秒；服务受理后，Web 再等待最多 30 秒确认本次 relocalize accepted 和连续 healthy
   tracking。失败后保持停车并使用同一共同点初值再尝试一次。
   日志前缀为 `[composite_switch]`，包含 session、attempt、初值、relocalize/tracking sequence、锁定状态和最后拒绝原因。
8. 复合导航实时层复用导航页的 `/api/ros/odom`、`/api/ros/trajectory` 和 `/api/ros/viz-cloud`，每
   700ms 并行轮询。数据仍由后端先转换到当前 component map 的 `map` frame，前端通过 Three.js 父组
   矩阵应用对应 `transform_to_reference`，不在 React 轮询中逐点复制变换。切图时源图 Geometry 冻结
   保留，目标图建立新的 visual-session baseline 后继续累计，避免历史 path 被新的 `map -> odom`
   重投影。两图实时 world cloud 各限制为 11 万点；静态双 PCD 降低透明度，实时 body cloud 保持亮黄色、
   实际路径保持绿色。

当前只支持两张地图和一个共同物理点，不做 PCD ICP 拼接，不修改原始 PCD，也未做实机热切换验收。

### 6. 可视化

“可视化”页用于查看实时建图和定位数据：

- `/fastlio2/lio_odom`：机器人里程计，后端优先用 TF 转成 `map` 下的 body 位姿。
- `/fastlio2/lio_path`：FAST-LIO 路径，后端优先转到 `map`。
- `/fastlio2/viz_world_cloud`：当前帧 world/odom 坐标点云，后端优先转到 `map`。
- `/fastlio2/viz_body_cloud`：当前帧 body 坐标点云，后端优先转到 `map`。
- 手动加载 PCD 地图后可作为静态地图层显示；超过 `max_points` 时后端按文件顺序比例抽样，保证预览覆盖整张地图。前端 axios `timeout=0`，不再按 10 秒主动取消大 PCD 加载。

注意：`viz_world_cloud` 和 `viz_body_cloud` 可能来自同一帧点云，只是原始坐标系不同。接口返回的 `display_frame=map` 表示已和 PCD 地图对齐；如果建图阶段没有 `map -> odom`，后端会退回 `display_frame=odom`，此时适合看实时建图形状，不代表已经和静态 PCD 地图对齐。

## 主要后端接口

地图管理：

- `GET /api/maps/config`
- `GET /api/maps`
- `GET /api/maps/{map_name}`
- `GET /api/maps/{map_name}/preview`
- `POST /api/maps/select`
- `DELETE /api/maps/{map_name}`

复合拓扑：

- `GET /api/composite-topologies`
- `POST /api/composite-topologies`
- `GET /api/composite-topologies/{name}`
- `DELETE /api/composite-topologies/{name}`
- `POST /api/composite-topologies/{name}/navigate`

建图：

- `POST /api/mapping/start`
- `POST /api/mapping/stop`

导航和重定位：

- `POST /api/nav/start`
- `POST /api/nav/single`
- `POST /api/nav/multi-once`
- `POST /api/nav/multi-loop`
- `POST /api/nav/pause`
- `POST /api/nav/resume`
- `POST /api/nav/stop`
- `POST /api/reloc/init`
- `GET /api/reloc/check`

速度桥：

- `POST /api/bridge/stop`
- `POST /api/bridge/run`

状态：

- `GET /api/status`
- `GET /api/feedback`

`GET /api/status` 会返回 `localization_locked`、`navigation_status`、`navigation_safety`、`latest_safety_event`、
`latest_localization_quality`、`bridge_motion_enabled`、`composite_navigation`、`navigation_visual_session`、
`visualization_health`、`active_navigation_map_name`、`active_navigation_topology_path` 和 `localizer_mode`，
供前端恢复导航门控、显示 safety state/phase/Q~H/fault、复合切换阶段、隔离业务可视化会话并诊断实时点云。

可视化：

- `GET /api/ros/odom?navigation_visual_session_id=<id>`
- `GET /api/ros/trajectory?navigation_visual_session_id=<id>`
- `GET /api/ros/viz-cloud?navigation_visual_session_id=<id>`

不带 `navigation_visual_session_id` 时三个接口保持建图/可视化页兼容行为；带该参数时仅返回该活动导航会话开始后的数据，已结束或错误的会话返回空实时层。
- `POST /api/ros/load-pcd`

## 测试

后端测试使用项目内虚拟环境：

```bash
cd ~/test_ws/src/unitree-b2-slam-web/backend
source .venv/bin/activate
python -m unittest discover -v
python -m unittest ../frontend/test_navigation_safety_status_contract.py -v
python -m py_compile map_catalog.py navigation_process.py models.py main.py ros_adapter.py mapping_process.py relocalization_process.py frontend_visualization.py
```

前端验证：

```bash
cd ~/test_ws/src/unitree-b2-slam-web/frontend
npm run lint
npm run build
```

## 项目结构

```text
unitree-b2-slam-web/
├── backend/
│   ├── config/slam_web.yaml
│   ├── main.py
│   ├── ros_adapter.py
│   ├── map_catalog.py
│   ├── composite_catalog.py
│   ├── composite_topology.py
│   ├── mapping_process.py
│   ├── navigation_process.py
│   ├── relocalization_process.py
│   ├── frontend_visualization.py
│   └── models.py
├── frontend/
│   └── src/
├── maps/
├── composite_topologies/
└── docs/
```

## 注意事项

- 后端没有模拟模式，ROS 环境不完整会直接报错。
- 机器狗部署时不要打开本机 RViz，网页 3D 视图负责显示。
- 删除地图只支持默认地图根目录下的地图文件夹；删除动作会移除整个地图目录树，包括 `pgo_global_map.pcd`、`topology.json`、`poses.txt` 和 `patches/`。
- 当前默认导航执行入口是 `unitree_navigation_bringup/navigation_g1.launch.py`；`robot_profile:=go2` 时使用
  `navigation_go2.launch.py`。Web 默认启动 supervisor + bridge 并允许 motion gate；无运动检查必须显式
  传 `start_g1_bridge=false`。Nav2 不再由 Web 导航流程启动。
- 复合跨图导航要求 `localizer_mode=managed`，且只允许两图共同点切换；stale 复合拓扑、active 普通 goal
  或 active 复合会话会被拒绝。当前没有实机切图时间、重定位成功率或运动连续性验收数据。
- 新增地图管理和导航进程文件如果提交到仓库，可能需要 `git add -f`，因为仓库根 `.gitignore` 里有 `src/unitree-b2-slam-web/` 规则。
