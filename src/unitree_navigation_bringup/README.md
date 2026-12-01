# unitree_navigation_bringup

`unitree_navigation_bringup` 提供宇树拓扑导航栈的统一 A2/G1/Go2 launch 和 profile。它只负责启动装配与参数校验，不包含规划、控制、安全判定或宇树 SDK 逻辑。

> 当前为实机联调默认：启动本 bringup 会同时启动 `nav_safety_supervisor` 和速度桥，并默认打开 bridge
> motion gate。需要只看定位、规划和速度 topic 而不向机器人下发时，必须显式传 `start_bridge:=false`。

## Launch

G1：

```bash
ros2 launch unitree_navigation_bringup navigation_g1.launch.py \
  map_dir:=/home/lsu/test_ws/src/unitree-b2-slam-web/maps/lab_01
```

Go2：

```bash
ros2 launch unitree_navigation_bringup navigation_go2.launch.py \
  map_dir:=/home/lsu/test_ws/src/unitree-b2-slam-web/maps/lab_01
```

通用入口：

```bash
ros2 launch unitree_navigation_bringup navigation.launch.py robot_profile:=g1
```

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `robot_profile` | `g1` | `a2`、`g1` 或 `go2`。 |
| `map_dir` | 空 | 地图目录；未显式设置 `topology_file` 时会使用 `<map_dir>/topology.json`。 |
| `map_basename` | `pgo_global_map` | 传给 localizer 的地图 basename。 |
| `topology_file` | 空 | 拓扑 JSON 路径；非空时覆盖 `map_dir` 推导。 |
| `topo_nav_params_file` | 空 | 可选 `unitree_topo_nav` 参数 YAML override；空值使用 profile 默认参数文件。 |
| `start_localizer` | `true` | 是否包含 `localizer_launch.py`。 |
| `start_topo_nav` | `true` | 是否包含对应 profile 的 `topo_nav_<profile>.launch.py`。 |
| `start_bridge` | `true` | 是否启动 `unitree_cmd_vel_bridge`；实机导航默认开启。设为 true 时必须同时 `start_safety_supervisor:=true`。 |
| `start_safety_supervisor` | `true` | 是否启动 Task 12 `nav_safety_supervisor`，将 `/cmd_vel_nav` 门控为最终 `/cmd_vel`；默认与 bridge 一起开启。 |
| `start_local_planner` | `false` | `unitree_local_planner` 是未来任务；设为 true 会在 launch 阶段失败。 |
| `safety_profile` | `test` | `test`、`dry_run` 或 `production`；production 要求 profile 标记 `thresholds_calibrated=true`。 |
| `use_sim_time` | `false` | 是否使用 `/clock`。 |

通用入口和 A2/G1/Go2 profile 均默认 `use_sim_time=false`，实机启动时使用 ROS 系统时间；只有回放
或仿真显式传入 `use_sim_time:=true` 时才依赖 `/clock`。

## Profile

A2/G1/Go2 profile 位于：

```text
config/profiles/g1.yaml
config/profiles/go2.yaml
config/profiles/a2.yaml
```

当前 profile 的安全阈值仍是 test 起点，`thresholds_calibrated=false`。默认开启 bridge 是为了实机联调，
不代表达到 production；`safety_profile:=production` 仍会 fail-fast，直到完成实机标定并显式更新 profile。

默认 `start_localizer=true` 和 `start_topo_nav=true`，因此启动时需要提供 `map_dir`；如果只启动 topo nav，也可以直接提供 `topology_file`。缺少必要地图参数会在 launch 阶段失败。

## 边界

- 本包不创建 `unitree_local_planner`。
- 本包默认启动独立 supervisor 和 bridge，正式速度链固定为
  `unitree_topo_nav -> /cmd_vel_nav -> nav_safety_supervisor -> /cmd_vel -> unitree_cmd_vel_bridge`。
- bridge 的 motion gate 默认开启，但 supervisor 在命令、状态、路线或定位质量证据不满足时仍输出零速度。
- 需要无运动演练时必须显式设置 `start_bridge:=false`；只关闭 supervisor 而保留 bridge 会在启动阶段失败。
- `start_bridge:=true` 必须同时设置 `start_safety_supervisor:=true`，避免 bridge 直接消费未经独立 supervisor 门控的速度。
- Web/FastAPI 当前通过本包的 `navigation_g1.launch.py` 或 `navigation_go2.launch.py` 启动导航；managed
  模式由同一 bringup launch 管理 localizer+topo nav，external 模式以 `start_localizer:=false` 连接已有 localizer。

## 测试

```bash
colcon build --packages-select unitree_navigation_bringup --cmake-args -DCMAKE_BUILD_TYPE=Debug
ctest --test-dir build/unitree_navigation_bringup --output-on-failure
```
