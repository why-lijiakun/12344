# unitree_cmd_vel_bridge

`unitree_cmd_vel_bridge` 是一个 ROS 2 `/cmd_vel` 到宇树高层运动接口的桥接包。

## 功能

节点订阅独立 supervisor 输出的最终 `geometry_msgs/msg/Twist` `/cmd_vel`，保存最近一次速度指令，并按固定频率发布宇树 `unitree_api/msg/Request` 到高层控制话题。

节点同时提供 `/cmd_vel_bridge/set_motion_enabled` 的 `std_srvs/srv/SetBool` 服务。Web 导航页和复合拓扑页
都提供“停止速度/恢复速度”：停止后节点持续向宇树发布零速度并丢弃 `/cmd_vel`，恢复后继续转发。这个
开关只控制 bridge 的最终输出，不取消导航 action，也不停止 topo nav、supervisor 或 localizer。

当前支持：

| 型号 | 启动文件 | 节点名 | 宇树接口 | API id | 参数格式 |
| --- | --- | --- | --- | --- | --- |
| Go2 | `go2_cmd_vel_bridge.launch.py` | `unitree_go2_cmd_vel_bridge` | Go2 Sport `Move` | `1008` | `{"x": vx, "y": vy, "z": vyaw}` |
| G1 | `g1_cmd_vel_bridge.launch.py` | `unitree_g1_cmd_vel_bridge` | G1 Loco `SetVelocity` | `7105` | `{"velocity": [vx, vy, vyaw], "duration": seconds}` |

API id 和接口名来自宇树官方头文件：

- Go2：`include/common/ros2_sport_client.h`
- G1：`include/g1/g1_loco_client.hpp`

其中 G1 头文件是从本机官方示例复制过来的：

```text
/home/lsu/lsu_ws/软件资料库/unitree_ros2/example/src/include/g1/g1_loco_client.hpp
```

G1 没有在 20Hz 定时器里直接调用官方 `LocoClient::Move()`，原因是该函数内部走 request/response，会等待 `/api/sport/response`，导航控制循环里不适合被阻塞。因此本包复用官方 API id 和官方 JSON 格式，直接非阻塞发布 `Request`。

## 目录说明

主要文件：

- `src/cmd_vel_bridge.cpp`：桥接节点主逻辑，包含型号选择、超时保护、速度限幅和请求发布。
- `config/go2.yaml`：Go2 参数。
- `config/g1.yaml`：G1 参数。
- `launch/go2_cmd_vel_bridge.launch.py`：启动 Go2 桥接节点。
- `launch/g1_cmd_vel_bridge.launch.py`：启动 G1 桥接节点。
- `include/common/ros2_sport_client.h`：宇树 Go2 官方 sport API 头文件。
- `include/g1/g1_loco_client.hpp`：宇树 G1 官方 loco API 头文件。

生产代码目前只保留一个 `src/cmd_vel_bridge.cpp`。后续增加 B2、A2 等型号时，优先继续复用官方头文件，只增加一个 yaml 和一个 launch 文件，并在 cpp 里增加一个很小的型号分支。

## 编译

从工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
cd /home/lsu/lsu_ws/fast_test_lio2
colcon build --packages-up-to unitree_cmd_vel_bridge
source install/setup.bash
```

如果工作空间里存在重复包名或只想编译相关包，可以只指定需要的路径：

```bash
source /opt/ros/humble/setup.bash
cd /home/lsu/lsu_ws/fast_test_lio2
colcon build \
  --base-paths src/unitree/unitree_api src/unitree_cmd_vel_bridge \
  --packages-up-to unitree_cmd_vel_bridge
source install/setup.bash
```

## Go2 使用

Go2 直接启动：

```bash
source /home/lsu/lsu_ws/fast_test_lio2/install/setup.bash
ros2 launch unitree_cmd_vel_bridge go2_cmd_vel_bridge.launch.py
```

Go2 配置文件：

```bash
/home/lsu/lsu_ws/fast_test_lio2/src/unitree_cmd_vel_bridge/config/go2.yaml
```

Go2 预期输出：

```text
header.identity.api_id: 1008
parameter: '{"x":...,"y":...,"z":...}'
```

## G1 使用

G1 直接启动：

```bash
source /home/lsu/lsu_ws/fast_test_lio2/install/setup.bash
ros2 launch unitree_cmd_vel_bridge g1_cmd_vel_bridge.launch.py
```

G1 配置文件：

```bash
/home/lsu/lsu_ws/fast_test_lio2/src/unitree_cmd_vel_bridge/config/g1.yaml
```

G1 预期输出：

```text
header.identity.api_id: 7105
parameter: '{"duration":...,"velocity":[...]}'
```

建议第一阶段 G1 只做最小化导航控制：

1. 先用宇树官方工具、App、遥控器或官方示例让 G1 进入稳定站立/行走高层控制状态。
2. 再启动本桥接节点，让它只负责速度和零速度。
3. 不在本桥接里自动调用 `Start`、`StandUp`、`BalanceStand` 或模式切换。
4. 如果后续实机验证发现“不切模式会无法移动”或“到点后不补姿态会不稳”，再把对应官方命令作为可选参数加进来。

## 参数说明

两个 yaml 的参数含义一致，只是 `robot_model` 默认值不同。

`robot_model`  
机器人型号。`go2` 使用 Go2 `Move` 请求格式，`g1` 使用 G1 `SetVelocity` 请求格式。写错型号时节点会启动失败，避免发出不确定的控制包。

`cmd_vel_topic`  
订阅的最终速度话题。默认 `/cmd_vel`，由 `nav_safety_supervisor` 发布。修改 supervisor 输出 remap 时这里必须同步修改。

`request_topic`  
宇树高层控制请求话题。Go2 和 G1 通常都是 `/api/sport/request`。只有官方环境使用命名空间或话题名变化时才需要改。

`motion_enable_service_name`
Web 停止/恢复速度输出使用的服务名。默认是 `/cmd_vel_bridge/set_motion_enabled`。

`start_motion_enabled`
节点启动时是否直接允许速度输出。默认 `true`，用于实机导航联调；默认链路中的非零速度仍必须先通过
`nav_safety_supervisor`。需要 bridge 进程运行但禁止任何非零输出时，可把该参数设为 `false`，或在 Web
点击“停止速度”。

`timer_period_sec`  
重复下发当前速度的周期。默认 `0.05` 秒，也就是 20Hz。值更小会提高下发频率但增加 DDS 通信压力；值更大会让控制响应变慢。

`timeout_sec`  
超过多长时间没有收到新的 `/cmd_vel` 后自动置零。值越小越保守，但短时掉包更容易停顿；值越大越能容忍通信抖动，但断流后残余运动时间更长。

`send_stop_on_timeout`  
超时后是否强制进入零速度保护。实机建议保持 `true`。

`timeout_stop_publish_count`  
超时触发后补发零速度的次数。补发完成后桥接节点会暂停继续下发，直到收到新的 `/cmd_vel` 再恢复；这可以避免断流后一直刷零速度请求。

`send_stop_on_shutdown`  
节点正常退出时是否补发零速度。实机建议保持 `true`，降低退出时机器人沿用上一条非零速度的风险。

`stop_publish_count`  
退出时补发零速度的次数。次数越多越稳妥，但退出稍慢。设为 `0` 表示退出时不额外补发。

`max_abs_vx`、`max_abs_vy`、`max_abs_vyaw`  
桥接层速度限幅。`0.0` 表示不在桥接层限幅，完全使用 Nav2 的速度限制；设置为正数时会作为实机保护上限。

`g1_velocity_duration_sec`  
仅 G1 使用，对应官方 `SetVelocity` 的 `duration` 字段。通常应大于 `timer_period_sec`。太小可能导致两次定时器之间指令失效，太大则更依赖超时置零保护。

## 测试速度输出

发布一个小速度：

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.2}}" \
--rate 10
```

发送一次零速度：

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
--once
```

停止和恢复桥输出：

```bash
ros2 service call /cmd_vel_bridge/set_motion_enabled std_srvs/srv/SetBool "{data: false}"
ros2 service call /cmd_vel_bridge/set_motion_enabled std_srvs/srv/SetBool "{data: true}"
```

不接机器人时，可以先看输出的宇树请求：

```bash
ros2 topic echo /api/sport/request
```

## 和 Nav2 一起使用

Go2 仍然可以用现有 Nav2 launch：

```bash
source /home/lsu/lsu_ws/fast_test_lio2/install/setup.bash
ros2 launch unitree_topo_nav topo_nav_go2.launch.py start_go2_bridge:=true
```

这个入口内部会启动：

```bash
ros2 launch unitree_cmd_vel_bridge go2_cmd_vel_bridge.launch.py
```

当前包只负责 `/cmd_vel` 到宇树高层请求的转换，不改 `/livox/*`、FAST-LIO2、PGO、localizer 或拓扑导航的话题契约。

## 实机测试前检查

1. 确认宇树 DDS 通信正常：

   ```bash
   ros2 topic list | grep api
   ```

2. 确认桥接节点确实在发布请求：

   ```bash
   ros2 topic echo /api/sport/request
   ```

3. 第一次测试把 topo nav 速度限制和本 YAML 里的限幅都设小。

4. G1 测试前先确认机器人已经处于稳定站立/行走模式。

5. 保持 `send_stop_on_timeout: true` 和 `send_stop_on_shutdown: true`；`timeout_stop_publish_count` 不要设得过大，默认 `3` 即可。

## 增加其他宇树型号

后续适配 B2、A2 等型号时，建议按这个顺序做：

1. 先在宇树官方 ROS 2 示例里找到该型号的高层速度控制接口。
2. 如果本包没有对应官方头文件，就复制到 `include/<model>/`。
3. 新增 `config/<model>.yaml`，每个参数继续保留注释。
4. 新增 `launch/<model>_cmd_vel_bridge.launch.py`，只负责选择对应 yaml 和节点名。
5. 在 `src/cmd_vel_bridge.cpp` 里增加一个很小的型号分支。
6. 使用官方 API id 和官方 JSON 字段名构造请求。
7. 不默认加入姿态、模式、起身、趴下等控制，除非实机导航证明必须要加。
